"""ROS 2 Jazzy simulation bridge. ROS callbacks run independently of RPC threads."""

import base64
import hashlib
import json
import math
from time import monotonic
from contextlib import contextmanager
from threading import Thread

import rclpy
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


class PoseTracker:
    """Keep the receipt time of the last advancing transform, even on repeated reads."""

    def __init__(self):
        self.latest = (0.0, {"valid": False, "map_id": "", "frame": "map"})
        self.stamp = self.sim_time = self.still_since = None
        self.epoch = 0
        self.position = None

    def observe(self, map_id, now, stamp=None, pose=None):
        if self.sim_time is not None and (now < self.sim_time or map_id != self.latest[1]["map_id"]):
            self.epoch += 1
            self.stamp = self.position = None
        self.sim_time = now
        info = {"map_id": map_id, "frame": "map", "epoch": self.epoch, "valid": False}
        if not map_id or stamp is None or not 0 <= now - stamp <= 700_000_000:
            self.position = None
            self.latest = (0.0, info)
            return
        if self.stamp is not None and stamp <= self.stamp:
            return
        if pose != self.position or self.stamp is None or stamp - self.stamp > 700_000_000:
            self.still_since = stamp
        self.position, self.stamp = pose, stamp
        self.latest = (monotonic() - (now - stamp) / 1e9, {
            **info, "valid": True, "stationary": stamp - self.still_since >= 100_000_000,
            "x": pose[0], "y": pose[1], "yaw": pose[2],
        })


class Navigator(Node):
    def __init__(self):
        super().__init__("turtlebot_adapter", parameter_overrides=[
            Parameter("use_sim_time", value=True)
        ])
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.grid = None
        self.map_id = ""
        self.tracker = PoseTracker()
        self.create_timer(0.05, self.sample_pose)
        self.path = []
        self.stop_callback = None
        self.create_timer(0.05, self.check_stop)
        self.create_subscription(
            OccupancyGrid, "map", self.map_received,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_subscription(Path, "plan", self.plan_received, 1)

    def map_received(self, msg):
        info = msg.info
        origin = info.origin
        self.grid = {
            "width": info.width, "height": info.height, "resolution": info.resolution,
            "origin": [origin.position.x, origin.position.y, yaw(origin.orientation)],
            "cells": base64.b64encode(msg.data).decode("ascii"),
        }

        data = json.dumps(self.grid, sort_keys=True, separators=(",", ":")).encode()
        self.map_id = hashlib.sha256(data).hexdigest() if msg.header.frame_id == "map" else ""

    def sample_pose(self):
        now = self.get_clock().now().nanoseconds
        if self.tracker.sim_time is not None and now < self.tracker.sim_time:
            self.buffer.clear()
        try:
            tf = self.buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            self.tracker.observe(self.map_id, now)
            return
        t = tf.transform
        self.tracker.observe(self.map_id, now, Time.from_msg(tf.header.stamp).nanoseconds,
                             (t.translation.x, t.translation.y, yaw(t.rotation)))

    def plan_received(self, msg):
        self.path = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]

    def pose(self):
        try:
            transform = self.buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        t = transform.transform
        return [t.translation.x, t.translation.y, yaw(t.rotation)]

    def when_stopped(self, callback):
        # Nav2 can finish the outer action while follow_path is still halting.
        self.stop_callback = callback
        self.stationary = None
        self.after = self.get_clock().now().nanoseconds

    def check_stop(self):
        if self.stop_callback is None:
            return
        try:
            tf = self.buffer.lookup_transform("odom", "base_link", Time())
        except TransformException:
            self.stationary = None
            return
        stamp = Time.from_msg(tf.header.stamp).nanoseconds
        if stamp <= self.after:
            return
        # Loopback republishes transforms at rest even when /odom goes quiet.
        if self.stationary is None or self.stationary.transform != tf.transform:
            self.stationary = tf
            return
        if stamp - Time.from_msg(self.stationary.header.stamp).nanoseconds >= 100_000_000:
            callback, self.stop_callback = self.stop_callback, None
            callback()

    def send(self, x, y, heading):
        if self.pose() is None:
            raise RuntimeError("Set an initial pose in the map before navigating")
        if not self.client.server_is_ready():
            raise RuntimeError("Nav2 navigate_to_pose action server is unavailable")
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        pose = goal.pose.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z = math.sin(heading / 2)
        pose.orientation.w = math.cos(heading / 2)
        self.path = []
        return self.client.send_goal_async(goal)


@contextmanager
def navigation():
    # Keep the executor alive while RobotServer cancels outstanding goals on Ctrl+C.
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = Navigator()
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        worker = Thread(target=executor.spin, daemon=True)
        worker.start()
        try:
            yield node
        finally:
            executor.shutdown()
            worker.join()
            node.destroy_node()
    finally:
        rclpy.shutdown()
