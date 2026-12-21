"""One shared Nav2 action client, with exclusive ownership across local sessions."""

from contextlib import nullcontext
from threading import Event, RLock

from behavior_adapter import schemas

ROBOT = "turtlebot3"
PARAMETERS = {
    "type": "object",
    "additionalProperties": False,
    "required": ["x", "y"],
    "properties": {
        "x": {"type": "number", "title": "Map X (m)", "examples": [-1.0]},
        "y": {"type": "number", "title": "Map Y (m)", "examples": [-0.5]},
        "yaw": {
            "type": "number", "title": "Final yaw (rad)", "default": 0.0,
            "description": "Counterclockwise from +X. Leave at zero to face right.",
        },
    },
}


class Navigation:
    """The executor delivers acceptance and result separately, even after a stop."""

    def __init__(self, target, when_stopped):
        self.when_stopped = when_stopped
        self.terminal = False
        self.target = target
        self.goal = None
        self.stopping = False
        self.finished = Event()
        self.lock = RLock()
        self.state = {"status": "running", "result": None}

    def accepted(self, future):
        with self.lock:
            try:
                self.goal = future.result()
                if not self.goal.accepted:
                    self.finish("failed", "Nav2 rejected the goal")
                    return
                self.goal.get_result_async().add_done_callback(self.result)
                if self.stopping and not self.terminal:
                    self.goal.cancel_goal_async()
            except Exception as exc:
                self.uncertain(exc)

    def result(self, future):
        from action_msgs.msg import GoalStatus

        with self.lock:
            try:
                response = future.result()
                self.terminal = True
                if response.status == GoalStatus.STATUS_SUCCEEDED:
                    self.when_stopped(lambda: self.finish("completed"))
                elif response.status == GoalStatus.STATUS_CANCELED:
                    self.when_stopped(lambda: self.finish("cancelled"))
                elif response.status == GoalStatus.STATUS_ABORTED:
                    result = response.result
                    error = f"Nav2 aborted ({result.error_code}) {result.error_msg}"
                    self.when_stopped(lambda: self.finish("failed", error))
                else:
                    self.uncertain(f"unknown Nav2 result status {response.status}")
            except Exception as exc:
                self.uncertain(exc)

    def finish(self, status, error=None):
        with self.lock:
            self.state = {"status": status, "result": {} if status == "completed" else None}
            if error:
                self.state["error"] = error
            self.finished.set()

    def uncertain(self, reason):
        # Keep the drive interlocked until there is a confirmed terminal result.
        self.state = {"status": "failed", "error": f"Nav2 goal state unknown: {reason}"}

    def poll(self):
        with self.lock:
            return self.state.copy()

    def cancel(self):
        with self.lock:
            if self.finished.is_set():
                return
            if not self.stopping:
                self.stopping = True
                if self.goal is not None and not self.terminal:
                    self.goal.cancel_goal_async()
        # The cancel acknowledgement alone only means CANCELING. The adapter
        # transport has a three-second RPC timeout, so fail before that expires.
        if not self.finished.wait(2.0):
            raise TimeoutError("Nav2 did not confirm termination. Base remains locked.")


class Provider:
    def __init__(self, navigator=None):
        self.navigator = navigator
        self.viewer = None
        self.active = None
        self.lock = RLock()

    def describe(self):
        info = {
            "version": 1, "robot_id": ROBOT, "provider": "nav2",
            "resources": ["base.motion", "base.pose"],
            "streams": {"base.pose": {"output": "localized-pose2d.v1", "claims": {"base.pose": "read"}}},
            "operations": {
                "navigate_to": {
                    "input": "map-pose2d.v1", "output": schemas.EMPTY,
                    "parameters": PARAMETERS, "claims": {"base.motion": "write"},
                }
            },
        }
        if self.viewer:
            info["visualizations"] = [{
                "id": "map", "type": "embed", "placement": "primary",
                "title": "Navigation map", "icon": "target", "url": self.viewer,
            }]
        return info

    def open(self):
        if self.navigator is None:
            raise RuntimeError("Nav2 is offline")
        return nullcontext(self)

    def latest(self, stream):
        if stream != "base.pose":
            raise KeyError(stream)
        return self.navigator.tracker.latest

    def start(self, name, arguments):
        if name != "navigate_to":
            raise KeyError(name)
        schemas.validate_payload(PARAMETERS, arguments)
        target = (arguments["x"], arguments["y"], arguments.get("yaw", 0))
        with self.lock:
            if self.active and not self.active.finished.is_set():
                raise RuntimeError("Another goal still owns base.motion")
            operation = Navigation(target, self.navigator.when_stopped)
            future = self.navigator.send(*target)
            self.active = operation
            future.add_done_callback(operation.accepted)
            return operation
