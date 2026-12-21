"""No ROS graph or hardware needed. Run with the Jazzy message types sourced."""

import unittest
from concurrent.futures import Future
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped

from turtlebot_adapter.provider import Provider
from turtlebot_adapter.ros import Navigator, PoseTracker


class PoseTests(unittest.TestCase):
    def test_samples_age_and_reset(self):
        tracker = PoseTracker()
        pose = (1.0, 2.0, 0.0)
        tracker.observe("office", 1, 1, pose)
        first = tracker.latest
        self.assertFalse(first[1]["stationary"])
        tracker.observe("office", 40_000_000, 1, pose)
        self.assertEqual(first, tracker.latest)
        tracker.observe("office", 150_000_000, 150_000_000, pose)
        self.assertTrue(tracker.latest[1]["stationary"])
        tracker.observe("office", 950_000_000, 150_000_000, pose)
        self.assertFalse(tracker.latest[1]["valid"])
        tracker.observe("office", 0)
        self.assertGreater(tracker.latest[1]["epoch"], first[1]["epoch"])
        self.assertFalse(tracker.latest[1]["valid"])

    def test_pose_read_while_driving(self):
        tracker = PoseTracker()
        tracker.observe("office", 1, 1, (1, 2, 0))
        tracker.observe("office", 200_000_000, 200_000_000, (2, 2, 0))
        provider = Provider(Mock(tracker=tracker))
        self.assertFalse(provider.latest("base.pose")[1]["stationary"])
        self.assertEqual(provider.describe()["streams"]["base.pose"]["claims"], {"base.pose": "read"})


class GoalTests(unittest.TestCase):
    def setUp(self):
        self.navigator = Mock()
        self.acceptance = Future()
        self.navigator.send.return_value = self.acceptance
        self.provider = Provider(self.navigator)
        self.goal = Mock(accepted=True)
        self.result = Future()
        self.goal.get_result_async.return_value = self.result

    def start(self):
        return self.provider.start("navigate_to", {"x": 1, "y": 2})

    def confirm_stop(self):
        self.navigator.when_stopped.call_args.args[0]()

    def test_invalid_input_never_sent(self):
        for args in ({"x": 1}, {"x": float("nan"), "y": 1}, {"x": 0, "y": 0, "z": 2}):
            with self.assertRaises(ValueError):
                self.provider.start("navigate_to", args)
        self.navigator.send.assert_not_called()

    def test_success_then_stale_cancel(self):
        op = self.start()
        self.navigator.send.assert_called_once_with(1, 2, 0)
        self.acceptance.set_result(self.goal)
        self.result.set_result(Mock(status=GoalStatus.STATUS_SUCCEEDED))
        self.assertEqual(op.poll()["status"], "running")
        with self.assertRaisesRegex(RuntimeError, "base.motion"):
            self.start()
        self.confirm_stop()
        self.assertEqual(op.poll(), {"status": "completed", "result": {}})
        self.navigator.send.return_value = Future()
        self.start()
        op.cancel()
        self.goal.cancel_goal_async.assert_not_called()

    def test_stop_before_acceptance_and_unconfirmed_release(self):
        op = self.start()
        with patch.object(op.finished, "wait", return_value=False):
            with self.assertRaises(TimeoutError):
                op.cancel()
            self.acceptance.set_result(self.goal)
            self.goal.cancel_goal_async.assert_called_once()
            with self.assertRaises(TimeoutError):
                op.cancel()
            self.result.set_result(Mock(status=GoalStatus.STATUS_CANCELED))
            with self.assertRaisesRegex(RuntimeError, "base.motion"):
                self.start()
        self.confirm_stop()
        op.cancel()
        self.goal.cancel_goal_async.assert_called_once()
        self.assertEqual(op.poll()["status"], "cancelled")

    def test_cancel_after_acceptance(self):
        op = self.start()
        self.acceptance.set_result(self.goal)

        def cancel():
            self.result.set_result(Mock(status=GoalStatus.STATUS_CANCELED))
            self.confirm_stop()

        self.goal.cancel_goal_async.side_effect = cancel
        op.cancel()
        self.assertEqual(op.poll()["status"], "cancelled")

    def test_rejection_and_abort(self):
        op = self.start()
        self.acceptance.set_result(Mock(accepted=False))
        self.assertIn("rejected", op.poll()["error"])
        self.navigator.send.return_value = Future()
        op = self.start()
        self.navigator.send.return_value.set_result(self.goal)
        reason = Mock(error_code=1, error_msg="no route")
        self.result.set_result(Mock(status=GoalStatus.STATUS_ABORTED, result=reason))
        self.confirm_stop()
        self.assertIn("no route", op.poll()["error"])

    def test_wait_for_new_stationary_transforms(self):
        node = Mock(stationary=None, after=0)
        done = node.stop_callback
        for ms, x in ((20, 0.0), (150, 0.1), (150, 0.1), (200, 0.1), (260, 0.1)):
            sample = TransformStamped()
            sample.header.stamp.nanosec = ms * 1_000_000
            sample.transform.translation.x = x
            node.buffer.lookup_transform.return_value = sample
            done.assert_not_called()
            Navigator.check_stop(node)
        done.assert_called_once()
