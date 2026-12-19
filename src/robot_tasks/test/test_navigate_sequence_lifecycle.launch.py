import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_ros.actions
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from robot_interfaces_navigation.action import NavigateSequence
from std_srvs.srv import Trigger
from robot_utils_py.names import actions, services


def generate_test_description():
    navigate_sequence = launch_ros.actions.Node(
        package="robot_tasks",
        executable="navigate_sequence_server_node",
        parameters=[
            {
                "use_waypoint_follower": False,
                "use_nav2_action": True,
                "simulate_without_nav2": False,
                "nav2_server_timeout_ms": 3000,
            }
        ],
        output="screen",
    )
    return launch.LaunchDescription(
        [navigate_sequence, launch_testing.actions.ReadyToTest()]
    ), {}


class FakeNavigateToPoseServer:
    """可控的 NavigateToPose action 桩：支持挂起、取消和成功。"""

    def __init__(self, node, callback_group):
        self._context = node.context
        self.goal_attempts = 0
        self.canceled_count = 0
        self.active_goals = 0
        self.respond_success = False
        self._server = ActionServer(
            node,
            NavigateToPose,
            "/navigate_to_pose",
            execute_callback=self._execute,
            goal_callback=self._goal,
            cancel_callback=self._cancel,
            callback_group=callback_group,
        )

    def _goal(self, _goal_request):
        return GoalResponse.ACCEPT

    def _cancel(self, _goal_handle):
        return CancelResponse.ACCEPT

    def _execute(self, goal_handle):
        self.goal_attempts += 1
        self.active_goals += 1
        try:
            if self.respond_success:
                goal_handle.succeed()
                return NavigateToPose.Result()
            feedback = NavigateToPose.Feedback()
            feedback.distance_remaining = 1.0
            while self._context.ok() and not goal_handle.is_cancel_requested:
                goal_handle.publish_feedback(feedback)
                time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                self.canceled_count += 1
                goal_handle.canceled()
                return NavigateToPose.Result()
            goal_handle.abort()
            return NavigateToPose.Result()
        finally:
            self.active_goals -= 1

    def destroy(self):
        self._server.destroy()


class TestNavigateSequenceLifecycle(unittest.TestCase):
    def test_pause_cancel_retry_and_active_reset(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("navigate_sequence_lifecycle_test", context=context)
        callback_group = ReentrantCallbackGroup()
        fake_nav2 = FakeNavigateToPoseServer(node, callback_group)
        sequence_client = ActionClient(
            node,
            NavigateSequence,
            actions.kMissionNavigateSequence,
            callback_group=callback_group,
        )
        executor = MultiThreadedExecutor(num_threads=4, context=context)
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        try:
            self.assertTrue(sequence_client.wait_for_server(timeout_sec=5.0))
            self.assertTrue(fake_nav2._server)

            # 1) 导航中暂停：取消下游 NavigateToPose，暂停期间不得重发新目标。
            first_goal = self._send_sequence(sequence_client, 1.0)
            self._wait_until(
                lambda: fake_nav2.goal_attempts == 1 and fake_nav2.active_goals == 1,
                5.0,
                "fake NavigateToPose did not receive first goal",
            )
            pause_response = self._call_trigger(node, services.kMissionPause)
            self.assertTrue(pause_response.success)
            self._wait_until(
                lambda: fake_nav2.canceled_count == 1 and fake_nav2.active_goals == 0,
                5.0,
                "pause did not cancel active NavigateToPose goal",
            )
            time.sleep(0.4)
            self.assertEqual(fake_nav2.goal_attempts, 1)

            # 2) 恢复后重新下发同一路点并完成。
            fake_nav2.respond_success = True
            resume_response = self._call_trigger(node, services.kMissionResume)
            self.assertTrue(resume_response.success)
            first_result = self._wait_result(first_goal)
            self.assertEqual(first_result.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertTrue(first_result.result.success)
            self.assertEqual(first_result.result.succeeded_goals, 1)
            self.assertGreaterEqual(fake_nav2.goal_attempts, 2)

            # 3) 取消活动任务：下游目标被取消，序列返回 canceled。
            fake_nav2.respond_success = False
            second_goal = self._send_sequence(sequence_client, 2.0)
            self._wait_until(
                lambda: fake_nav2.active_goals == 1,
                5.0,
                "fake NavigateToPose did not receive second goal",
            )
            cancel_goal_future = second_goal.cancel_goal_async()
            self._wait_future(cancel_goal_future, 5.0)
            cancel_response = self._call_trigger(node, services.kMissionCancel)
            self.assertTrue(cancel_response.success)
            self._wait_until(
                lambda: fake_nav2.active_goals == 0,
                5.0,
                "cancel did not stop downstream NavigateToPose goal",
            )
            second_result = self._wait_result(second_goal)
            self.assertEqual(second_result.status, GoalStatus.STATUS_CANCELED)
            self.assertFalse(second_result.result.success)
            self.assertEqual(second_result.result.state, "cancelled")

            # 4) 失败/取消路径结束后 active_ 必须复位，下一任务可以再次成功。
            fake_nav2.respond_success = True
            third_goal = self._send_sequence(sequence_client, 3.0)
            third_result = self._wait_result(third_goal)
            self.assertEqual(third_result.status, GoalStatus.STATUS_SUCCEEDED)
            self.assertTrue(third_result.result.success)
        finally:
            sequence_client.destroy()
            fake_nav2.destroy()
            executor.remove_node(node)
            node.destroy_node()
            executor.shutdown()
            spin_thread.join(timeout=2.0)
            rclpy.shutdown(context=context)

    def _send_sequence(self, client, x_position):
        goal = NavigateSequence.Goal()
        goal.loop = False
        pose = PoseStamped()
        pose.header.frame_id = "map"
        pose.pose.position.x = x_position
        pose.pose.orientation.w = 1.0
        goal.goals.append(pose)
        send_future = client.send_goal_async(goal)
        self._wait_future(send_future, 5.0)
        goal_handle = send_future.result()
        self.assertIsNotNone(goal_handle)
        self.assertTrue(goal_handle.accepted)
        return goal_handle

    def _wait_result(self, goal_handle, timeout=8.0):
        result_future = goal_handle.get_result_async()
        self._wait_future(result_future, timeout)
        return result_future.result()

    def _call_trigger(self, node, service_name, timeout=5.0):
        client = node.create_client(Trigger, service_name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=timeout))
            future = client.call_async(Trigger.Request())
            self._wait_future(future, timeout)
            return future.result()
        finally:
            node.destroy_client(client)

    def _wait_future(self, future, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if future.done():
                return
            time.sleep(0.02)
        self.fail("future did not complete before timeout")

    def _wait_until(self, predicate, timeout_sec, message):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.02)
        self.fail(message)
