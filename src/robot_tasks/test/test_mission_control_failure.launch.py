import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_ros.actions
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from robot_interfaces_navigation.action import NavigateSequence
from std_srvs.srv import Trigger
from robot_utils_py.names import actions, services


def generate_test_description():
    mission_runner = launch_ros.actions.Node(
        package="robot_tasks",
        executable="mission_runner_node",
        parameters=[
            {
                "autostart": False,
                "preflight_enabled": False,
                "return_to_dock_after_mission": False,
                "return_to_dock_on_low_battery": False,
                "estimate_use_nav2_path": False,
            }
        ],
        output="screen",
    )
    return launch.LaunchDescription(
        [mission_runner, launch_testing.actions.ReadyToTest()]
    ), {}


class FakeNavigateSequenceServer:
    def __init__(self, node, callback_group):
        self._context = node.context
        self.goal_attempts = 0
        self.canceled_count = 0
        self.active_goals = 0
        self.auto_succeed = False
        self._server = ActionServer(
            node,
            NavigateSequence,
            actions.kMissionNavigateSequence,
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
            if self.auto_succeed:
                result = NavigateSequence.Result()
                result.success = True
                result.state = "succeeded"
                result.message = "fake sequence succeeded"
                result.succeeded_goals = 1
                goal_handle.succeed()
                return result
            while self._context.ok() and not goal_handle.is_cancel_requested:
                time.sleep(0.05)
            if goal_handle.is_cancel_requested:
                self.canceled_count += 1
                goal_handle.canceled()
                return NavigateSequence.Result()
            goal_handle.abort()
            return NavigateSequence.Result()
        finally:
            self.active_goals -= 1

    def destroy(self):
        self._server.destroy()


class TestMissionControlFailureSemantics(unittest.TestCase):
    def test_unavailable_server_and_control_services_fail_explicitly(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("mission_control_failure_test", context=context)
        callback_group = ReentrantCallbackGroup()
        executor = MultiThreadedExecutor(num_threads=4, context=context)
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
        fake_server = None
        try:
            self._wait_for_service(node, services.kMissionStartProfile)
            self._wait_for_service(node, services.kMissionPauseProfile)

            # 1) 没有 navigate_sequence action server 时，启动必须明确失败。
            no_server_response = self._call_trigger(node, services.kMissionStartProfile)
            self.assertFalse(no_server_response.success)
            self.assertIn("unavailable", no_server_response.message)

            # 2) 有 action server 时允许提交；提交后异步进入 mission_active。
            fake_server = FakeNavigateSequenceServer(node, callback_group)
            start_response = self._start_until_accepted(node)
            self.assertTrue(start_response.success)
            self.assertIn("awaiting", start_response.message.lower())
            self._wait_until(
                lambda: fake_server.active_goals == 1,
                5.0,
                "mission runner did not send NavigateSequence goal",
            )

            # 3) 下游 pause 服务缺失时，不能误报成功或先改本地 paused 状态。
            pause_response = self._call_trigger(node, services.kMissionPauseProfile)
            self.assertFalse(pause_response.success)
            self.assertIn("unavailable", pause_response.message)
            resume_response = self._call_trigger(node, services.kMissionResumeProfile)
            self.assertFalse(resume_response.success)

            # 4) 取消可经 action cancel 生效，并释放 active 状态。
            cancel_response = self._call_trigger(node, services.kMissionCancelProfile)
            self.assertTrue(cancel_response.success)
            self._wait_until(
                lambda: fake_server.active_goals == 0 and fake_server.canceled_count == 1,
                5.0,
                "mission cancel did not cancel active NavigateSequence goal",
            )

            # 5) 取消后下一任务可再次启动并成功结束。
            fake_server.auto_succeed = True
            second_start = self._start_until_accepted(node)
            self.assertTrue(second_start.success)
            self._wait_until(
                lambda: fake_server.goal_attempts >= 2 and fake_server.active_goals == 0,
                5.0,
                "second mission did not execute after cancellation",
            )
        finally:
            if fake_server is not None:
                fake_server.destroy()
            executor.remove_node(node)
            node.destroy_node()
            executor.shutdown()
            spin_thread.join(timeout=2.0)
            rclpy.shutdown(context=context)

    def _wait_for_service(self, node, service_name, timeout=10.0):
        client = node.create_client(Trigger, service_name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=timeout))
        finally:
            node.destroy_client(client)

    def _start_until_accepted(self, node, timeout=5.0):
        deadline = time.monotonic() + timeout
        last_response = None
        while time.monotonic() < deadline:
            last_response = self._call_trigger(node, services.kMissionStartProfile)
            if last_response.success:
                return last_response
            time.sleep(0.1)
        self.fail(
            "mission start was not accepted after action server became available: "
            f"{last_response.message if last_response else 'no response'}"
        )

    def _call_trigger(self, node, service_name, timeout=5.0):
        client = node.create_client(Trigger, service_name)
        try:
            self.assertTrue(client.wait_for_service(timeout_sec=timeout))
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if future.done():
                    return future.result()
                time.sleep(0.02)
            self.fail(f"service call timed out: {service_name}")
        finally:
            node.destroy_client(client)

    def _wait_until(self, predicate, timeout_sec, message):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if predicate():
                return
            time.sleep(0.02)
        self.fail(message)
