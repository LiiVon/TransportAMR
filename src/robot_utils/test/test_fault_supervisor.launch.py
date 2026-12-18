import time
import unittest

import launch
import launch_testing.actions
import launch_ros.actions
import rclpy
from rclpy.executors import SingleThreadedExecutor
from robot_interfaces_core.msg import RobotState
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from robot_utils_py.names import services, topics


def generate_test_description():
    # 急停服务由测试进程内桩提供，避免 robot_utils 反向依赖 robot_teleop。
    fault_supervisor = launch_ros.actions.Node(
        package="robot_utils",
        executable="fault_supervisor_node",
        parameters=[
            {
                "auto_clear": True,
                "command_cooldown_ms": 100,
                "startup_grace_ms": 300,
                "health_timeout_ms": 600,
                "estop_state_timeout_ms": 600,
            }
        ],
        output="screen",
    )
    return (
        launch.LaunchDescription(
            [
                fault_supervisor,
                launch_testing.actions.ReadyToTest(),
            ]
        ),
        {"fault_supervisor": fault_supervisor},
    )


class StubEstopServer:
    """测试内桩：提供急停/解除服务，并周期发布 /system/emergency_stop。"""

    def __init__(self, node):
        self.active = False
        self.fail_enable = True
        self.fail_clear = True
        self.enable_calls = 0
        self.clear_calls = 0
        self._publisher = node.create_publisher(Bool, topics.kSystemEmergencyStop, 10)
        self._enable = node.create_service(
            SetBool, services.kTeleopEnableEmergencyStop, self._make_handler(True)
        )
        self._clear = node.create_service(
            SetBool, services.kTeleopClearEmergencyStop, self._make_handler(False)
        )
        self._timer = node.create_timer(0.05, self._publish)

    def _make_handler(self, target_state):
        def handler(request, response):
            if not request.data:
                response.success = False
                response.message = "data must be true"
                return response
            if target_state:
                self.enable_calls += 1
                if self.fail_enable:
                    response.success = False
                    response.message = "forced enable failure"
                    return response
                self.active = True
                response.success = True
                response.message = "stub emergency stop active"
                return response
            self.clear_calls += 1
            if self.fail_clear:
                response.success = False
                response.message = "forced clear failure"
                return response
            self.active = False
            response.success = True
            response.message = "stub emergency stop cleared"
            return response

        return handler

    def simulate_gate_restart(self):
        self.active = False

    def _publish(self):
        msg = Bool()
        msg.data = self.active
        self._publisher.publish(msg)

    def destroy(self):
        self._enable.destroy()
        self._clear.destroy()


class TestFaultSupervisor(unittest.TestCase):
    def test_missing_health_retries_estop_and_confirms_recovery(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("fault_supervisor_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        health_pub = node.create_publisher(RobotState, topics.kSystemHealth, 10)
        stub = StubEstopServer(node)
        estop = {"seen": False, "active": False}
        fault = {"seen": False, "state": "", "message": ""}
        estop_sub = node.create_subscription(
            Bool,
            topics.kSystemEmergencyStop,
            lambda msg: estop.update({"seen": True, "active": msg.data}),
            10,
        )
        fault_sub = node.create_subscription(
            RobotState,
            topics.kSystemFaultState,
            lambda msg: fault.update(
                {"seen": True, "state": msg.state, "message": msg.message}
            ),
            10,
        )
        try:
            # 1) 启动宽限结束后没有任何健康消息：必须进入 FAULT 并持续重试请求急停。
            self._wait_until(
                executor,
                lambda: stub.enable_calls >= 2 and fault.get("state") == "FAULT",
                8.0,
                "missing health did not trigger FAULT and repeated enable retries",
            )
            self.assertFalse(estop["active"])
            self.assertTrue(fault["seen"])
            self.assertIn("unavailable", fault["message"])

            # 2) 服务恢复成功后必须确认实际急停置位。
            stub.fail_enable = False
            self._wait_until(
                executor,
                lambda: estop["active"],
                5.0,
                "confirmed emergency stop did not activate",
            )
            self.assertEqual(fault.get("state"), "FAULT")

            # 3) 模拟安全闸门重启（实际急停被清掉）：故障仍在，应重新置位。
            calls_before_restart = stub.enable_calls
            stub.simulate_gate_restart()
            self._wait_until(
                executor,
                lambda: stub.enable_calls > calls_before_restart and estop["active"],
                5.0,
                "supervisor did not reassert emergency stop after gate restart",
            )

            # 4) 健康恢复但 clear 服务失败：不能报告 CLEAR，必须保持急停并重试。
            self._publish_health_until(
                node,
                executor,
                health_pub,
                lambda: stub.clear_calls >= 2,
                8.0,
            )
            self.assertTrue(estop["active"])
            self.assertNotEqual(fault.get("state"), "CLEAR")

            # 5) clear 服务恢复成功后，必须确认实际解除后才进入 CLEAR。
            stub.fail_clear = False
            self._publish_health_until(
                node,
                executor,
                health_pub,
                lambda: not estop["active"] and fault.get("state") == "CLEAR",
                8.0,
            )
            self.assertTrue(estop["seen"])
        finally:
            stub.destroy()
            node.destroy_subscription(estop_sub)
            node.destroy_subscription(fault_sub)
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown(context=context)

    def _wait_until(self, executor, predicate, timeout_sec, message):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
            if predicate():
                return
        self.fail(message)

    def _publish_health_until(self, node, executor, publisher, predicate, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            msg = RobotState()
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.state = "OK"
            msg.message = "test health OK"
            msg.recoverable = True
            publisher.publish(msg)
            executor.spin_once(timeout_sec=0.05)
            if predicate():
                return
        self.fail("health recovery condition not reached before timeout")
