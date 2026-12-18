import time
import unittest

import launch
import launch_testing.actions
import launch_ros.actions
import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import SingleThreadedExecutor
from robot_interfaces_navigation.msg import SafetyState
from robot_utils_py.names import topics


def generate_test_description():
    mux = launch_ros.actions.Node(
        package="robot_teleop",
        executable="cmd_vel_mux_node",
        parameters=[
            {
                "default_source": "teleop",
                "watchdog_timeout_ms": 500,
                "require_safety_state": True,
                "safety_state_timeout_ms": 250,
                "safety_state_startup_grace_ms": 200,
            }
        ],
        output="screen",
    )
    return launch.LaunchDescription(
        [mux, launch_testing.actions.ReadyToTest()]
    ), {}


class TestCmdVelFallback(unittest.TestCase):
    def test_nav2_selected_and_safety_state_staleness_stops(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("cmd_vel_fallback_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        latest = []
        subscription = node.create_subscription(
            Twist, topics.kCmdVel, lambda msg: latest.append(msg), 10
        )
        nav_pub = node.create_publisher(Twist, topics.kNav2CmdVel, 10)
        safety_pub = node.create_publisher(SafetyState, topics.kNavigationSafetyState, 10)
        command = Twist()
        command.linear.x = 0.3
        safety = SafetyState()
        safety.safety_stop = False
        safety.effective_speed_limit_mps = 0.0
        try:
            # teleop 从未发布：自动选择新鲜的 nav2 输入，并受新鲜 safety_state 允许。
            self._publish_until(
                executor,
                nav_pub,
                command,
                safety_pub,
                safety,
                lambda: latest and latest[-1].linear.x > 0.2,
                5.0,
                "nav2 command was not forwarded while teleop was stale",
            )

            # 只停止 safety_state，nav2 继续发布：必须 fail-closed 输出零速。
            self._publish_until(
                executor,
                nav_pub,
                command,
                None,
                None,
                lambda: latest and abs(latest[-1].linear.x) < 1e-6,
                3.0,
                "stale safety_state did not stop cmd_vel",
            )

            # safety_state 恢复后应自动恢复导航速度。
            self._publish_until(
                executor,
                nav_pub,
                command,
                safety_pub,
                safety,
                lambda: latest and latest[-1].linear.x > 0.2,
                3.0,
                "cmd_vel did not recover after safety_state resumed",
            )
        finally:
            node.destroy_subscription(subscription)
            node.destroy_publisher(nav_pub)
            node.destroy_publisher(safety_pub)
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown(context=context)

    def _publish_until(
        self,
        executor,
        nav_pub,
        command,
        safety_pub,
        safety,
        predicate,
        timeout_sec,
        message,
    ):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            nav_pub.publish(command)
            if safety_pub is not None:
                safety_pub.publish(safety)
            executor.spin_once(timeout_sec=0.05)
            if predicate():
                return
        self.fail(message)
