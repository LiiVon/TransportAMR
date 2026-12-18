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
    gate = launch_ros.actions.Node(
        package="robot_teleop",
        executable="cmd_vel_safety_gate_node",
        parameters=[
            {
                "default_source": "twist_mux",
                "watchdog_timeout_ms": 500,
                "require_safety_state": True,
                "safety_state_timeout_ms": 250,
                "safety_state_startup_grace_ms": 200,
            }
        ],
        output="screen",
    )
    return launch.LaunchDescription(
        [gate, launch_testing.actions.ReadyToTest()]
    ), {}


class TestSafetyGateStaleness(unittest.TestCase):
    def test_safety_state_staleness_stops_and_recovers(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("safety_gate_staleness_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        latest = []
        subscription = node.create_subscription(
            Twist, topics.kCmdVel, lambda msg: latest.append(msg), 10
        )
        muxed_pub = node.create_publisher(Twist, topics.kCmdVelMuxed, 10)
        safety_pub = node.create_publisher(SafetyState, topics.kNavigationSafetyState, 10)
        command = Twist()
        command.linear.x = 0.3
        safety = SafetyState()
        safety.safety_stop = False
        safety.effective_speed_limit_mps = 0.0
        try:
            self._publish_until(
                executor,
                muxed_pub,
                command,
                safety_pub,
                safety,
                lambda: latest and latest[-1].linear.x > 0.2,
                5.0,
                "fresh safety_state did not allow cmd_vel",
            )
            self._publish_until(
                executor,
                muxed_pub,
                command,
                None,
                None,
                lambda: latest and abs(latest[-1].linear.x) < 1e-6,
                3.0,
                "stale safety_state did not stop gate output",
            )
            self._publish_until(
                executor,
                muxed_pub,
                command,
                safety_pub,
                safety,
                lambda: latest and latest[-1].linear.x > 0.2,
                3.0,
                "gate did not recover after safety_state resumed",
            )
        finally:
            node.destroy_subscription(subscription)
            node.destroy_publisher(muxed_pub)
            node.destroy_publisher(safety_pub)
            executor.remove_node(node)
            node.destroy_node()
            rclpy.shutdown(context=context)

    def _publish_until(
        self,
        executor,
        input_pub,
        command,
        safety_pub,
        safety,
        predicate,
        timeout_sec,
        message,
    ):
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            input_pub.publish(command)
            if safety_pub is not None:
                safety_pub.publish(safety)
            executor.spin_once(timeout_sec=0.05)
            if predicate():
                return
        self.fail(message)
