import time
import unittest

import launch
import launch_testing.actions
import launch_ros.actions
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from robot_interfaces_core.msg import ChassisState
from robot_utils_py.names import topics


def generate_test_description():
    driver = launch_ros.actions.Node(
        package="robot_hardware",
        executable="chassis_driver_node",
        parameters=[
            {
                "backend": "mock",
                "publish_tf": False,
                "publish_odom": True,
                "cmd_vel_timeout_ms": 250,
            }
        ],
        output="screen",
    )
    return launch.LaunchDescription(
        [driver, launch_testing.actions.ReadyToTest()]
    ), {}


class TestChassisDriverDeadman(unittest.TestCase):
    def test_final_cmd_vel_timeout_writes_zero_and_recovers(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        node = rclpy.create_node("chassis_driver_deadman_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        odom = {"seen": False, "vx": 0.0}
        chassis = {"seen": False, "status": ""}
        odom_sub = node.create_subscription(
            Odometry,
            topics.kOdom,
            lambda msg: odom.update(
                {"seen": True, "vx": msg.twist.twist.linear.x}
            ),
            10,
        )
        state_sub = node.create_subscription(
            ChassisState,
            topics.kChassisState,
            lambda msg: chassis.update({"seen": True, "status": msg.status}),
            10,
        )
        cmd_pub = node.create_publisher(Twist, topics.kCmdVel, 10)
        cmd = Twist()
        cmd.linear.x = 0.4
        try:
            # 持续发布最终速度，确认 mock 底盘实际进入非零速度。
            deadline = time.monotonic() + 0.5
            while time.monotonic() < deadline:
                cmd_pub.publish(cmd)
                executor.spin_once(timeout_sec=0.05)
            self._wait_until(
                executor,
                lambda: odom["seen"] and odom["vx"] > 0.15,
                2.0,
                "mock chassis did not start moving after cmd_vel",
            )

            # 停止发布最终速度：驱动必须在超时后主动写零并暴露状态。
            self._wait_until(
                executor,
                lambda: odom["vx"] < 0.05
                and "cmd_vel_timeout" in chassis["status"],
                3.0,
                "chassis driver did not enforce cmd_vel deadman",
            )

            # 新速度到达后应清除超时状态并恢复运动。
            cmd.linear.x = 0.3
            for _ in range(3):
                cmd_pub.publish(cmd)
                executor.spin_once(timeout_sec=0.05)
            self._wait_until(
                executor,
                lambda: odom["vx"] > 0.15 and "cmd_vel_ok" in chassis["status"],
                2.0,
                "chassis driver did not recover after new cmd_vel",
            )
        finally:
            node.destroy_subscription(odom_sub)
            node.destroy_subscription(state_sub)
            node.destroy_publisher(cmd_pub)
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
