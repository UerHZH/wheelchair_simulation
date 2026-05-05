#!/usr/bin/env python3
"""
将 /cmd_vel 转换为 /cmd_wheel_vel 的差速底盘桥接节点。
"""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class CmdVelBridge(Node):
    def __init__(self):
        super().__init__('cmd_vel_bridge')

        self.declare_parameter('wheel_radius', 0.15)
        self.declare_parameter('wheel_track', 0.50)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('cmd_wheel_vel_topic', '/cmd_wheel_vel')
        self.declare_parameter('left_wheel_command_sign', 1.0)
        self.declare_parameter('right_wheel_command_sign', 1.0)
        self.declare_parameter('max_linear_velocity', 0.60)
        self.declare_parameter('max_angular_velocity', 1.50)
        self.declare_parameter('publish_zero_on_timeout', True)
        self.declare_parameter('cmd_timeout_sec', 0.50)
        self.declare_parameter('publish_rate', 20.0)

        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_track = float(self.get_parameter('wheel_track').value)
        self.cmd_vel_topic = str(self.get_parameter('cmd_vel_topic').value)
        self.cmd_wheel_vel_topic = str(self.get_parameter('cmd_wheel_vel_topic').value)
        self.left_wheel_command_sign = float(
            self.get_parameter('left_wheel_command_sign').value
        )
        self.right_wheel_command_sign = float(
            self.get_parameter('right_wheel_command_sign').value
        )
        self.max_linear_velocity = float(self.get_parameter('max_linear_velocity').value)
        self.max_angular_velocity = float(self.get_parameter('max_angular_velocity').value)
        self.publish_zero_on_timeout = bool(self.get_parameter('publish_zero_on_timeout').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_time = None
        self.last_published = None
        self.last_logged_cmd = None

        self.cmd_sub = self.create_subscription(Twist, self.cmd_vel_topic, self._cmd_vel_cb, 20)
        self.cmd_pub = self.create_publisher(Float64MultiArray, self.cmd_wheel_vel_topic, 20)
        self.create_timer(1.0 / self.publish_rate, self._publish_command)

        self.get_logger().info(
            'cmd_vel_bridge 已启动 '
            f'cmd_vel={self.cmd_vel_topic} cmd_wheel_vel={self.cmd_wheel_vel_topic} '
            f'R={self.wheel_radius} d={self.wheel_track} '
            f'wheel_signs=({self.left_wheel_command_sign}, {self.right_wheel_command_sign})'
        )

    def _cmd_vel_cb(self, msg: Twist):
        self.cmd_v = float(max(-self.max_linear_velocity, min(self.max_linear_velocity, msg.linear.x)))
        self.cmd_w = float(max(-self.max_angular_velocity, min(self.max_angular_velocity, msg.angular.z)))
        self.last_cmd_time = self.get_clock().now()
        cmd_tuple = (round(self.cmd_v, 4), round(self.cmd_w, 4))
        if cmd_tuple != self.last_logged_cmd:
            self.get_logger().info(
                f'received cmd_vel linear.x={self.cmd_v:.3f} angular.z={self.cmd_w:.3f}'
            )
            self.last_logged_cmd = cmd_tuple

    def _current_body_command(self):
        if self.last_cmd_time is None:
            return 0.0, 0.0

        age_ns = (self.get_clock().now() - self.last_cmd_time).nanoseconds
        timed_out = age_ns < 0 or age_ns > int(self.cmd_timeout_sec * 1e9)
        if timed_out and self.publish_zero_on_timeout:
            return 0.0, 0.0
        return self.cmd_v, self.cmd_w

    def _publish_command(self):
        v, w = self._current_body_command()
        left = (v - 0.5 * self.wheel_track * w) / self.wheel_radius
        right = (v + 0.5 * self.wheel_track * w) / self.wheel_radius

        cmd = [
            float(self.left_wheel_command_sign * left),
            float(self.right_wheel_command_sign * right),
        ]
        if self.last_published is not None:
            if math.isclose(cmd[0], self.last_published[0], abs_tol=1e-9) and math.isclose(
                cmd[1], self.last_published[1], abs_tol=1e-9
            ):
                return

        msg = Float64MultiArray()
        msg.data = cmd
        self.cmd_pub.publish(msg)
        if self.last_published is None or (
            not math.isclose(cmd[0], self.last_published[0], abs_tol=1e-6)
            or not math.isclose(cmd[1], self.last_published[1], abs_tol=1e-6)
        ):
            self.get_logger().info(
                f'published wheel command left={cmd[0]:.3f} right={cmd[1]:.3f}'
            )
        self.last_published = cmd



def main(args=None):
    rclpy.init(args=args)
    node = CmdVelBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
