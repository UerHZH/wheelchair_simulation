#!/usr/bin/env python3
"""
临时 JointState 发布器 — 用于调试 TF/URDF

发布 `/joint_states`，包含 `left_wheel_joint` 和 `right_wheel_joint` 的固定位置（默认 0），
以便 `robot_state_publisher` 将轮子链接的 transform 广播到 /tf，方便在 RViz 中调试。
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState


class JointPublisher(Node):
    def __init__(self):
        super().__init__('publish_joint_states')

        self.declare_parameter('rate', 50.0)
        self.declare_parameter('left_pos', 0.0)
        self.declare_parameter('right_pos', 0.0)

        rate = float(self.get_parameter('rate').value)
        left = float(self.get_parameter('left_pos').value)
        right = float(self.get_parameter('right_pos').value)

        self.pub = self.create_publisher(JointState, '/joint_states', 10)
        self.timer = self.create_timer(1.0 / rate, self._timer_cb)

        self.msg = JointState()
        self.msg.name = ['left_wheel_joint', 'right_wheel_joint']
        self.msg.position = [left, right]
        self.msg.velocity = [0.0, 0.0]
        self.msg.effort = [0.0, 0.0]

        self.get_logger().info(f'Publishing /joint_states for {self.msg.name} @ {rate}Hz')

    def _timer_cb(self):
        self.msg.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.msg)


def main(args=None):
    rclpy.init(args=args)
    node = JointPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
