#!/usr/bin/env python3
"""
目标位姿发送器 — 用于测试 LQR 位置/航向跟踪

用法:
  ros2 run wheelchair_gazebo_sim target_sender --ros-args \
      -p position:=1.0 -p yaw:=0.5

参数:
  position  : 目标位移 (m)，默认 1.0
  yaw       : 目标偏航角 (rad)，默认 0.0
  rate      : 发布频率 (Hz)，默认 10
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped


class TargetSender(Node):
    def __init__(self):
        super().__init__('target_sender')

        self.declare_parameter('position', 1.0)
        self.declare_parameter('yaw', 0.0)
        self.declare_parameter('rate', 10.0)

        pos = self.get_parameter('position').value
        yaw = self.get_parameter('yaw').value
        rate = self.get_parameter('rate').value

        self.pub = self.create_publisher(PoseStamped, '/target_pose', 10)
        self.timer = self.create_timer(1.0 / rate, self._publish)

        self.pose = PoseStamped()
        self.pose.header.frame_id = 'odom'
        self.pose.pose.position.x = float(pos)
        self.pose.pose.position.y = 0.0
        self.pose.pose.position.z = 0.0
        self.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        self.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        self.get_logger().info(
            f'目标位姿: position={pos}m, yaw={math.degrees(yaw):.1f}°, '
            f'发布到 /target_pose @ {rate}Hz')

    def _publish(self):
        self.pose.header.stamp = self.get_clock().now().to_msg()
        self.pub.publish(self.pose)


def main(args=None):
    rclpy.init(args=args)
    node = TargetSender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
