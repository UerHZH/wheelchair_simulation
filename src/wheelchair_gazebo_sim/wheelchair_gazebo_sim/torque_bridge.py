#!/usr/bin/env python3
"""
力矩桥接节点 — 连接 LQR 控制器与 Gazebo 仿真

功能:
  1. 订阅 /cmd_torque (Wrench) → 转发为 /effort_controller/commands (Float64MultiArray)
  2. 订阅 /joint_states → 差速运动学计算 → 发布 /odom (Odometry)
  3. 发布 odom → base_link TF

话题映射:
  LQR 控制器                本节点                    Gazebo / ros2_control
  ─────────────────────────────────────────────────────────────────────────
  /cmd_torque (Wrench)  →  /effort_controller/commands  →  关节力矩
  /imu/data             ←  (Gazebo IMU 插件直发)
  /odom                 ←  本节点计算发布
  /joint_states         ←  joint_state_broadcaster
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Wrench, Quaternion, TransformStamped
from sensor_msgs.msg import JointState, Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster


class TorqueBridge(Node):
    """力矩桥接 + 里程计节点"""

    def __init__(self):
        super().__init__('torque_bridge')

        # ---- 声明参数 ----
        self.declare_parameter('wheel_radius', 0.15)
        self.declare_parameter('wheel_track', 0.50)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_rate', 100.0)
        self.declare_parameter('max_tilt_for_odom_deg', 35.0)

        self.R = self.get_parameter('wheel_radius').value
        self.d = self.get_parameter('wheel_track').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.max_tilt_for_odom = math.radians(
            self.get_parameter('max_tilt_for_odom_deg').value
        )

        # ---- 里程计状态 ----
        self._reset_state()

        # ---- 发布器 ----
        self.effort_pub = self.create_publisher(
            Float64MultiArray, '/effort_controller/commands', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        # ---- 订阅器 ----
        self.torque_sub = self.create_subscription(
            Wrench, '/cmd_torque', self._torque_cb, 10)
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self._joint_cb, 10)
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self._imu_cb, 10)
        self.reset_srv = self.create_service(Empty, '~/reset_episode', self._handle_reset_episode)

        # ---- 里程计定时器 ----
        odom_rate = self.get_parameter('odom_rate').value
        self.create_timer(1.0 / odom_rate, self._update_odom)

        self.get_logger().info(
            f'力矩桥接已启动  R={self.R}m  d={self.d}m  '
            f'odom_frame={self.odom_frame}  base_frame={self.base_frame}')

    # ------------------------------------------------------------------
    def _reset_state(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.last_time = self.get_clock().now()
        self.pitch = 0.0
        self.roll = 0.0

    # ------------------------------------------------------------------
    def _handle_reset_episode(self, _request, response):
        self._reset_state()
        self.get_logger().info('已重置 torque_bridge 内部状态')
        return response

    # ------------------------------------------------------------------
    def _torque_cb(self, msg: Wrench):
        """LQR 力矩 → ros2_control effort 命令"""
        cmd = Float64MultiArray()
        cmd.data = [msg.torque.x, msg.torque.y]   # [τ_L, τ_R]
        self.effort_pub.publish(cmd)

    # ------------------------------------------------------------------
    def _joint_cb(self, msg: JointState):
        """缓存关节速度"""
        try:
            li = msg.name.index('left_wheel_joint')
            ri = msg.name.index('right_wheel_joint')
            self.left_vel = msg.velocity[li]
            self.right_vel = msg.velocity[ri]
        except (ValueError, IndexError):
            pass

    # ------------------------------------------------------------------
    def _imu_cb(self, msg: Imu):
        """缓存姿态，用于倒地时冻结里程计积分"""
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        self.roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        sinp = max(-1.0, min(1.0, sinp))
        self.pitch = math.asin(sinp)

    # ------------------------------------------------------------------
    def _update_odom(self):
        """差速运动学积分 → 发布 /odom + TF"""
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0 or dt > 0.5:
            return

        # 差速运动学
        v_l = self.left_vel * self.R
        v_r = self.right_vel * self.R
        v = (v_l + v_r) / 2.0
        w = (v_r - v_l) / self.d

        tipped = (
            abs(self.pitch) > self.max_tilt_for_odom
            or abs(self.roll) > self.max_tilt_for_odom
        )

        if not tipped:
            # 欧拉积分
            self.x += v * math.cos(self.yaw) * dt
            self.y += v * math.sin(self.yaw) * dt
            self.yaw += w * dt
            self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        else:
            # 倒地后冻结 odom 积分，避免 RViz 持续“漂移前进”
            v = 0.0
            w = 0.0

        # 四元数
        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

        # ---- TF ----
        tf = TransformStamped()
        tf.header.stamp = now.to_msg()
        tf.header.frame_id = self.odom_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.translation.z = 0.0
        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.tf_broadcaster.sendTransform(tf)

        # ---- Odometry ----
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = TorqueBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
