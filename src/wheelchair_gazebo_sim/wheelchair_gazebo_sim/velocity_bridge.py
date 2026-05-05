#!/usr/bin/env python3
"""
轮速桥接节点 — 连接控制器与 Gazebo 仿真

功能:
  1. 订阅 /cmd_wheel_vel (Float64MultiArray) → 转发为 /velocity_controller/commands
  2. 订阅 /joint_states → 差速运动学计算 → 发布 /odom (Odometry)
  3. 发布 odom → base_link TF
  4. reset 时清零轮速命令并重置 odom 积分状态
"""

import math

import rclpy
from gazebo_msgs.msg import ModelStates
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped


class VelocityBridge(Node):
    """轮速桥接 + 里程计节点"""

    def __init__(self):
        super().__init__('velocity_bridge')

        self.declare_parameter('wheel_radius', 0.15)
        self.declare_parameter('wheel_track', 0.50)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('odom_rate', 100.0)
        self.declare_parameter('max_tilt_for_odom_deg', 35.0)
        self.declare_parameter('startup_zero_cmd_sec', 1.2)
        self.declare_parameter('command_topic', '/cmd_wheel_vel')
        self.declare_parameter('controller_topic', '/velocity_controller/commands')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('model_name', 'wheelchair_nav')
        self.declare_parameter('use_ground_truth_pose', True)
        self.declare_parameter('left_wheel_velocity_sign', -1.0)
        self.declare_parameter('right_wheel_velocity_sign', -1.0)

        self.R = float(self.get_parameter('wheel_radius').value)
        self.d = float(self.get_parameter('wheel_track').value)
        self.odom_frame = str(self.get_parameter('odom_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)
        self.max_tilt_for_odom = math.radians(
            float(self.get_parameter('max_tilt_for_odom_deg').value)
        )
        self.command_topic = str(self.get_parameter('command_topic').value)
        self.controller_topic = str(self.get_parameter('controller_topic').value)
        self.startup_zero_cmd_sec = float(self.get_parameter('startup_zero_cmd_sec').value)
        self.publish_tf = bool(self.get_parameter('publish_tf').value)
        self.odom_topic = str(self.get_parameter('odom_topic').value)
        self.model_name = str(self.get_parameter('model_name').value)
        self.use_ground_truth_pose = bool(self.get_parameter('use_ground_truth_pose').value)
        self.left_wheel_velocity_sign = float(
            self.get_parameter('left_wheel_velocity_sign').value
        )
        self.right_wheel_velocity_sign = float(
            self.get_parameter('right_wheel_velocity_sign').value
        )

        self._reset_state()

        self.velocity_pub = self.create_publisher(Float64MultiArray, self.controller_topic, 10)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.velocity_sub = self.create_subscription(
            Float64MultiArray, self.command_topic, self._velocity_cb, 10
        )
        self.joint_sub = self.create_subscription(JointState, '/joint_states', self._joint_cb, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data', self._imu_cb, 10)
        self.model_states_sub = self.create_subscription(
            ModelStates, '/gazebo/model_states', self._model_states_cb, 10
        )
        self.reset_srv = self.create_service(Empty, '~/reset_episode', self._handle_reset_episode)

        odom_rate = float(self.get_parameter('odom_rate').value)
        self.create_timer(1.0 / odom_rate, self._update_odom)
        self.start_time = self.get_clock().now()
        self.startup_zero_timer = self.create_timer(0.05, self._startup_zero_tick)

        self.get_logger().info(
            f'轮速桥接已启动 R={self.R}m d={self.d}m '
            f'cmd={self.command_topic} controller={self.controller_topic} '
            f'odom_frame={self.odom_frame} base_frame={self.base_frame} '
            f'wheel_signs=({self.left_wheel_velocity_sign}, {self.right_wheel_velocity_sign}) '
            f'use_ground_truth_pose={self.use_ground_truth_pose} model_name={self.model_name}'
        )

    def _reset_state(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.left_vel = 0.0
        self.right_vel = 0.0
        self.linear_x = 0.0
        self.linear_y = 0.0
        self.angular_z = 0.0
        self.has_ground_truth_pose = False
        self.last_time = self.get_clock().now()
        self.pitch = 0.0
        self.roll = 0.0

    def _publish_zero_velocity(self):
        cmd = Float64MultiArray()
        cmd.data = [0.0, 0.0]
        self.velocity_pub.publish(cmd)

    def _startup_zero_tick(self):
        elapsed = (self.get_clock().now() - self.start_time).nanoseconds * 1e-9
        if elapsed <= self.startup_zero_cmd_sec:
            self._publish_zero_velocity()
            return
        if self.startup_zero_timer is not None:
            self.startup_zero_timer.cancel()
            self.startup_zero_timer = None

    def _handle_reset_episode(self, _request, response):
        self._reset_state()
        self._publish_zero_velocity()
        self.get_logger().info('已重置 velocity_bridge 内部状态并清零轮速命令')
        return response

    def _velocity_cb(self, msg: Float64MultiArray):
        cmd = Float64MultiArray()
        data = list(msg.data)
        if len(data) >= 2:
            cmd.data = [float(data[0]), float(data[1])]
        elif len(data) == 1:
            cmd.data = [float(data[0]), float(data[0])]
        else:
            cmd.data = [0.0, 0.0]
        self.velocity_pub.publish(cmd)

    def _joint_cb(self, msg: JointState):
        try:
            li = msg.name.index('left_wheel_joint')
            ri = msg.name.index('right_wheel_joint')
            self.left_vel = self.left_wheel_velocity_sign * float(msg.velocity[li])
            self.right_vel = self.right_wheel_velocity_sign * float(msg.velocity[ri])
        except (ValueError, IndexError):
            pass

    def _imu_cb(self, msg: Imu):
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

    def _model_states_cb(self, msg: ModelStates):
        if not self.use_ground_truth_pose:
            return

        try:
            idx = msg.name.index(self.model_name)
        except ValueError:
            return

        pose = msg.pose[idx]
        twist = msg.twist[idx]
        self.x = float(pose.position.x)
        self.y = float(pose.position.y)

        qx = pose.orientation.x
        qy = pose.orientation.y
        qz = pose.orientation.z
        qw = pose.orientation.w
        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        self.yaw = math.atan2(siny_cosp, cosy_cosp)
        self.linear_x = (
            float(twist.linear.x) * math.cos(self.yaw)
            + float(twist.linear.y) * math.sin(self.yaw)
        )
        self.linear_y = (
            -float(twist.linear.x) * math.sin(self.yaw)
            + float(twist.linear.y) * math.cos(self.yaw)
        )
        self.angular_z = float(twist.angular.z)
        self.has_ground_truth_pose = True

    def _update_odom(self):
        now = self.get_clock().now()
        dt = (now - self.last_time).nanoseconds * 1e-9
        self.last_time = now

        if dt <= 0 or dt > 0.5:
            return

        if self.use_ground_truth_pose and not self.has_ground_truth_pose:
            return

        v_l = self.left_vel * self.R
        v_r = self.right_vel * self.R
        v = (v_l + v_r) / 2.0
        w = (v_r - v_l) / self.d

        tipped = (
            abs(self.pitch) > self.max_tilt_for_odom
            or abs(self.roll) > self.max_tilt_for_odom
        )

        if not tipped and not self.use_ground_truth_pose:
            self.x += v * math.cos(self.yaw) * dt
            self.y += v * math.sin(self.yaw) * dt
            self.yaw += w * dt
            self.yaw = math.atan2(math.sin(self.yaw), math.cos(self.yaw))
        else:
            v = self.linear_x if self.use_ground_truth_pose else 0.0
            w = self.angular_z if self.use_ground_truth_pose else 0.0

        qz = math.sin(self.yaw / 2.0)
        qw = math.cos(self.yaw / 2.0)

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
        if self.publish_tf:
            self.tf_broadcaster.sendTransform(tf)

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
        odom.twist.twist.linear.y = self.linear_y if self.use_ground_truth_pose else 0.0
        odom.twist.twist.angular.z = w
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = VelocityBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
