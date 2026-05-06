#!/usr/bin/env python3
"""
Simplified self-balancing controller for the two-wheeled wheelchair.

This keeps the existing ROS interfaces used by the simulation:
  inputs:
    /imu/data
    /odom
    /cmd_vel
    /target_pose
  output:
    /cmd_torque

The executable name stays `lqr_controller` for compatibility with the
existing launch files, but the control law is intentionally simplified
to a small balancing controller adapted from the user's ros2_sbr
reference structure.
"""

import math
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Wrench
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu


def clamp(value: float, low: float, high: float) -> float:
    return float(max(low, min(high, value)))


def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class LQRController(Node):
    """Compatibility node name; internally uses a simplified balancing law."""

    def __init__(self) -> None:
        super().__init__('lqr_controller')

        self._declare_parameters()
        self._load_parameters()

        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.yaw = 0.0
        self.yaw_rate = 0.0
        self.x = 0.0
        self.v = 0.0
        self.v_raw = 0.0

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_vel_time: Optional[object] = None
        self.velocity_ref_state = 0.0

        self.target_x = 0.0
        self.target_yaw = 0.0
        self.target_pose_received = False

        self.int_pitch = 0.0
        self.u_prev = np.zeros(2, dtype=float)

        self.imu_ready = False
        self.odom_ready = False
        self.mode = 'active'
        self.fall_latched = False
        self.fall_recover_timer = 0.0
        self.log_counter = 0
        self.last_terms = {
            'p': 0.0,
            'd': 0.0,
            'i': 0.0,
            'vd': 0.0,
            've': 0.0,
            'vff': 0.0,
            'zb': 0.0,
            'tau_l': 0.0,
            'tau_r': 0.0,
        }

        self.create_subscription(Imu, self.topic_imu, self._imu_callback, 20)
        self.create_subscription(Odometry, self.topic_odom, self._odom_callback, 20)
        self.create_subscription(Twist, self.topic_cmd_vel, self._cmd_vel_callback, 20)
        self.create_subscription(PoseStamped, self.topic_target_pose, self._target_pose_callback, 10)

        self.cmd_pub = self.create_publisher(Wrench, self.topic_cmd_torque, 10)
        self.create_timer(1.0 / self.rate_hz, self._control_loop)

        self.get_logger().info('=' * 56)
        self.get_logger().info('Simplified self-balancing controller started')
        self.get_logger().info(
            f'rate={self.rate_hz:.1f}Hz torque_max={self.torque_max:.1f} '
            f'pitch_ref_max={self.pitch_ref_max_deg:.2f}deg output_sign={self.output_sign:+.0f}'
        )
        self.get_logger().info(
            f'gains: kp_pitch={self.kp_pitch:.2f} kd_pitch={self.kd_pitch:.2f} '
            f'ki_pitch={self.ki_pitch:.2f} kv_damp={self.kp_velocity_damp:.2f} '
            f'kv_err={self.kp_velocity_error:.2f}'
        )
        self.get_logger().info('=' * 56)

    def _declare_parameters(self) -> None:
        self.declare_parameter('control.rate', 100.0)
        self.declare_parameter('control.use_cmd_vel', True)
        self.declare_parameter('control.cmd_vel_timeout_sec', 0.25)
        self.declare_parameter('control.use_target_pose', False)
        self.declare_parameter('control.pitch_sign', 1.0)
        self.declare_parameter('control.odom_velocity_sign', 1.0)
        self.declare_parameter('control.drive_sign', 1.0)
        self.declare_parameter('control.output_sign', -1.0)
        self.declare_parameter('control.debug_log_decimation', 10)

        self.declare_parameter('limits.torque_max', 60.0)
        self.declare_parameter('limits.torque_rate_max', 1200.0)
        self.declare_parameter('limits.pitch_ref_max_deg', 0.35)
        self.declare_parameter('limits.pitch_abort_deg', 6.0)
        self.declare_parameter('limits.fall_lock_pitch_deg', 30.0)
        self.declare_parameter('limits.stable_pitch_deg', 1.2)
        self.declare_parameter('limits.stable_pitch_rate', 0.35)
        self.declare_parameter('limits.fall_recover_hold_sec', 0.8)
        self.declare_parameter('limits.fall_brake_kv', 120.0)
        self.declare_parameter('limits.fall_brake_torque_max', 25.0)
        self.declare_parameter('limits.fall_brake_v_deadband', 0.01)
        self.declare_parameter('limits.cmd_vel_linear_max', 0.03)
        self.declare_parameter('limits.cmd_vel_angular_max', 0.6)
        self.declare_parameter('limits.target_position_deadband', 0.02)
        self.declare_parameter('limits.target_yaw_deadband_deg', 2.0)
        self.declare_parameter('limits.zero_cmd_brake_torque_max', 14.0)

        self.declare_parameter('balance_loop.kp_pitch', 160.0)
        self.declare_parameter('balance_loop.kd_pitch', 36.0)
        self.declare_parameter('balance_loop.ki_pitch', 5.0)
        self.declare_parameter('balance_loop.int_limit', 0.35)
        self.declare_parameter('balance_loop.int_leak', 0.06)
        self.declare_parameter('balance_loop.kp_velocity_damp', 25.0)
        self.declare_parameter('balance_loop.kp_velocity_error', 20.0)
        self.declare_parameter('balance_loop.kp_velocity_ff', 0.0)
        self.declare_parameter('balance_loop.kp_zero_cmd_brake', 0.0)
        self.declare_parameter('recover.pitch_kp_deg_per_deg', 0.6)
        self.declare_parameter('recover.pitch_rate_kp_deg_per_deg_s', 0.03)
        self.declare_parameter('recover.velocity_ref_per_pitch_deg', 0.015)
        self.declare_parameter('recover.velocity_ref_max', 0.10)

        self.declare_parameter('command_loop.pitch_cmd_per_mps_deg', 8.0)
        self.declare_parameter('command_loop.pitch_bias_deg', 0.0)
        self.declare_parameter('command_loop.target_pos_kp_deg_per_m', 4.0)
        self.declare_parameter('command_loop.target_yaw_rate_kp', 1.2)
        self.declare_parameter('command_loop.yaw_rate_kp', 4.5)
        self.declare_parameter('command_loop.yaw_rate_limit', 0.8)
        self.declare_parameter('command_loop.yaw_torque_max', 6.0)
        self.declare_parameter('command_loop.velocity_ref_accel_limit', 0.6)
        self.declare_parameter('command_loop.velocity_ref_decel_limit', 1.6)
        self.declare_parameter('command_loop.velocity_ref_deadband', 0.0005)

        self.declare_parameter('topics.imu', '/imu/data')
        self.declare_parameter('topics.odom', '/odom')
        self.declare_parameter('topics.cmd_torque', '/cmd_torque')
        self.declare_parameter('topics.cmd_vel', '/cmd_vel')
        self.declare_parameter('topics.target_pose', '/target_pose')

    def _load_parameters(self) -> None:
        self.rate_hz = float(self.get_parameter('control.rate').value)
        self.use_cmd_vel = bool(self.get_parameter('control.use_cmd_vel').value)
        self.cmd_vel_timeout_sec = float(self.get_parameter('control.cmd_vel_timeout_sec').value)
        self.use_target_pose = bool(self.get_parameter('control.use_target_pose').value)
        self.pitch_sign = 1.0 if float(self.get_parameter('control.pitch_sign').value) >= 0.0 else -1.0
        self.odom_velocity_sign = (
            1.0 if float(self.get_parameter('control.odom_velocity_sign').value) >= 0.0 else -1.0
        )
        self.drive_sign = 1.0 if float(self.get_parameter('control.drive_sign').value) >= 0.0 else -1.0
        self.output_sign = 1.0 if float(self.get_parameter('control.output_sign').value) >= 0.0 else -1.0
        self.debug_log_decimation = max(1, int(self.get_parameter('control.debug_log_decimation').value))

        self.torque_max = float(self.get_parameter('limits.torque_max').value)
        self.torque_rate_max = float(self.get_parameter('limits.torque_rate_max').value)
        self.pitch_ref_max_deg = float(self.get_parameter('limits.pitch_ref_max_deg').value)
        self.pitch_ref_max = math.radians(self.pitch_ref_max_deg)
        self.pitch_abort = math.radians(float(self.get_parameter('limits.pitch_abort_deg').value))
        self.fall_lock_pitch = math.radians(float(self.get_parameter('limits.fall_lock_pitch_deg').value))
        self.stable_pitch = math.radians(float(self.get_parameter('limits.stable_pitch_deg').value))
        self.stable_pitch_rate = float(self.get_parameter('limits.stable_pitch_rate').value)
        self.fall_recover_hold_sec = float(self.get_parameter('limits.fall_recover_hold_sec').value)
        self.fall_brake_kv = float(self.get_parameter('limits.fall_brake_kv').value)
        self.fall_brake_torque_max = float(self.get_parameter('limits.fall_brake_torque_max').value)
        self.fall_brake_v_deadband = float(self.get_parameter('limits.fall_brake_v_deadband').value)
        self.cmd_vel_linear_max = float(self.get_parameter('limits.cmd_vel_linear_max').value)
        self.cmd_vel_angular_max = float(self.get_parameter('limits.cmd_vel_angular_max').value)
        self.target_position_deadband = float(self.get_parameter('limits.target_position_deadband').value)
        self.target_yaw_deadband = math.radians(
            float(self.get_parameter('limits.target_yaw_deadband_deg').value)
        )
        self.zero_cmd_brake_torque_max = float(
            self.get_parameter('limits.zero_cmd_brake_torque_max').value
        )

        self.kp_pitch = float(self.get_parameter('balance_loop.kp_pitch').value)
        self.kd_pitch = float(self.get_parameter('balance_loop.kd_pitch').value)
        self.ki_pitch = float(self.get_parameter('balance_loop.ki_pitch').value)
        self.int_limit = float(self.get_parameter('balance_loop.int_limit').value)
        self.int_leak = float(self.get_parameter('balance_loop.int_leak').value)
        self.kp_velocity_damp = float(self.get_parameter('balance_loop.kp_velocity_damp').value)
        self.kp_velocity_error = float(self.get_parameter('balance_loop.kp_velocity_error').value)
        self.kp_velocity_ff = float(self.get_parameter('balance_loop.kp_velocity_ff').value)
        self.kp_zero_cmd_brake = float(self.get_parameter('balance_loop.kp_zero_cmd_brake').value)
        self.recover_pitch_kp = math.radians(
            float(self.get_parameter('recover.pitch_kp_deg_per_deg').value)
        )
        self.recover_pitch_rate_kp = math.radians(
            float(self.get_parameter('recover.pitch_rate_kp_deg_per_deg_s').value)
        )
        self.recover_velocity_ref_per_pitch_deg = float(
            self.get_parameter('recover.velocity_ref_per_pitch_deg').value
        )
        self.recover_velocity_ref_max = float(self.get_parameter('recover.velocity_ref_max').value)

        self.pitch_cmd_per_mps = math.radians(
            float(self.get_parameter('command_loop.pitch_cmd_per_mps_deg').value)
        )
        self.pitch_bias = math.radians(float(self.get_parameter('command_loop.pitch_bias_deg').value))
        self.target_pos_kp = math.radians(
            float(self.get_parameter('command_loop.target_pos_kp_deg_per_m').value)
        )
        self.target_yaw_rate_kp = float(self.get_parameter('command_loop.target_yaw_rate_kp').value)
        self.yaw_rate_kp = float(self.get_parameter('command_loop.yaw_rate_kp').value)
        self.yaw_rate_limit = float(self.get_parameter('command_loop.yaw_rate_limit').value)
        self.yaw_torque_max = float(self.get_parameter('command_loop.yaw_torque_max').value)
        self.velocity_ref_accel_limit = float(
            self.get_parameter('command_loop.velocity_ref_accel_limit').value
        )
        self.velocity_ref_decel_limit = float(
            self.get_parameter('command_loop.velocity_ref_decel_limit').value
        )
        self.velocity_ref_deadband = float(self.get_parameter('command_loop.velocity_ref_deadband').value)

        self.topic_imu = str(self.get_parameter('topics.imu').value)
        self.topic_odom = str(self.get_parameter('topics.odom').value)
        self.topic_cmd_torque = str(self.get_parameter('topics.cmd_torque').value)
        self.topic_cmd_vel = str(self.get_parameter('topics.cmd_vel').value)
        self.topic_target_pose = str(self.get_parameter('topics.target_pose').value)

    def _set_mode(self, mode: str) -> None:
        if mode != self.mode:
            self.mode = mode
            self.get_logger().info(f'运动模式切换 -> {mode}')

    def _imu_callback(self, msg: Imu) -> None:
        qx = msg.orientation.x
        qy = msg.orientation.y
        qz = msg.orientation.z
        qw = msg.orientation.w

        sinp = 2.0 * (qw * qy - qz * qx)
        sinp = clamp(sinp, -1.0, 1.0)
        pitch = math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        self.pitch = self.pitch_sign * pitch
        self.pitch_rate = self.pitch_sign * float(msg.angular_velocity.y)
        self.yaw = yaw
        self.imu_ready = True

    def _odom_callback(self, msg: Odometry) -> None:
        self.x = float(msg.pose.pose.position.x)
        self.v_raw = float(msg.twist.twist.linear.x)
        self.v = self.odom_velocity_sign * self.v_raw
        self.yaw_rate = float(msg.twist.twist.angular.z)
        self.odom_ready = True

    def _cmd_vel_callback(self, msg: Twist) -> None:
        self.cmd_v = clamp(float(msg.linear.x), -self.cmd_vel_linear_max, self.cmd_vel_linear_max)
        self.cmd_w = clamp(float(msg.angular.z), -self.cmd_vel_angular_max, self.cmd_vel_angular_max)
        self.last_cmd_vel_time = self.get_clock().now()

    def _target_pose_callback(self, msg: PoseStamped) -> None:
        self.target_pose_received = True
        self.target_x = float(msg.pose.position.x)
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        self.target_yaw = wrap_angle(2.0 * math.atan2(qz, qw))

    def _is_cmd_vel_active(self) -> bool:
        if not self.use_cmd_vel or self.last_cmd_vel_time is None:
            return False
        age_ns = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds
        return age_ns >= 0 and age_ns < int(self.cmd_vel_timeout_sec * 1e9)

    def _publish_torque(self, tau_left: float, tau_right: float) -> None:
        msg = Wrench()
        msg.torque.x = float(tau_left)
        msg.torque.y = float(tau_right)
        self.cmd_pub.publish(msg)

    def _publish_fall_brake(self) -> None:
        if abs(self.v) < self.fall_brake_v_deadband:
            brake = 0.0
        else:
            brake = clamp(
                -self.fall_brake_kv * self.v,
                -self.fall_brake_torque_max,
                self.fall_brake_torque_max,
            )
        self._publish_torque(brake, brake)

    def _update_velocity_ref(self, target: float, dt: float) -> float:
        delta = target - self.velocity_ref_state
        rate_limit = self.velocity_ref_accel_limit
        if abs(target) < abs(self.velocity_ref_state):
            rate_limit = self.velocity_ref_decel_limit
        max_step = max(0.0, rate_limit) * dt
        delta = clamp(delta, -max_step, max_step)
        self.velocity_ref_state += delta
        if abs(self.velocity_ref_state) < self.velocity_ref_deadband:
            self.velocity_ref_state = 0.0
        return self.velocity_ref_state

    def _compute_pitch_ref(self) -> tuple[float, float, float, bool]:
        cmd_vel_active = self._is_cmd_vel_active()
        cmd_motion_requested = cmd_vel_active and (abs(self.cmd_v) > 1e-4 or abs(self.cmd_w) > 1e-3)

        target_motion_requested = False
        if self.use_target_pose and self.target_pose_received:
            pos_err = self.target_x - self.x
            yaw_err = wrap_angle(self.target_yaw - self.yaw)
            target_motion_requested = (
                abs(pos_err) > self.target_position_deadband
                or abs(yaw_err) > self.target_yaw_deadband
            )
        else:
            pos_err = 0.0
            yaw_err = 0.0

        tilt_recover = abs(self.pitch) > self.pitch_abort

        if tilt_recover:
            self._set_mode('active')
            recover_pitch = clamp(
                -(self.recover_pitch_kp * self.pitch + self.recover_pitch_rate_kp * self.pitch_rate),
                -self.pitch_ref_max,
                self.pitch_ref_max,
            )
            velocity_ref = clamp(
                -math.degrees(self.pitch) * self.recover_velocity_ref_per_pitch_deg,
                -self.recover_velocity_ref_max,
                self.recover_velocity_ref_max,
            )
            return self.pitch_bias + recover_pitch, 0.0, velocity_ref, True

        if cmd_motion_requested:
            self._set_mode('active')
            pitch_ref = self.pitch_bias + self.drive_sign * self.pitch_cmd_per_mps * self.cmd_v
            yaw_rate_ref = self.cmd_w
            velocity_ref = self.drive_sign * self.cmd_v
        elif target_motion_requested:
            self._set_mode('active')
            pitch_ref = self.pitch_bias + clamp(
                self.target_pos_kp * pos_err,
                -self.pitch_ref_max,
                self.pitch_ref_max,
            )
            yaw_rate_ref = clamp(
                self.target_yaw_rate_kp * yaw_err,
                -self.yaw_rate_limit,
                self.yaw_rate_limit,
            )
            velocity_ref = clamp(
                pos_err,
                -self.recover_velocity_ref_max,
                self.recover_velocity_ref_max,
            )
        else:
            pitch_ref = self.pitch_bias
            yaw_rate_ref = 0.0
            velocity_ref = 0.0

        pitch_ref = clamp(pitch_ref, -self.pitch_ref_max, self.pitch_ref_max)
        yaw_rate_ref = clamp(yaw_rate_ref, -self.yaw_rate_limit, self.yaw_rate_limit)
        self._set_mode('active')
        motion_requested = cmd_motion_requested or target_motion_requested
        return pitch_ref, yaw_rate_ref, velocity_ref, motion_requested

    def _control_loop(self) -> None:
        if not self.imu_ready or not self.odom_ready:
            return

        dt = 1.0 / self.rate_hz
        pitch_abs = abs(self.pitch)
        pitch_rate_abs = abs(self.pitch_rate)

        if pitch_abs > self.fall_lock_pitch:
            if not self.fall_latched:
                self.get_logger().warn(
                    'fall lock engaged: '
                    f'theta={math.degrees(self.pitch):.2f}deg '
                    f'theta_dot={math.degrees(self.pitch_rate):.2f}deg/s '
                    f'v={self.v:.3f}(raw={self.v_raw:.3f}) '
                    f'terms[p={self.last_terms["p"]:.2f},d={self.last_terms["d"]:.2f},'
                    f'i={self.last_terms["i"]:.2f},vd={self.last_terms["vd"]:.2f},'
                    f've={self.last_terms["ve"]:.2f}] '
                    f'last_tau=[{self.last_terms["tau_l"]:.2f},{self.last_terms["tau_r"]:.2f}] '
                    f'sign[pitch={self.pitch_sign:+.0f},drive={self.drive_sign:+.0f},'
                    f'odom={self.odom_velocity_sign:+.0f},out={self.output_sign:+.0f}]'
                )
            self.fall_latched = True

        if self.fall_latched:
            stable_now = (
                pitch_abs < self.stable_pitch
                and pitch_rate_abs < self.stable_pitch_rate
                and abs(self.v) < 0.08
            )
            if stable_now:
                self.fall_recover_timer += dt
            else:
                self.fall_recover_timer = 0.0

            self.int_pitch = 0.0
            self.u_prev[:] = 0.0
            self._set_mode('fall_lock')
            self._publish_fall_brake()

            if self.fall_recover_timer >= self.fall_recover_hold_sec:
                self.fall_latched = False
                self.fall_recover_timer = 0.0
                self.get_logger().info('fall lock released')
            return

        pitch_ref, yaw_rate_ref, velocity_ref_cmd, motion_requested = self._compute_pitch_ref()
        velocity_ref = self._update_velocity_ref(velocity_ref_cmd, dt)

        theta_err = pitch_ref - self.pitch
        if np.all(np.abs(self.u_prev) < 0.98 * self.torque_max):
            self.int_pitch += theta_err * dt
            self.int_pitch = clamp(self.int_pitch, -self.int_limit, self.int_limit)
        self.int_pitch *= max(0.0, 1.0 - self.int_leak * dt)

        pitch_term = self.kp_pitch * theta_err
        pitch_rate_term = self.kd_pitch * (0.0 - self.pitch_rate)
        integral_term = self.ki_pitch * self.int_pitch
        velocity_damp_term = self.kp_velocity_damp * (0.0 - self.v)
        velocity_error_term = self.kp_velocity_error * (velocity_ref - self.v)
        velocity_ff_term = self.kp_velocity_ff * velocity_ref
        zero_brake_term = 0.0
        if not motion_requested and abs(velocity_ref_cmd) < 1e-5:
            zero_brake_term = clamp(
                self.kp_zero_cmd_brake * (0.0 - self.v),
                -self.zero_cmd_brake_torque_max,
                self.zero_cmd_brake_torque_max,
            )
        body_torque = (
            pitch_term
            + pitch_rate_term
            + integral_term
            + velocity_damp_term
            + velocity_error_term
            + velocity_ff_term
            + zero_brake_term
        )
        yaw_torque = self.yaw_rate_kp * (yaw_rate_ref - self.yaw_rate)
        yaw_torque = clamp(yaw_torque, -self.yaw_torque_max, self.yaw_torque_max)

        u_left = self.output_sign * (body_torque - yaw_torque)
        u_right = self.output_sign * (body_torque + yaw_torque)
        u = np.array([u_left, u_right], dtype=float)

        max_du = self.torque_rate_max / self.rate_hz
        du = np.clip(u - self.u_prev, -max_du, max_du)
        u = self.u_prev + du
        u = np.clip(u, -self.torque_max, self.torque_max)
        self.u_prev = u
        self.last_terms = {
            'p': pitch_term,
            'd': pitch_rate_term,
            'i': integral_term,
            'vd': velocity_damp_term,
            've': velocity_error_term,
            'vff': velocity_ff_term,
            'zb': zero_brake_term,
            'tau_l': float(u[0]),
            'tau_r': float(u[1]),
        }

        self._publish_torque(float(u[0]), float(u[1]))

        self.log_counter += 1
        active_motion = (
            abs(self.pitch) > math.radians(0.05)
            or abs(self.pitch_rate) > math.radians(1.0)
            or abs(self.v) > 0.005
            or abs(velocity_ref) > 0.001
        )
        log_decimation = self.debug_log_decimation if active_motion else max(1, int(self.rate_hz))
        if self.log_counter % log_decimation == 0:
            self.get_logger().info(
                f'mode={self.mode}  '
                f'p={self.x:.3f}m  '
                f'v={self.v:.3f}(raw={self.v_raw:.3f})/{velocity_ref:.3f}m/s  '
                f'θ={math.degrees(self.pitch):.2f}/{math.degrees(pitch_ref):.2f}°  '
                f'ψdot={math.degrees(self.yaw_rate):.2f}/{math.degrees(yaw_rate_ref):.2f}°/s  '
                f'int_pitch={self.int_pitch:.3f}  '
                f'terms[p={pitch_term:.2f},d={pitch_rate_term:.2f},i={integral_term:.2f},'
                f'vd={velocity_damp_term:.2f},ve={velocity_error_term:.2f},'
                f'vff={velocity_ff_term:.2f},zb={zero_brake_term:.2f}]  '
                f'τ_L={u[0]:.2f}  τ_R={u[1]:.2f}  '
                f'sign[pitch={self.pitch_sign:+.0f},drive={self.drive_sign:+.0f},'
                f'odom={self.odom_velocity_sign:+.0f},out={self.output_sign:+.0f}]'
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LQRController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
