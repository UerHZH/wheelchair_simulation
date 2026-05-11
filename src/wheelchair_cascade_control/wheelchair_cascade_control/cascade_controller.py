#!/usr/bin/env python3
"""
Cascade controller for two-wheeled self-balancing wheelchair.

Control chain:
  position error -> velocity reference -> pitch reference -> wheel velocity command
"""

import math
from typing import Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def quat_to_euler(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (qw * qz + qx * qy)
    cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


class CascadeController(Node):
    def __init__(self):
        super().__init__('cascade_controller')

        self._declare_params()
        self._load_params()

        self.x = 0.0
        self.v = 0.0
        self.yaw = 0.0
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.yaw_rate = 0.0
        self.roll = 0.0

        self.target_x_cmd = self.target_x
        self.target_yaw_cmd = self.target_yaw
        self.target_x = self.target_x
        self.target_yaw = self.target_yaw

        self.v_ref = 0.0
        self.v_ref_prev = 0.0
        self.accel_ref = 0.0
        self.yaw_rate_ref = 0.0
        self.pitch_ref = self.pitch_bias
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_vel_time = None
        self.v_raw = 0.0

        self.int_v = 0.0
        self.int_vel = 0.0
        self.int_theta = 0.0
        self.int_yaw_rate = 0.0

        self.u_l_prev = 0.0
        self.u_r_prev = 0.0

        self.mode = 'balance_only'
        self.stable_timer = 0.0
        self.mode_timer = 0.0
        self.fall_latched = False
        self.fall_recover_timer = 0.0
        self.cmd_release_timer = 0.0
        self.opposite_motion_timer = 0.0
        self.auto_flip_count = 0
        self.imu_ready = False
        self.odom_ready = False
        self._log_counter = 0
        self.last_terms = {
            'vel_p': 0.0,
            'vel_i': 0.0,
            'pitch_p': 0.0,
            'pitch_d': 0.0,
            'pitch_i': 0.0,
            'v_damp': 0.0,
            'yaw_p': 0.0,
            'yaw_i': 0.0,
            'u_l': 0.0,
            'u_r': 0.0,
        }

        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        self.create_subscription(Imu, self.topic_imu, self._imu_cb, imu_qos)
        self.create_subscription(Odometry, self.topic_odom, self._odom_cb, 20)
        self.create_subscription(PoseStamped, self.topic_target, self._target_cb, 20)
        self.create_subscription(Twist, self.topic_cmd_vel, self._cmd_vel_cb, 20)
        self.cmd_pub = self.create_publisher(Float64MultiArray, self.topic_cmd_wheel_vel, 20)

        self.create_timer(1.0 / self.rate_hz, self._control_loop)

        self.get_logger().info('Cascade controller started')
        self.get_logger().info(
            f'limits wheel_velocity={self.wheel_velocity_max:.1f}, wheel_velocity_rate={self.wheel_velocity_rate_max:.1f}, '
            f'velocity={self.velocity_max:.3f}'
        )

    def _declare_params(self):
        self.declare_parameter('control.rate_hz', 100.0)
        self.declare_parameter('control.use_cmd_vel', True)
        self.declare_parameter('control.enable_mode_switching', False)
        self.declare_parameter('control.cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('control.cmd_release_hold_sec', 1.2)
        self.declare_parameter('control.cmd_release_speed_gate', 0.12)
        self.declare_parameter('control.debug_log_decimation', 10)
        self.declare_parameter('control.pitch_sign', 1.0)
        self.declare_parameter('control.drive_sign', 1.0)
        self.declare_parameter('control.odom_velocity_sign', 1.0)
        self.declare_parameter('control.output_sign', 1.0)
        self.declare_parameter('control.fall_recover_hold_sec', 0.8)
        self.declare_parameter('control.opposite_motion_hold_sec', 0.35)
        self.declare_parameter('control.auto_flip_drive_sign', True)
        self.declare_parameter('control.auto_flip_max_count', 2)
        self.declare_parameter('control.recover_pitch_k', 0.7)
        self.declare_parameter('control.recover_pitch_rate_k', 0.06)
        self.declare_parameter('control.recover_velocity_max', 0.22)

        self.declare_parameter('limits.torque_max', 120.0)
        self.declare_parameter('limits.torque_rate_max', 250.0)
        self.declare_parameter('limits.wheel_radius', 0.15)
        self.declare_parameter('limits.wheel_track', 0.5)
        self.declare_parameter('limits.wheel_velocity_max', 30.0)
        self.declare_parameter('limits.wheel_velocity_rate_max', 250.0)
        self.declare_parameter('limits.balance_wheel_velocity_max', 12.0)
        self.declare_parameter('limits.balance_wheel_velocity_rate_max', 160.0)
        self.declare_parameter('limits.velocity_max', 0.25)
        self.declare_parameter('limits.position_err_max', 0.4)
        self.declare_parameter('limits.pitch_ref_max_deg', 4.0)
        self.declare_parameter('limits.pitch_abort_deg', 12.0)
        self.declare_parameter('limits.pitch_emergency_cut_deg', 25.0)
        self.declare_parameter('limits.fall_lock_pitch_deg', 30.0)
        self.declare_parameter('limits.fall_brake_kv', 60.0)
        self.declare_parameter('limits.fall_brake_torque_max', 10.0)
        self.declare_parameter('limits.fall_brake_v_deadband', 0.01)
        self.declare_parameter('limits.cmd_vel_linear_max', 0.30)
        self.declare_parameter('limits.cmd_vel_angular_max', 1.0)

        self.declare_parameter('target.position', 0.0)
        self.declare_parameter('target.yaw', 0.0)
        self.declare_parameter('target.pitch_bias', 0.0)
        self.declare_parameter('target.pitch_bias_limit', 0.06)

        self.declare_parameter('state_machine.stable_pitch_deg', 1.2)
        self.declare_parameter('state_machine.stable_pitch_rate', 0.35)
        self.declare_parameter('state_machine.stable_hold_sec', 1.0)
        self.declare_parameter('state_machine.creep_hold_sec', 1.5)
        self.declare_parameter('state_machine.creep_velocity_max', 0.04)
        self.declare_parameter('state_machine.creep_yaw_rate_max', 0.20)
        self.declare_parameter('state_machine.enable_normal_move', True)
        self.declare_parameter('state_machine.motion_position_deadband', 0.01)
        self.declare_parameter('state_machine.motion_yaw_deadband_deg', 2.0)

        self.declare_parameter('outer.kp_position', 1.2)
        self.declare_parameter('outer.ki_position', 0.2)
        self.declare_parameter('outer.kp_yaw', 1.2)

        self.declare_parameter('velocity_loop.kp', 1.5)
        self.declare_parameter('velocity_loop.ki', 1.0)
        self.declare_parameter('velocity_loop.accel_ref_max', 1.2)
        self.declare_parameter('velocity_loop.accel_ref_slew', 3.0)
        self.declare_parameter('velocity_loop.pitch_ff_velocity', 0.10)
        self.declare_parameter('velocity_loop.pitch_ff_accel', 0.08)
        self.declare_parameter('velocity_loop.v_ref_slew', 0.30)
        self.declare_parameter('velocity_loop.int_limit', 0.8)

        self.declare_parameter('balance_loop.kp_pitch', 110.0)
        self.declare_parameter('balance_loop.kd_pitch', 26.0)
        self.declare_parameter('balance_loop.ki_pitch', 18.0)
        self.declare_parameter('balance_loop.int_limit', 0.35)
        self.declare_parameter('balance_loop.int_leak', 0.04)
        self.declare_parameter('balance_loop.recenter_pitch_deg', 1.5)
        self.declare_parameter('balance_loop.output_sign', 1.0)
        self.declare_parameter('balance_loop.kp_velocity_damp', 8.0)
        self.declare_parameter('balance_loop.velocity_damp_max', 0.8)
        self.declare_parameter('balance_loop.core_to_velocity_scale', 0.02)
        self.declare_parameter('balance_loop.linear_velocity_cmd_max', 0.20)
        self.declare_parameter('balance_loop.recover_linear_velocity_cmd_max', 0.45)
        self.declare_parameter('balance_loop.recover_start_pitch_deg', 5.0)
        self.declare_parameter('balance_loop.recover_full_pitch_deg', 20.0)
        self.declare_parameter('balance_loop.command_pitch_gate_start_deg', 1.0)
        self.declare_parameter('balance_loop.command_pitch_gate_stop_deg', 6.0)

        self.declare_parameter('yaw_loop.kp_yaw_rate', 8.0)
        self.declare_parameter('yaw_loop.ki_yaw_rate', 2.0)
        self.declare_parameter('yaw_loop.int_limit', 0.5)
        self.declare_parameter('yaw_loop.yaw_rate_cmd_max', 1.0)
        self.declare_parameter('yaw_loop.pitch_gate_start_deg', 2.0)
        self.declare_parameter('yaw_loop.pitch_gate_stop_deg', 8.0)
        self.declare_parameter('yaw_loop.pitch_rate_gate_start_deg_s', 25.0)
        self.declare_parameter('yaw_loop.pitch_rate_gate_stop_deg_s', 120.0)
        self.declare_parameter('yaw_loop.ref_slew', 0.6)

        self.declare_parameter('topics.imu', '/imu/data')
        self.declare_parameter('topics.odom', '/odom')
        self.declare_parameter('topics.target_pose', '/target_pose')
        self.declare_parameter('topics.cmd_vel', '/cmd_vel')
        self.declare_parameter('topics.cmd_wheel_vel', '/cmd_wheel_vel')

    def _load_params(self):
        self.rate_hz = float(self.get_parameter('control.rate_hz').value)
        self.use_cmd_vel = bool(self.get_parameter('control.use_cmd_vel').value)
        self.enable_mode_switching = bool(
            self.get_parameter('control.enable_mode_switching').value
        )
        self.cmd_vel_timeout_sec = float(self.get_parameter('control.cmd_vel_timeout_sec').value)
        self.cmd_release_hold_sec = float(self.get_parameter('control.cmd_release_hold_sec').value)
        self.cmd_release_speed_gate = float(self.get_parameter('control.cmd_release_speed_gate').value)
        self.debug_log_decimation = max(1, int(self.get_parameter('control.debug_log_decimation').value))
        self.pitch_sign = 1.0 if float(self.get_parameter('control.pitch_sign').value) >= 0.0 else -1.0
        self.drive_sign = 1.0 if float(self.get_parameter('control.drive_sign').value) >= 0.0 else -1.0
        self.output_sign = 1.0 if float(self.get_parameter('control.output_sign').value) >= 0.0 else -1.0
        self.odom_velocity_sign = (
            1.0 if float(self.get_parameter('control.odom_velocity_sign').value) >= 0.0 else -1.0
        )
        self.fall_recover_hold_sec = float(self.get_parameter('control.fall_recover_hold_sec').value)
        self.opposite_motion_hold_sec = float(self.get_parameter('control.opposite_motion_hold_sec').value)
        self.auto_flip_drive_sign = bool(self.get_parameter('control.auto_flip_drive_sign').value)
        self.auto_flip_max_count = int(self.get_parameter('control.auto_flip_max_count').value)
        self.recover_pitch_k = float(self.get_parameter('control.recover_pitch_k').value)
        self.recover_pitch_rate_k = float(self.get_parameter('control.recover_pitch_rate_k').value)
        self.recover_velocity_max = float(self.get_parameter('control.recover_velocity_max').value)

        self.torque_max = float(self.get_parameter('limits.torque_max').value)
        self.torque_rate_max = float(self.get_parameter('limits.torque_rate_max').value)
        self.wheel_radius = float(self.get_parameter('limits.wheel_radius').value)
        self.wheel_track = float(self.get_parameter('limits.wheel_track').value)
        self.wheel_velocity_max = float(self.get_parameter('limits.wheel_velocity_max').value)
        self.wheel_velocity_rate_max = float(self.get_parameter('limits.wheel_velocity_rate_max').value)
        self.balance_wheel_velocity_max = float(
            self.get_parameter('limits.balance_wheel_velocity_max').value
        )
        self.balance_wheel_velocity_rate_max = float(
            self.get_parameter('limits.balance_wheel_velocity_rate_max').value
        )
        self.velocity_max = float(self.get_parameter('limits.velocity_max').value)
        self.position_err_max = float(self.get_parameter('limits.position_err_max').value)
        self.pitch_ref_max = math.radians(float(self.get_parameter('limits.pitch_ref_max_deg').value))
        self.pitch_abort = math.radians(float(self.get_parameter('limits.pitch_abort_deg').value))
        self.pitch_emergency_cut = math.radians(float(self.get_parameter('limits.pitch_emergency_cut_deg').value))
        self.fall_lock_pitch = math.radians(float(self.get_parameter('limits.fall_lock_pitch_deg').value))
        self.fall_brake_kv = float(self.get_parameter('limits.fall_brake_kv').value)
        self.fall_brake_torque_max = float(self.get_parameter('limits.fall_brake_torque_max').value)
        self.fall_brake_v_deadband = float(self.get_parameter('limits.fall_brake_v_deadband').value)
        self.cmd_vel_linear_max = float(self.get_parameter('limits.cmd_vel_linear_max').value)
        self.cmd_vel_angular_max = float(self.get_parameter('limits.cmd_vel_angular_max').value)

        self.target_x = float(self.get_parameter('target.position').value)
        self.target_yaw = float(self.get_parameter('target.yaw').value)
        pitch_bias = float(self.get_parameter('target.pitch_bias').value)
        pitch_bias_limit = abs(float(self.get_parameter('target.pitch_bias_limit').value))
        self.pitch_bias = clamp(pitch_bias, -pitch_bias_limit, pitch_bias_limit)

        self.stable_pitch = math.radians(float(self.get_parameter('state_machine.stable_pitch_deg').value))
        self.stable_pitch_rate = float(self.get_parameter('state_machine.stable_pitch_rate').value)
        self.stable_hold_sec = float(self.get_parameter('state_machine.stable_hold_sec').value)
        self.creep_hold_sec = float(self.get_parameter('state_machine.creep_hold_sec').value)
        self.creep_velocity_max = float(self.get_parameter('state_machine.creep_velocity_max').value)
        self.creep_yaw_rate_max = float(self.get_parameter('state_machine.creep_yaw_rate_max').value)
        self.enable_normal_move = bool(self.get_parameter('state_machine.enable_normal_move').value)
        self.motion_position_deadband = float(self.get_parameter('state_machine.motion_position_deadband').value)
        self.motion_yaw_deadband = math.radians(
            float(self.get_parameter('state_machine.motion_yaw_deadband_deg').value)
        )

        self.kp_pos = float(self.get_parameter('outer.kp_position').value)
        self.ki_pos = float(self.get_parameter('outer.ki_position').value)
        self.kp_yaw = float(self.get_parameter('outer.kp_yaw').value)

        self.kp_v = float(self.get_parameter('velocity_loop.kp').value)
        self.ki_v = float(self.get_parameter('velocity_loop.ki').value)
        self.accel_ref_max = float(self.get_parameter('velocity_loop.accel_ref_max').value)
        self.accel_ref_slew = float(self.get_parameter('velocity_loop.accel_ref_slew').value)
        self.pitch_ff_v = float(self.get_parameter('velocity_loop.pitch_ff_velocity').value)
        self.pitch_ff_a = float(self.get_parameter('velocity_loop.pitch_ff_accel').value)
        self.v_ref_slew = float(self.get_parameter('velocity_loop.v_ref_slew').value)
        self.int_v_limit = float(self.get_parameter('velocity_loop.int_limit').value)

        self.kp_theta = float(self.get_parameter('balance_loop.kp_pitch').value)
        self.kd_theta = float(self.get_parameter('balance_loop.kd_pitch').value)
        self.ki_theta = float(self.get_parameter('balance_loop.ki_pitch').value)
        self.int_theta_limit = float(self.get_parameter('balance_loop.int_limit').value)
        self.int_theta_leak = float(self.get_parameter('balance_loop.int_leak').value)
        self.recenter_pitch = math.radians(float(self.get_parameter('balance_loop.recenter_pitch_deg').value))
        self.balance_output_sign = float(self.get_parameter('balance_loop.output_sign').value)
        self.kp_velocity_damp = float(self.get_parameter('balance_loop.kp_velocity_damp').value)
        self.velocity_damp_max = float(self.get_parameter('balance_loop.velocity_damp_max').value)
        self.core_to_velocity_scale = float(
            self.get_parameter('balance_loop.core_to_velocity_scale').value
        )
        self.linear_velocity_cmd_max = float(
            self.get_parameter('balance_loop.linear_velocity_cmd_max').value
        )
        self.recover_linear_velocity_cmd_max = float(
            self.get_parameter('balance_loop.recover_linear_velocity_cmd_max').value
        )
        self.recover_start_pitch = math.radians(
            float(self.get_parameter('balance_loop.recover_start_pitch_deg').value)
        )
        self.recover_full_pitch = math.radians(
            float(self.get_parameter('balance_loop.recover_full_pitch_deg').value)
        )
        self.command_pitch_gate_start = math.radians(
            float(self.get_parameter('balance_loop.command_pitch_gate_start_deg').value)
        )
        self.command_pitch_gate_stop = math.radians(
            float(self.get_parameter('balance_loop.command_pitch_gate_stop_deg').value)
        )

        self.kp_yaw_rate = float(self.get_parameter('yaw_loop.kp_yaw_rate').value)
        self.ki_yaw_rate = float(self.get_parameter('yaw_loop.ki_yaw_rate').value)
        self.int_yaw_rate_limit = float(self.get_parameter('yaw_loop.int_limit').value)
        self.yaw_rate_cmd_max = float(self.get_parameter('yaw_loop.yaw_rate_cmd_max').value)
        self.yaw_pitch_gate_start = math.radians(
            float(self.get_parameter('yaw_loop.pitch_gate_start_deg').value)
        )
        self.yaw_pitch_gate_stop = math.radians(
            float(self.get_parameter('yaw_loop.pitch_gate_stop_deg').value)
        )
        self.yaw_pitch_rate_gate_start = math.radians(
            float(self.get_parameter('yaw_loop.pitch_rate_gate_start_deg_s').value)
        )
        self.yaw_pitch_rate_gate_stop = math.radians(
            float(self.get_parameter('yaw_loop.pitch_rate_gate_stop_deg_s').value)
        )
        self.yaw_ref_slew = float(self.get_parameter('yaw_loop.ref_slew').value)

        self.topic_imu = str(self.get_parameter('topics.imu').value)
        self.topic_odom = str(self.get_parameter('topics.odom').value)
        self.topic_target = str(self.get_parameter('topics.target_pose').value)
        self.topic_cmd_vel = str(self.get_parameter('topics.cmd_vel').value)
        self.topic_cmd_wheel_vel = str(self.get_parameter('topics.cmd_wheel_vel').value)

    def _imu_cb(self, msg: Imu):
        self.roll, pitch_raw, yaw_from_imu = quat_to_euler(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        self.pitch = self.pitch_sign * pitch_raw
        self.pitch_rate = self.pitch_sign * float(msg.angular_velocity.y)
        self.yaw_rate = float(msg.angular_velocity.z)
        if not self.odom_ready:
            self.yaw = yaw_from_imu
        self.imu_ready = True

    def _odom_cb(self, msg: Odometry):
        self.x = float(msg.pose.pose.position.x)
        self.v_raw = float(msg.twist.twist.linear.x)
        self.v = self.odom_velocity_sign * self.v_raw
        _, _, self.yaw = quat_to_euler(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        self.odom_ready = True

    def _target_cb(self, msg: PoseStamped):
        self.target_x_cmd = float(msg.pose.position.x)
        self.target_yaw_cmd = 2.0 * math.atan2(msg.pose.orientation.z, msg.pose.orientation.w)
        self.get_logger().info(
            f'target updated: x={self.target_x_cmd:.2f}, yaw={math.degrees(self.target_yaw_cmd):.1f}deg'
        )

    def _cmd_vel_cb(self, msg: Twist):
        self.cmd_v = clamp(float(msg.linear.x), -self.cmd_vel_linear_max, self.cmd_vel_linear_max)
        self.cmd_w = clamp(float(msg.angular.z), -self.cmd_vel_angular_max, self.cmd_vel_angular_max)
        self.last_cmd_vel_time = self.get_clock().now()

    def _set_mode(self, mode: str):
        if not self.enable_mode_switching and mode in (
            'balance_only',
            'velocity_cmd',
            'creep_move',
            'normal_move',
        ):
            mode = 'active'

        if mode != self.mode:
            self.mode = mode
            self.mode_timer = 0.0
            if mode == 'balance_only':
                self.v_ref = 0.0
                self.accel_ref = 0.0
                self.yaw_rate_ref = 0.0
                self.int_v *= 0.6
                self.int_vel = 0.0
                self.int_theta = 0.0
                self.int_yaw_rate = 0.0
                self.opposite_motion_timer = 0.0
                # Avoid carrying very large wheel-velocity state into balance-only.
                self.u_l_prev = clamp(
                    self.u_l_prev,
                    -self.balance_wheel_velocity_max,
                    self.balance_wheel_velocity_max,
                )
                self.u_r_prev = clamp(
                    self.u_r_prev,
                    -self.balance_wheel_velocity_max,
                    self.balance_wheel_velocity_max,
                )
            if mode == 'velocity_cmd' or mode == 'active':
                self.cmd_release_timer = 0.0
            self.get_logger().info(f'mode -> {mode}')

    def _publish_wheel_velocity(self, left: float, right: float):
        cmd = Float64MultiArray()
        cmd.data = [float(left), float(right)]
        self.cmd_pub.publish(cmd)

    def _publish_zero_wheel_velocity(self):
        self._publish_wheel_velocity(0.0, 0.0)

    def _publish_fall_brake_velocity(self):
        v_for_brake = self.v
        if abs(v_for_brake) < self.fall_brake_v_deadband:
            brake = 0.0
        else:
            brake = -self.fall_brake_kv * v_for_brake / max(self.wheel_radius, 1e-6)
            brake = clamp(brake, -self.wheel_velocity_max, self.wheel_velocity_max)
        self._publish_wheel_velocity(brake, brake)

    def _body_to_wheel_velocity(self, linear_velocity: float, yaw_rate: float) -> Tuple[float, float]:
        linear_velocity *= self.output_sign
        yaw_rate *= self.output_sign
        left = (linear_velocity - 0.5 * self.wheel_track * yaw_rate) / max(self.wheel_radius, 1e-6)
        right = (linear_velocity + 0.5 * self.wheel_track * yaw_rate) / max(self.wheel_radius, 1e-6)
        return left, right

    def _slew(self, current: float, target: float, rate: float, dt: float) -> float:
        step = max(rate, 0.0) * dt
        return float(current + np.clip(target - current, -step, step))

    def _gate_linear(self, value: float, start: float, stop: float) -> float:
        if stop <= start:
            return 1.0 if value <= start else 0.0
        gate = 1.0 - (value - start) / (stop - start)
        return clamp(gate, 0.0, 1.0)

    def _update_mode(self, dt: float):
        self.mode_timer += dt
        pitch_abs = abs(self.pitch)
        pitch_rate_abs = abs(self.pitch_rate)
        pos_err = abs(self.target_x - self.x)
        yaw_err = abs(wrap_angle(self.target_yaw - self.yaw))
        motion_requested = (
            pos_err > self.motion_position_deadband or yaw_err > self.motion_yaw_deadband
        )
        stable_now = (pitch_abs < self.stable_pitch and pitch_rate_abs < self.stable_pitch_rate)

        if stable_now:
            self.stable_timer += dt
        else:
            self.stable_timer = 0.0

        if pitch_abs > self.pitch_abort:
            self._set_mode('balance_only')
            return

        if not motion_requested:
            self._set_mode('balance_only')
            return

        if self.mode == 'balance_only':
            if self.stable_timer >= self.stable_hold_sec:
                self._set_mode('creep_move')
        elif self.mode == 'creep_move':
            if not stable_now:
                self._set_mode('balance_only')
                return
            if self.enable_normal_move and self.mode_timer >= self.creep_hold_sec:
                self._set_mode('normal_move')
        else:
            if not stable_now:
                self._set_mode('creep_move')

    def _control_loop(self):
        if not self.imu_ready or not self.odom_ready:
            return
        dt = 1.0 / self.rate_hz
        now = self.get_clock().now()

        cmd_vel_active = False
        if self.use_cmd_vel and self.last_cmd_vel_time is not None:
            age_ns = (now - self.last_cmd_vel_time).nanoseconds
            cmd_vel_active = age_ns >= 0 and age_ns < int(self.cmd_vel_timeout_sec * 1e9)

        # update stability timer for both target mode and cmd_vel mode
        pitch_abs = abs(self.pitch)
        pitch_rate_abs = abs(self.pitch_rate)
        stable_now = (pitch_abs < self.stable_pitch and pitch_rate_abs < self.stable_pitch_rate)
        if stable_now:
            self.stable_timer += dt
        else:
            self.stable_timer = 0.0

        # Fall lock is checked in the main loop so it works for both cmd_vel mode and target mode.
        if pitch_abs > self.fall_lock_pitch:
            if not self.fall_latched:
                self.get_logger().warn(
                    'fall lock engaged: '
                    f'theta={math.degrees(self.pitch):.2f}deg '
                    f'theta_dot={math.degrees(self.pitch_rate):.2f}deg/s '
                    f'v={self.v:.3f}(raw={self.v_raw:.3f}) v_ref={self.v_ref:.3f} '
                    f'a_ref={self.accel_ref:.3f} pitch_ref={math.degrees(self.pitch_ref):.2f}deg '
                    f'cmd_v={self.cmd_v:.3f} drive_sign={self.drive_sign:+.0f} '
                    f'pitch_sign={self.pitch_sign:+.0f} out_sign={self.balance_output_sign:+.0f} '
                    'wheel velocity output forced to brake'
                )
            self.fall_latched = True

        if self.fall_latched:
            recover_now = (
                pitch_abs < self.stable_pitch
                and pitch_rate_abs < self.stable_pitch_rate
                and abs(self.v) < 0.08
            )
            if recover_now:
                self.fall_recover_timer += dt
            else:
                self.fall_recover_timer = 0.0

            self.v_ref = 0.0
            self.accel_ref = 0.0
            self.yaw_rate_ref = 0.0
            self.int_v = 0.0
            self.int_vel = 0.0
            self.int_theta = 0.0
            self.int_yaw_rate = 0.0
            self.u_l_prev = 0.0
            self.u_r_prev = 0.0
            self._set_mode('balance_only')
            self._publish_fall_brake_velocity()

            if self.fall_recover_timer >= self.fall_recover_hold_sec:
                self.fall_latched = False
                self.fall_recover_timer = 0.0
                self.get_logger().info('fall lock released')
            return

        # target smoothing
        self.target_x = self._slew(self.target_x, self.target_x_cmd, 0.20, dt)
        self.target_yaw = wrap_angle(self._slew(self.target_yaw, self.target_yaw_cmd, 0.5, dt))

        moving_cmd = False
        if self.use_cmd_vel:
            moving_cmd = cmd_vel_active and (abs(self.cmd_v) > 1e-4 or abs(self.cmd_w) > 1e-3)
            if self.enable_mode_switching:
                if cmd_vel_active:
                    self.cmd_release_timer = 0.0
                    self._set_mode('velocity_cmd')
                else:
                    release_hold_active = (
                        self.mode == 'velocity_cmd'
                        and (
                            abs(self.v) > self.cmd_release_speed_gate
                            or abs(self.pitch) > self.stable_pitch
                            or abs(self.v_ref) > 0.005
                        )
                        and self.cmd_release_timer < self.cmd_release_hold_sec
                    )
                    if release_hold_active:
                        self.cmd_release_timer += dt
                        self._set_mode('velocity_cmd')
                        moving_cmd = False
                    else:
                        self.cmd_release_timer = 0.0
                        self._set_mode('balance_only')
                        moving_cmd = False
            else:
                self._set_mode('active')
                if not cmd_vel_active:
                    moving_cmd = False
        else:
            self._update_mode(dt)

        # outer: position -> velocity
        pos_err = clamp(self.target_x - self.x, -self.position_err_max, self.position_err_max)
        yaw_err = wrap_angle(self.target_yaw - self.yaw)
        yaw_err = clamp(yaw_err, -0.5, 0.5)

        tilt_recover = pitch_abs > self.pitch_abort

        cmd_control_mode = self.use_cmd_vel and (
            self.mode == 'velocity_cmd' or not self.enable_mode_switching
        )
        hold_balance_mode = (self.mode == 'balance_only') or (
            self.use_cmd_vel and (not self.enable_mode_switching) and (not moving_cmd) and (not cmd_vel_active)
        )

        if cmd_control_mode:
            if tilt_recover:
                v_recover = -(
                    self.recover_pitch_k * self.pitch
                    + self.recover_pitch_rate_k * self.pitch_rate
                )
                v_ref_target = clamp(v_recover, -self.recover_velocity_max, self.recover_velocity_max)
                yaw_rate_ref_target = 0.0
                self.int_v *= 0.9
                self.int_vel = 0.0
            elif moving_cmd:
                v_ref_target = self.drive_sign * self.cmd_v
                yaw_rate_ref_target = self.cmd_w
                self.int_v *= 0.98
            else:
                v_ref_target = 0.0
                yaw_rate_ref_target = 0.0
                self.int_v *= 0.98
                self.int_vel = 0.0
        elif self.mode == 'balance_only':
            v_ref_target = 0.0
            yaw_rate_ref_target = 0.0
            self.int_v *= 0.98
            self.int_vel = 0.0
        else:
            self.int_v += pos_err * dt
            self.int_v = clamp(self.int_v, -self.int_v_limit, self.int_v_limit)
            v_ref_target = self.kp_pos * pos_err + self.ki_pos * self.int_v
            yaw_rate_ref_target = self.kp_yaw * yaw_err

            if self.mode == 'creep_move':
                v_cap = min(self.velocity_max, self.creep_velocity_max)
                yaw_cap = self.creep_yaw_rate_max
            else:
                v_cap = self.velocity_max
                yaw_cap = 1.0
            v_ref_target = clamp(v_ref_target, -v_cap, v_cap)
            yaw_rate_ref_target = clamp(yaw_rate_ref_target, -yaw_cap, yaw_cap)

        self.v_ref_prev = self.v_ref
        self.v_ref = self._slew(self.v_ref, v_ref_target, self.v_ref_slew, dt)
        self.yaw_rate_ref = self._slew(self.yaw_rate_ref, yaw_rate_ref_target, self.yaw_ref_slew, dt)

        # Opposite-motion protection:
        # if command asks one direction but measured velocity stays opposite, stop motion command.
        if (
            cmd_control_mode
            and not tilt_recover
            and abs(self.v_ref) > 0.005
            and abs(self.v) > 0.01
        ):
            if self.v_ref * self.v < 0.0:
                self.opposite_motion_timer += dt
            else:
                self.opposite_motion_timer = 0.0
            if self.opposite_motion_timer >= self.opposite_motion_hold_sec:
                flipped = False
                if self.auto_flip_drive_sign and self.auto_flip_count < self.auto_flip_max_count:
                    self.drive_sign *= -1.0
                    self.auto_flip_count += 1
                    flipped = True
                    self.get_logger().warn(
                        f'opposite motion detected; auto flipped control.drive_sign '
                        f'to {self.drive_sign:+.0f} (count={self.auto_flip_count})'
                    )
                else:
                    self.get_logger().warn(
                        'opposite motion detected; forcing balance_only. '
                        'Check control.drive_sign or control.odom_velocity_sign.'
                    )
                self.opposite_motion_timer = 0.0
                self._set_mode('balance_only')
                self.v_ref = 0.0
                self.accel_ref = 0.0
                self.yaw_rate_ref = 0.0
                self.int_vel = 0.0
                self.int_v = 0.0
                if not flipped:
                    self._publish_zero_wheel_velocity()
                return

        # Balance-only recentering: avoid long-term integrator drift when vehicle is near upright.
        if (
            hold_balance_mode
            and abs(self.pitch) < self.recenter_pitch
            and abs(self.v) < 0.08
        ):
            self.v_ref = 0.0
            self.accel_ref = 0.0
            self.yaw_rate_ref = 0.0
            self.int_vel = 0.0
            self.int_v *= 0.98

        # Prioritize balance when tilt or pitch rate grows: suppress yaw control authority.
        yaw_pitch_gate = self._gate_linear(
            abs(self.pitch),
            self.yaw_pitch_gate_start,
            self.yaw_pitch_gate_stop,
        )
        yaw_pitch_rate_gate = self._gate_linear(
            abs(self.pitch_rate),
            self.yaw_pitch_rate_gate_start,
            self.yaw_pitch_rate_gate_stop,
        )
        yaw_balance_gate = min(yaw_pitch_gate, yaw_pitch_rate_gate)
        self.yaw_rate_ref *= yaw_balance_gate
        if yaw_balance_gate < 0.5:
            self.int_yaw_rate *= 0.9

        command_balance_gate = self._gate_linear(
            abs(self.pitch),
            self.command_pitch_gate_start,
            self.command_pitch_gate_stop,
        )
        if command_balance_gate < 1.0:
            self.v_ref *= command_balance_gate
            self.accel_ref *= command_balance_gate
            self.int_vel *= command_balance_gate

        # emergency: if already beyond recoverable tilt, cut wheel velocity to avoid dragging.
        if pitch_abs > self.pitch_emergency_cut:
            self.fall_latched = True
            self.fall_recover_timer = 0.0
            self._publish_zero_wheel_velocity()
            return

        # velocity -> acceleration reference -> pitch reference
        v_err = self.v_ref - self.v
        if hold_balance_mode or tilt_recover:
            self.int_vel = 0.0
            accel_target = 0.0
            vel_p_term = 0.0
            vel_i_term = 0.0
        else:
            if (
                abs(self.u_l_prev) < 0.95 * self.wheel_velocity_max
                and abs(self.u_r_prev) < 0.95 * self.wheel_velocity_max
            ):
                self.int_vel += v_err * dt
                self.int_vel = clamp(self.int_vel, -self.int_v_limit, self.int_v_limit)
            vel_p_term = self.kp_v * v_err
            vel_i_term = self.ki_v * self.int_vel
            accel_target = vel_p_term + vel_i_term
            accel_target = clamp(accel_target, -self.accel_ref_max, self.accel_ref_max)

        self.accel_ref = self._slew(self.accel_ref, accel_target, self.accel_ref_slew, dt)
        pitch_cmd = self.pitch_bias + self.pitch_ff_v * self.v_ref + self.pitch_ff_a * self.accel_ref
        pitch_cmd = clamp(pitch_cmd, -self.pitch_ref_max, self.pitch_ref_max)
        if hold_balance_mode:
            pitch_cmd = self.pitch_bias
        self.pitch_ref = pitch_cmd

        # balance loop body linear velocity command
        theta_err = self.pitch_ref - self.pitch
        if abs(self.u_l_prev) < 0.95 * self.wheel_velocity_max and abs(self.u_r_prev) < 0.95 * self.wheel_velocity_max:
            self.int_theta += theta_err * dt
            self.int_theta = clamp(self.int_theta, -self.int_theta_limit, self.int_theta_limit)
        leak = clamp(self.int_theta_leak, 0.0, 5.0)
        self.int_theta *= max(0.0, 1.0 - leak * dt)
        v_damp_limit = max(self.velocity_max, self.velocity_damp_max)
        v_damp_err = clamp(self.v - self.v_ref, -v_damp_limit, v_damp_limit)
        pitch_p_term = self.kp_theta * theta_err
        pitch_d_term = self.kd_theta * (0.0 - self.pitch_rate)
        pitch_i_term = self.ki_theta * self.int_theta
        v_damp_term = -self.kp_velocity_damp * v_damp_err
        linear_velocity_core = pitch_p_term + pitch_d_term + pitch_i_term + v_damp_term
        recover_gate = 1.0 - self._gate_linear(
            abs(self.pitch),
            self.recover_start_pitch,
            self.recover_full_pitch,
        )
        linear_cmd_limit = (
            self.linear_velocity_cmd_max
            + recover_gate * (self.recover_linear_velocity_cmd_max - self.linear_velocity_cmd_max)
        )
        linear_velocity_cmd = self.balance_output_sign * self.core_to_velocity_scale * linear_velocity_core
        linear_velocity_cmd = clamp(
            linear_velocity_cmd,
            -linear_cmd_limit,
            linear_cmd_limit,
        )

        # yaw loop body yaw-rate command
        yaw_rate_err = self.yaw_rate_ref - self.yaw_rate
        if abs(self.u_l_prev) < 0.95 * self.wheel_velocity_max and abs(self.u_r_prev) < 0.95 * self.wheel_velocity_max:
            self.int_yaw_rate += yaw_rate_err * dt
            self.int_yaw_rate = clamp(self.int_yaw_rate, -self.int_yaw_rate_limit, self.int_yaw_rate_limit)
        self.int_yaw_rate *= max(0.0, 1.0 - leak * dt)
        yaw_p_term = self.kp_yaw_rate * yaw_rate_err
        yaw_i_term = self.ki_yaw_rate * self.int_yaw_rate
        yaw_rate_cmd = (yaw_p_term + yaw_i_term) * yaw_balance_gate
        yaw_rate_cmd = clamp(yaw_rate_cmd, -self.yaw_rate_cmd_max, self.yaw_rate_cmd_max)

        u_l, u_r = self._body_to_wheel_velocity(linear_velocity_cmd, yaw_rate_cmd)

        # wheel velocity rate/limit (use stricter bounds in balance-only mode)
        if self.mode == 'balance_only':
            wheel_vel_max = self.balance_wheel_velocity_max
            wheel_vel_rate_max = self.balance_wheel_velocity_rate_max
        else:
            wheel_vel_max = self.wheel_velocity_max
            wheel_vel_rate_max = self.wheel_velocity_rate_max

        du_max = wheel_vel_rate_max / self.rate_hz
        u_l = self.u_l_prev + clamp(u_l - self.u_l_prev, -du_max, du_max)
        u_r = self.u_r_prev + clamp(u_r - self.u_r_prev, -du_max, du_max)

        # wheel velocity clamp
        u_l = clamp(u_l, -wheel_vel_max, wheel_vel_max)
        u_r = clamp(u_r, -wheel_vel_max, wheel_vel_max)
        self.u_l_prev = u_l
        self.u_r_prev = u_r
        self.last_terms = {
            'vel_p': vel_p_term,
            'vel_i': vel_i_term,
            'pitch_p': pitch_p_term,
            'pitch_d': pitch_d_term,
            'pitch_i': pitch_i_term,
            'v_damp': v_damp_term,
            'yaw_p': yaw_p_term,
            'yaw_i': yaw_i_term,
            'u_l': u_l,
            'u_r': u_r,
        }

        self._publish_wheel_velocity(u_l, u_r)

        self._log_counter += 1
        active_motion = (
            abs(self.pitch) > math.radians(0.05)
            or abs(self.pitch_rate) > math.radians(1.0)
            or abs(self.v) > 0.01
            or abs(self.v_ref) > 0.005
            or abs(self.cmd_v) > 1e-4
            or abs(self.cmd_w) > 1e-3
        )
        log_decimation = self.debug_log_decimation if active_motion else max(1, int(self.rate_hz))
        if self._log_counter % log_decimation == 0:
            self.get_logger().info(
                f'mode={self.mode}  '
                f'p={self.x:.3f}  '
                f'v={self.v:.3f}(raw={self.v_raw:.3f})/{self.v_ref:.3f}  '
                f'cmd_v={self.cmd_v:.3f} cmd_w={self.cmd_w:.3f} active={cmd_vel_active} '
                f'rel_hold={self.cmd_release_timer:.2f}/{self.cmd_release_hold_sec:.2f}  '
                f'theta={math.degrees(self.pitch):.2f}/{math.degrees(self.pitch_ref):.2f}  '
                f'ydot={math.degrees(self.yaw_rate):.2f}/{math.degrees(self.yaw_rate_ref):.2f}  '
                f'yaw_gate={yaw_balance_gate:.2f} cmd_gate={command_balance_gate:.2f} '
                f'rec_gate={recover_gate:.2f}  '
                f'ref[a={self.accel_ref:.3f}]  '
                f'err[pos={pos_err:.3f},yaw={math.degrees(yaw_err):.2f}deg,v={v_err:.3f},'
                f'theta={math.degrees(theta_err):.2f}deg,ydot={math.degrees(yaw_rate_err):.2f}deg/s]  '
                f'int[vp={self.int_v:.3f},vv={self.int_vel:.3f},th={self.int_theta:.3f},yr={self.int_yaw_rate:.3f}]  '
                f'terms[vel_p={vel_p_term:.3f},vel_i={vel_i_term:.3f},'
                f'p={pitch_p_term:.3f},d={pitch_d_term:.3f},i={pitch_i_term:.3f},vd={v_damp_term:.3f},'
                f'yp={yaw_p_term:.3f},yi={yaw_i_term:.3f}]  '
                f'lin_cmd={linear_velocity_cmd:.3f}/{linear_cmd_limit:.3f}  '
                f'wheel_vel={u_l:.2f},{u_r:.2f} lim={wheel_vel_max:.1f}/{wheel_vel_rate_max:.1f}'
            )


def main(args=None):
    rclpy.init(args=args)
    node = CascadeController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
