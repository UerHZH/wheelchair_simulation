"""
级联 LQR 控制器 — 二轮自平衡轮椅
ROS2 Python 节点

状态向量: x = [p, v, θ, ω, ψ, ψ̇]
控制输入: u = [ω_L, ω_R]
控制结构:
  外环: 速度/航向命令 -> 加速度参考 -> 倾角参考
  内环: 统一的俯仰平衡控制 -> 左右轮角速度命令

订阅:
  /imu/data       (sensor_msgs/Imu)        — IMU 数据（俯仰角、偏航角、角速度）
  /odom           (nav_msgs/Odometry)      — 里程计数据（位移、速度）
  /target_pose    (geometry_msgs/PoseStamped) — 目标位姿
  /cmd_vel        (geometry_msgs/Twist)    — 速度命令

发布:
  /cmd_wheel_vel  (std_msgs/Float64MultiArray) — 左右轮角速度命令
"""

import math
import numpy as np
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Empty


class LQRController(Node):
    """Lean-angle-centered LQR controller node."""

    def __init__(self):
        super().__init__('lqr_controller')

        # ---- 声明参数 ----
        self.declare_parameter('physical.M', 60.0)
        self.declare_parameter('physical.m', 2.0)
        self.declare_parameter('physical.R', 0.15)
        self.declare_parameter('physical.L', 0.3)
        self.declare_parameter('physical.g', 9.8)
        self.declare_parameter('physical.J_pitch', 5.4)
        self.declare_parameter('physical.J_yaw', 8.0)
        self.declare_parameter('physical.beta_pitch', 0.01)
        self.declare_parameter('physical.beta_yaw', 0.05)
        self.declare_parameter('physical.d', 0.5)

        self.declare_parameter('lqr.Q', [20.0, 40.0, 420000.0, 26000.0, 100.0, 80.0])
        self.declare_parameter('lqr.R', [6.0, 6.0])
        self.declare_parameter('lqi.enabled', False)
        self.declare_parameter('lqi.Qi', [120.0, 45000.0, 80.0])
        self.declare_parameter('lqi.integral_limit', [0.35, 0.20, 0.50])
        self.declare_parameter('lqi.manual_integral_gains', [4.0, 60.0, 2.0])

        self.declare_parameter('limits.torque_max', 50.0)
        self.declare_parameter('limits.wheel_velocity_max', 30.0)
        self.declare_parameter('limits.wheel_velocity_rate_max', 250.0)
        self.declare_parameter('limits.velocity_max', 0.18)
        self.declare_parameter('limits.position_error_max', 0.08)
        self.declare_parameter('limits.pitch_error_max', 0.80)
        self.declare_parameter('limits.pitch_rate_error_max', 5.0)
        self.declare_parameter('limits.yaw_error_max', 0.18)
        self.declare_parameter('limits.yaw_rate_error_max', 0.9)
        self.declare_parameter('limits.torque_rate_max', 250.0)
        self.declare_parameter('limits.fall_lock_pitch_deg', 30.0)
        self.declare_parameter('limits.pitch_emergency_cut_deg', 38.0)
        self.declare_parameter('limits.fall_brake_kv', 100.0)
        self.declare_parameter('limits.fall_brake_torque_max', 25.0)
        self.declare_parameter('limits.fall_brake_v_deadband', 0.01)
        self.declare_parameter('limits.cmd_vel_linear_max', 0.10)
        self.declare_parameter('limits.cmd_vel_angular_max', 0.8)

        self.declare_parameter('control.rate', 100.0)
        self.declare_parameter('control.backend', 'lqr')
        self.declare_parameter('control.position_target_slew_rate', 0.03)
        self.declare_parameter('control.yaw_target_slew_rate', 0.15)
        self.declare_parameter('control.velocity_target_slew_rate', 0.22)
        self.declare_parameter('control.use_cmd_vel', True)
        self.declare_parameter('control.cmd_vel_timeout_sec', 2.0)
        self.declare_parameter('control.pitch_sign', 1.0)
        self.declare_parameter('control.drive_sign', 1.0)
        self.declare_parameter('control.odom_velocity_sign', 1.0)
        self.declare_parameter('control.output_sign', 1.0)
        self.declare_parameter('control.auto_flip_output_sign', False)
        self.declare_parameter('control.auto_flip_recover_sign', False)
        self.declare_parameter('control.auto_flip_max_count', 0)
        self.declare_parameter('control.opposite_motion_hold_sec', 0.06)
        self.declare_parameter('control.auto_flip_cooldown_sec', 0.8)
        self.declare_parameter('control.fast_flip_pitch_deg', 8.0)
        self.declare_parameter('control.fast_flip_speed', 0.40)
        self.declare_parameter('control.fall_recover_hold_sec', 0.8)
        self.declare_parameter('control.balance_priority_pitch_deg', 3.0)
        self.declare_parameter('control.balance_release_pitch_deg', 1.2)
        self.declare_parameter('control.balance_release_pitch_rate', 0.30)
        self.declare_parameter('control.recover_pitch_k', 0.7)
        self.declare_parameter('control.recover_pitch_rate_k', 0.06)
        self.declare_parameter('control.recover_sign', -1.0)
        self.declare_parameter('control.recover_velocity_max', 0.12)
        self.declare_parameter('control.recover_velocity_slew_rate', 0.50)
        self.declare_parameter('control.recover_pitch_ref_k', 0.90)
        self.declare_parameter('control.recover_pitch_rate_ref_k', 0.10)
        self.declare_parameter('control.recover_pitch_ref_max_deg', 2.0)
        self.declare_parameter('control.use_nonlinear_recover', True)
        self.declare_parameter('control.recover_override_pitch_deg', 6.0)
        self.declare_parameter('control.recover_pd_kp', 160.0)
        self.declare_parameter('control.recover_pd_kd', 36.0)
        self.declare_parameter('control.recover_pd_kv', 60.0)
        self.declare_parameter('control.recover_high_speed_mps', 0.30)
        self.declare_parameter('control.recover_high_speed_kv_scale', 2.0)
        self.declare_parameter('control.outer_position_kp', 0.70)
        self.declare_parameter('control.outer_velocity_to_accel_kp', 2.0)
        self.declare_parameter('control.outer_velocity_to_accel_ki', 0.0)
        self.declare_parameter('control.outer_velocity_integral_limit', 0.25)
        self.declare_parameter('control.outer_accel_ref_max', 0.20)
        self.declare_parameter('control.outer_accel_ref_slew_rate', 0.5)
        self.declare_parameter('control.outer_yaw_kp', 0.80)
        self.declare_parameter('control.yaw_rate_cmd_max', 0.20)
        self.declare_parameter('control.motion_pitch_from_velocity_gain', 0.02)
        self.declare_parameter('control.motion_pitch_from_accel_gain', 0.02)
        self.declare_parameter('control.motion_pitch_ref_max_deg', 0.60)
        self.declare_parameter('control.motion_pitch_abort_deg', 7.00)
        self.declare_parameter('control.stable_hold_sec', 1.00)
        self.declare_parameter('control.creep_hold_sec', 1.50)
        self.declare_parameter('control.creep_velocity_max', 0.01)
        self.declare_parameter('control.creep_yaw_rate_max', 0.05)
        self.declare_parameter('control.creep_pitch_limit_deg', 0.35)
        self.declare_parameter('control.normal_pitch_limit_deg', 1.20)
        self.declare_parameter('control.enable_normal_move', False)
        self.declare_parameter('control.motion_position_deadband', 0.02)
        self.declare_parameter('control.motion_yaw_deadband_deg', 3.0)

        self.declare_parameter('command.cmd_vel_deadband', 0.01)
        self.declare_parameter('command.cmd_vel_slew_rate', 0.05)
        self.declare_parameter('velocity_regulator.kp', 2.0)
        self.declare_parameter('velocity_regulator.ki', 0.0)
        self.declare_parameter('velocity_regulator.integral_limit', 0.25)
        self.declare_parameter('velocity_regulator.accel_limit', 0.20)
        self.declare_parameter('lean_mapping.accel_to_pitch_gain', 0.10)
        self.declare_parameter('lean_mapping.pitch_ref_max_deg', 1.0)
        self.declare_parameter('lean_mapping.pitch_ref_slew_rate', 2.5)
        self.declare_parameter('supervisory.recover_pitch_deg', 1.2)
        self.declare_parameter('supervisory.recover_pitch_rate', 0.30)
        self.declare_parameter('supervisory.recover_hold_sec', 0.80)
        self.declare_parameter('supervisory.lean_track_enter_pitch_deg', 0.20)
        self.declare_parameter('supervisory.lean_track_exit_pitch_deg', 0.10)

        self.declare_parameter('balance.pitch_kp', 35.0)
        self.declare_parameter('balance.pitch_ki', 6.0)
        self.declare_parameter('balance.pitch_kd', 8.0)
        self.declare_parameter('balance.velocity_damping_k', 10.0)
        self.declare_parameter('balance.pitch_integral_limit', 0.25)
        self.declare_parameter('balance.pitch_integral_leak', 0.10)
        self.declare_parameter('balance.integrator_enable_pitch_deg', 6.0)
        self.declare_parameter('balance.integrator_enable_velocity', 0.25)
        self.declare_parameter('balance.linear_velocity_limit', 0.90)
        self.declare_parameter('balance.yaw_gain', 1.0)
        self.declare_parameter('balance.debug_log', False)
        self.declare_parameter('balance.recover_pitch_scale', 1.6)
        self.declare_parameter('balance.recover_pitch_limit_deg', 0.35)
        self.declare_parameter('balance.recover_linear_velocity_limit', 0.35)

        self.declare_parameter('target.position', 0.0)
        self.declare_parameter('target.yaw', 0.0)
        self.declare_parameter('target.pitch_bias', 0.0)
        self.declare_parameter('target.pitch_bias_limit', 0.02)

        self.declare_parameter('topics.imu', '/imu/data')
        self.declare_parameter('topics.odom', '/odom')
        self.declare_parameter('topics.cmd_wheel_vel', '/cmd_wheel_vel')
        self.declare_parameter('topics.target_pose', '/target_pose')
        self.declare_parameter('topics.cmd_vel', '/cmd_vel')

        self._load_params()
        self._build_system()

        self.state = np.zeros(6)
        self.target_cmd = np.array([
            self.target_position, 0.0, self.target_pitch_bias, 0.0, self.target_yaw, 0.0
        ])
        self.target = self.target_cmd.copy()

        self._reset_episode_state(full=True)

        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        imu_topic = self.get_parameter('topics.imu').value
        odom_topic = self.get_parameter('topics.odom').value
        target_topic = self.get_parameter('topics.target_pose').value
        cmd_vel_topic = self.get_parameter('topics.cmd_vel').value

        self.imu_sub = self.create_subscription(Imu, imu_topic, self._imu_callback, imu_qos)
        self.odom_sub = self.create_subscription(Odometry, odom_topic, self._odom_callback, 10)
        self.target_sub = self.create_subscription(PoseStamped, target_topic, self._target_callback, 10)
        self.cmd_vel_sub = self.create_subscription(Twist, cmd_vel_topic, self._cmd_vel_callback, 10)

        cmd_topic = self.get_parameter('topics.cmd_wheel_vel').value
        self.cmd_pub = self.create_publisher(Float64MultiArray, cmd_topic, 10)
        self.reset_episode_srv = self.create_service(Empty, '~/reset_episode', self._handle_reset_episode)
        self.add_on_set_parameters_callback(self._on_param_update)

        dt = 1.0 / self.control_rate
        self.timer = self.create_timer(dt, self._control_loop)

        self.get_logger().info('=' * 50)
        self.get_logger().info('Lean-angle-centered LQR 控制器已启动')
        self.get_logger().info(
            '符号参数: '
            f'pitch_sign={self.pitch_sign:+.0f}, '
            f'drive_sign={self.drive_sign:+.0f}, '
            f'odom_velocity_sign={self.odom_velocity_sign:+.0f}, '
            f'output_sign={self.output_sign:+.0f}, '
            f'recover_sign={self.recover_sign:+.0f}'
        )
        self.get_logger().info(
            f'控制模式: {self.control_architecture}, '
            f'cmd_vel_deadband={self.cmd_vel_deadband:.3f} m/s, '
            f'pitch_ref_max={math.degrees(self.pitch_ref_limit):.2f}°'
        )
        self.get_logger().info(f'K 矩阵:\n{self.K}')
        self.get_logger().info('=' * 50)

    def _on_param_update(self, _params):
        try:
            self._load_params()
            self._build_system()
            self._reset_episode_state(full=True)
            self.get_logger().info('参数已热更新并重建 K 矩阵')
            return SetParametersResult(successful=True)
        except Exception as exc:
            return SetParametersResult(successful=False, reason=str(exc))

    def _load_params(self):
        self.M = self.get_parameter('physical.M').value
        self.m = self.get_parameter('physical.m').value
        self.R_wheel = self.get_parameter('physical.R').value
        self.L = self.get_parameter('physical.L').value
        self.g = self.get_parameter('physical.g').value
        self.J_pitch = self.get_parameter('physical.J_pitch').value
        self.J_yaw = self.get_parameter('physical.J_yaw').value
        self.beta_pitch = self.get_parameter('physical.beta_pitch').value
        self.beta_yaw = self.get_parameter('physical.beta_yaw').value
        self.d = self.get_parameter('physical.d').value

        self.Q = np.diag(self.get_parameter('lqr.Q').value)
        self.R = np.diag(self.get_parameter('lqr.R').value)
        self.lqi_enabled = self.get_parameter('lqi.enabled').value
        self.Qi = np.diag(self.get_parameter('lqi.Qi').value)
        self.integral_limit = np.array(self.get_parameter('lqi.integral_limit').value, dtype=float)
        self.manual_integral_gains = np.array(
            self.get_parameter('lqi.manual_integral_gains').value,
            dtype=float,
        )

        self.torque_max = self.get_parameter('limits.torque_max').value
        self.wheel_velocity_max = self.get_parameter('limits.wheel_velocity_max').value
        self.wheel_velocity_rate_max = self.get_parameter('limits.wheel_velocity_rate_max').value
        self.velocity_max = self.get_parameter('limits.velocity_max').value
        self.position_error_max = self.get_parameter('limits.position_error_max').value
        self.pitch_error_max = self.get_parameter('limits.pitch_error_max').value
        self.pitch_rate_error_max = self.get_parameter('limits.pitch_rate_error_max').value
        self.yaw_error_max = self.get_parameter('limits.yaw_error_max').value
        self.yaw_rate_error_max = self.get_parameter('limits.yaw_rate_error_max').value
        self.torque_rate_max = self.get_parameter('limits.torque_rate_max').value
        self.fall_lock_pitch = math.radians(self.get_parameter('limits.fall_lock_pitch_deg').value)
        self.pitch_emergency_cut = math.radians(self.get_parameter('limits.pitch_emergency_cut_deg').value)
        self.fall_brake_kv = self.get_parameter('limits.fall_brake_kv').value
        self.fall_brake_torque_max = self.get_parameter('limits.fall_brake_torque_max').value
        self.fall_brake_v_deadband = self.get_parameter('limits.fall_brake_v_deadband').value
        self.cmd_vel_linear_max = self.get_parameter('limits.cmd_vel_linear_max').value
        self.cmd_vel_angular_max = self.get_parameter('limits.cmd_vel_angular_max').value

        self.control_rate = self.get_parameter('control.rate').value
        self.backend = str(self.get_parameter('control.backend').value)
        self.position_target_slew_rate = self.get_parameter('control.position_target_slew_rate').value
        self.yaw_target_slew_rate = self.get_parameter('control.yaw_target_slew_rate').value
        self.velocity_target_slew_rate = self.get_parameter('control.velocity_target_slew_rate').value
        self.use_cmd_vel = self.get_parameter('control.use_cmd_vel').value
        self.cmd_vel_timeout_sec = self.get_parameter('control.cmd_vel_timeout_sec').value
        self.pitch_sign = 1.0 if self.get_parameter('control.pitch_sign').value >= 0.0 else -1.0
        self.drive_sign = 1.0 if self.get_parameter('control.drive_sign').value >= 0.0 else -1.0
        self.odom_velocity_sign = 1.0 if self.get_parameter('control.odom_velocity_sign').value >= 0.0 else -1.0
        self.output_sign = 1.0 if self.get_parameter('control.output_sign').value >= 0.0 else -1.0
        self.auto_flip_output_sign = self.get_parameter('control.auto_flip_output_sign').value
        self.auto_flip_recover_sign = self.get_parameter('control.auto_flip_recover_sign').value
        self.auto_flip_max_count = int(self.get_parameter('control.auto_flip_max_count').value)
        self.opposite_motion_hold_sec = self.get_parameter('control.opposite_motion_hold_sec').value
        self.auto_flip_cooldown_sec = self.get_parameter('control.auto_flip_cooldown_sec').value
        self.fast_flip_pitch = math.radians(self.get_parameter('control.fast_flip_pitch_deg').value)
        self.fast_flip_speed = self.get_parameter('control.fast_flip_speed').value
        self.fall_recover_hold_sec = self.get_parameter('control.fall_recover_hold_sec').value
        self.balance_priority_pitch_deg = self.get_parameter('control.balance_priority_pitch_deg').value
        self.balance_release_pitch_deg = self.get_parameter('control.balance_release_pitch_deg').value
        self.balance_release_pitch_rate = self.get_parameter('control.balance_release_pitch_rate').value
        self.recover_pitch_k = self.get_parameter('control.recover_pitch_k').value
        self.recover_pitch_rate_k = self.get_parameter('control.recover_pitch_rate_k').value
        self.recover_sign = 1.0 if self.get_parameter('control.recover_sign').value >= 0.0 else -1.0
        self.recover_velocity_max = self.get_parameter('control.recover_velocity_max').value
        self.recover_velocity_slew_rate = self.get_parameter('control.recover_velocity_slew_rate').value
        self.recover_pitch_ref_k = self.get_parameter('control.recover_pitch_ref_k').value
        self.recover_pitch_rate_ref_k = self.get_parameter('control.recover_pitch_rate_ref_k').value
        self.recover_pitch_ref_max_deg = self.get_parameter('control.recover_pitch_ref_max_deg').value
        self.use_nonlinear_recover = self.get_parameter('control.use_nonlinear_recover').value
        self.recover_override_pitch_deg = self.get_parameter('control.recover_override_pitch_deg').value
        self.recover_pd_kp = self.get_parameter('control.recover_pd_kp').value
        self.recover_pd_kd = self.get_parameter('control.recover_pd_kd').value
        self.recover_pd_kv = self.get_parameter('control.recover_pd_kv').value
        self.recover_high_speed_mps = self.get_parameter('control.recover_high_speed_mps').value
        self.recover_high_speed_kv_scale = self.get_parameter('control.recover_high_speed_kv_scale').value
        self.outer_position_kp = self.get_parameter('control.outer_position_kp').value
        self.outer_velocity_to_accel_kp = self.get_parameter('control.outer_velocity_to_accel_kp').value
        self.outer_velocity_to_accel_ki = self.get_parameter('control.outer_velocity_to_accel_ki').value
        self.outer_velocity_integral_limit = self.get_parameter('control.outer_velocity_integral_limit').value
        self.outer_accel_ref_max = self.get_parameter('control.outer_accel_ref_max').value
        self.outer_accel_ref_slew_rate = self.get_parameter('control.outer_accel_ref_slew_rate').value
        self.outer_yaw_kp = self.get_parameter('control.outer_yaw_kp').value
        self.yaw_rate_cmd_max = self.get_parameter('control.yaw_rate_cmd_max').value
        self.motion_pitch_from_velocity_gain = self.get_parameter('control.motion_pitch_from_velocity_gain').value
        self.motion_pitch_from_accel_gain = self.get_parameter('control.motion_pitch_from_accel_gain').value
        self.motion_pitch_ref_max_deg = self.get_parameter('control.motion_pitch_ref_max_deg').value
        self.motion_pitch_abort_deg = self.get_parameter('control.motion_pitch_abort_deg').value
        self.stable_hold_sec = self.get_parameter('control.stable_hold_sec').value
        self.creep_hold_sec = self.get_parameter('control.creep_hold_sec').value
        self.creep_velocity_max = self.get_parameter('control.creep_velocity_max').value
        self.creep_yaw_rate_max = self.get_parameter('control.creep_yaw_rate_max').value
        self.creep_pitch_limit_deg = self.get_parameter('control.creep_pitch_limit_deg').value
        self.normal_pitch_limit_deg = self.get_parameter('control.normal_pitch_limit_deg').value
        self.enable_normal_move = self.get_parameter('control.enable_normal_move').value
        self.motion_position_deadband = self.get_parameter('control.motion_position_deadband').value
        self.motion_yaw_deadband_deg = self.get_parameter('control.motion_yaw_deadband_deg').value

        self.cmd_vel_deadband = self.get_parameter('command.cmd_vel_deadband').value
        self.cmd_vel_slew_rate = self.get_parameter('command.cmd_vel_slew_rate').value
        self.velocity_reg_kp = self.get_parameter('velocity_regulator.kp').value
        self.velocity_reg_ki = self.get_parameter('velocity_regulator.ki').value
        self.velocity_reg_integral_limit = self.get_parameter('velocity_regulator.integral_limit').value
        self.velocity_reg_accel_limit = self.get_parameter('velocity_regulator.accel_limit').value
        self.accel_to_pitch_gain = self.get_parameter('lean_mapping.accel_to_pitch_gain').value
        self.pitch_ref_limit = math.radians(self.get_parameter('lean_mapping.pitch_ref_max_deg').value)
        self.pitch_ref_slew_rate = self.get_parameter('lean_mapping.pitch_ref_slew_rate').value
        self.recover_pitch_threshold = math.radians(self.get_parameter('supervisory.recover_pitch_deg').value)
        self.recover_pitch_rate_threshold = self.get_parameter('supervisory.recover_pitch_rate').value
        self.recover_hold_sec = self.get_parameter('supervisory.recover_hold_sec').value
        self.lean_track_enter_pitch = math.radians(self.get_parameter('supervisory.lean_track_enter_pitch_deg').value)
        self.lean_track_exit_pitch = math.radians(self.get_parameter('supervisory.lean_track_exit_pitch_deg').value)

        self.balance_pitch_kp = float(self.get_parameter('balance.pitch_kp').value)
        self.balance_pitch_ki = float(self.get_parameter('balance.pitch_ki').value)
        self.balance_pitch_kd = float(self.get_parameter('balance.pitch_kd').value)
        self.balance_velocity_damping_k = float(self.get_parameter('balance.velocity_damping_k').value)
        self.balance_pitch_integral_limit = float(self.get_parameter('balance.pitch_integral_limit').value)
        self.balance_pitch_integral_leak = float(self.get_parameter('balance.pitch_integral_leak').value)
        self.balance_integrator_enable_pitch = math.radians(
            float(self.get_parameter('balance.integrator_enable_pitch_deg').value)
        )
        self.balance_integrator_enable_velocity = float(
            self.get_parameter('balance.integrator_enable_velocity').value
        )
        self.balance_linear_velocity_limit = float(self.get_parameter('balance.linear_velocity_limit').value)
        self.balance_yaw_gain = float(self.get_parameter('balance.yaw_gain').value)
        self.balance_debug_log = bool(self.get_parameter('balance.debug_log').value)
        self.balance_recover_pitch_scale = max(
            1.0,
            float(self.get_parameter('balance.recover_pitch_scale').value),
        )
        self.balance_recover_pitch_limit = math.radians(
            float(self.get_parameter('balance.recover_pitch_limit_deg').value)
        )
        self.balance_recover_linear_velocity_limit = float(
            self.get_parameter('balance.recover_linear_velocity_limit').value
        )

        if self.has_parameter('pybullet_balance.yaw_gain'):
            self.balance_yaw_gain = float(self.get_parameter('pybullet_balance.yaw_gain').value)
        if self.has_parameter('pybullet_balance.debug_log'):
            self.balance_debug_log = bool(self.get_parameter('pybullet_balance.debug_log').value)

        self.target_position = self.get_parameter('target.position').value
        self.target_yaw = self.get_parameter('target.yaw').value
        pitch_bias_limit = abs(self.get_parameter('target.pitch_bias_limit').value)
        raw_pitch_bias = self.get_parameter('target.pitch_bias').value
        self.target_pitch_bias = float(np.clip(raw_pitch_bias, -pitch_bias_limit, pitch_bias_limit))

        self.control_architecture = 'lean_angle_centered_v2/unified_balance'
        if self.backend != 'pybullet_balance':
            self.get_logger().warn(
                f'control.backend={self.backend} 已保留仅用于兼容；当前运行时统一使用 unified balance 路径。'
            )
        self.get_logger().warn(
            '使用 unified balance 控制架构；balance.* 参数为当前主调参入口，'
            '旧的 pybullet_balance.* 与 recover override 参数仅保留兼容。'
        )

    def _build_system(self):
        from scipy.linalg import solve_continuous_are
        from numpy.linalg import LinAlgError

        det_pitch = (self.M + self.m) * self.J_pitch + self.M ** 2 * self.L ** 2

        self.A = np.zeros((6, 6))
        self.A[0, 1] = 1.0
        self.A[1, 1] = -self.beta_pitch / (self.M + self.m)
        self.A[1, 2] = self.M * self.g * self.L / det_pitch
        self.A[2, 3] = 1.0
        self.A[3, 1] = self.beta_pitch / det_pitch
        self.A[3, 2] = (self.M + self.m) * self.g * self.L / det_pitch
        self.A[4, 5] = 1.0
        self.A[5, 5] = -self.beta_yaw / self.J_yaw

        self.B = np.zeros((6, 2))
        self.B[1, 0] = (self.J_pitch + self.M * self.L ** 2) / det_pitch
        self.B[1, 1] = (self.J_pitch + self.M * self.L ** 2) / det_pitch
        self.B[3, 0] = -self.M * self.L / det_pitch
        self.B[3, 1] = -self.M * self.L / det_pitch
        self.B[5, 0] = self.d / (2 * self.R_wheel * self.J_yaw)
        self.B[5, 1] = -self.d / (2 * self.R_wheel * self.J_yaw)

        if self.lqi_enabled:
            self.C_int = np.zeros((3, 6))
            self.C_int[0, 1] = 1.0
            self.C_int[1, 2] = 1.0
            self.C_int[2, 5] = 1.0

            A_aug = np.zeros((9, 9))
            A_aug[:6, :6] = self.A
            A_aug[6:, :6] = self.C_int

            B_aug = np.zeros((9, 2))
            B_aug[:6, :] = self.B

            Q_aug = np.zeros((9, 9))
            Q_aug[:6, :6] = self.Q
            Q_aug[6:, 6:] = self.Qi

            try:
                P = solve_continuous_are(A_aug, B_aug, Q_aug, self.R)
                K_aug = np.linalg.inv(self.R) @ B_aug.T @ P
                self.K = K_aug[:, :6]
                self.Ki = K_aug[:, 6:]
                self.lqi_mode = 'riccati'
            except (ValueError, LinAlgError) as exc:
                self.get_logger().warn(
                    'LQI Riccati solve failed; falling back to manual integral gains. '
                    f'Reason: {exc}'
                )
                P = solve_continuous_are(self.A, self.B, self.Q, self.R)
                self.K = np.linalg.inv(self.R) @ self.B.T @ P
                k_v, k_theta, k_yaw = self.manual_integral_gains.tolist()
                self.Ki = np.array([
                    [k_v, k_theta, k_yaw],
                    [k_v, k_theta, -k_yaw],
                ])
                self.lqi_mode = 'manual_fallback'
        else:
            P = solve_continuous_are(self.A, self.B, self.Q, self.R)
            self.K = np.linalg.inv(self.R) @ self.B.T @ P
            self.Ki = np.zeros((2, 3))
            self.lqi_mode = 'disabled'

    def _imu_callback(self, msg: Imu):
        qx, qy, qz, qw = (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

        sinp = 2.0 * (qw * qy - qz * qx)
        sinp = max(-1.0, min(1.0, sinp))
        pitch = math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        omega = msg.angular_velocity.y
        psi_dot = msg.angular_velocity.z

        pitch_norm, omega_norm = self._normalize_pitch(pitch, omega)
        self.state[2] = pitch_norm
        self.state[3] = omega_norm
        self.state[4] = yaw
        self.state[5] = psi_dot
        self.imu_ready = True

    def _odom_callback(self, msg: Odometry):
        self.state[0] = msg.pose.pose.position.x
        self.v_raw = msg.twist.twist.linear.x
        self.state[1] = self._normalize_velocity(self.v_raw)
        self.odom_ready = True

    def _target_callback(self, msg: PoseStamped):
        self.target_cmd[0] = msg.pose.position.x
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        self.target_cmd[4] = 2.0 * math.atan2(qz, qw)

    def _cmd_vel_callback(self, msg: Twist):
        self.cmd_v = float(np.clip(msg.linear.x, -self.cmd_vel_linear_max, self.cmd_vel_linear_max))
        self.cmd_w = float(np.clip(msg.angular.z, -self.cmd_vel_angular_max, self.cmd_vel_angular_max))
        self.last_cmd_vel_time = self.get_clock().now()
        self.get_logger().info(
            f'收到 cmd_vel: vx={self.cmd_v:+.3f} m/s, wz={self.cmd_w:+.3f} rad/s'
        )

    def _is_cmd_vel_active(self) -> bool:
        if not self.use_cmd_vel or self.last_cmd_vel_time is None:
            return False
        age_ns = (self.get_clock().now() - self.last_cmd_vel_time).nanoseconds
        return age_ns >= 0 and age_ns < int(self.cmd_vel_timeout_sec * 1e9)

    def _normalize_pitch(self, pitch: float, omega: float):
        return self.pitch_sign * pitch, self.pitch_sign * omega

    def _normalize_velocity(self, raw_velocity: float) -> float:
        return self.odom_velocity_sign * raw_velocity

    def _map_drive_command(self, cmd_v: float) -> float:
        return self.drive_sign * cmd_v

    def _apply_output_mapping(self, u: np.ndarray) -> np.ndarray:
        return self.output_sign * u

    def _reset_control_memory(self, full: bool = False):
        self.velocity_cmd_ref = 0.0
        self.velocity_ref = 0.0
        self.accel_ref = 0.0
        self.yaw_rate_ref = 0.0
        self.pitch_ref = self.target_pitch_bias
        self.velocity_error_int = 0.0
        self.balance_pitch_error_int = 0.0
        self.int_error = np.zeros(3)
        self.u_prev = np.zeros(2)
        self.wheel_cmd_prev = np.zeros(2)
        self.last_debug_log_time = None
        if full:
            self.mode_dwell_timer = 0.0
            self.recover_stable_timer = 0.0

    def _reset_episode_state(self, full: bool = True):
        self.state = np.zeros(6)
        self.target_cmd = np.array([
            self.target_position, 0.0, self.target_pitch_bias, 0.0, self.target_yaw, 0.0
        ])
        self.target = self.target_cmd.copy()
        self._reset_control_memory(full=full)
        self.supervisory_mode = 'balance_hold'
        self.prev_supervisory_mode = 'balance_hold'
        self.mode_dwell_timer = 0.0
        self.recover_stable_timer = 0.0
        self.fall_latched = False
        self.fall_recover_timer = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_vel_time = None
        self.v_raw = 0.0
        self.imu_ready = False
        self.odom_ready = False

    def _handle_reset_episode(self, _request, response):
        self._reset_episode_state(full=True)
        self._publish_wheel_velocity(0.0, 0.0)
        self.get_logger().info('已重置 lqr_controller 内部状态')
        return response

    def _publish_wheel_velocity(self, omega_l: float, omega_r: float):
        cmd = Float64MultiArray()
        cmd.data = [float(omega_l), float(omega_r)]
        self.cmd_pub.publish(cmd)

    def _publish_fall_brake_velocity(self):
        v_for_brake = float(self.state[1])
        if abs(v_for_brake) < self.fall_brake_v_deadband:
            brake_velocity = 0.0
        else:
            brake_velocity = -self.fall_brake_kv * v_for_brake / max(self.R_wheel, 1e-6)
            brake_velocity = float(np.clip(
                brake_velocity,
                -self.wheel_velocity_max,
                self.wheel_velocity_max,
            ))
        self._publish_wheel_velocity(brake_velocity, brake_velocity)

    def _wheel_velocity_from_body_commands(self, linear_velocity: float, yaw_rate: float) -> np.ndarray:
        v_left = linear_velocity - 0.5 * self.d * yaw_rate
        v_right = linear_velocity + 0.5 * self.d * yaw_rate
        return np.array([
            v_left / max(self.R_wheel, 1e-6),
            v_right / max(self.R_wheel, 1e-6),
        ], dtype=float)

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _slew_scalar(self, current: float, target: float, rate: float) -> float:
        dt = 1.0 / self.control_rate
        step = max(rate, 0.0) * dt
        return float(current + np.clip(target - current, -step, step))

    def _update_target_with_slew(self):
        dt = 1.0 / self.control_rate
        pos_step = self.position_target_slew_rate * dt
        pos_delta = float(self.target_cmd[0] - self.target[0])
        self.target[0] += float(np.clip(pos_delta, -pos_step, pos_step))

        yaw_step = self.yaw_target_slew_rate * dt
        yaw_delta = self._wrap_angle(float(self.target_cmd[4] - self.target[4]))
        self.target[4] = self._wrap_angle(float(self.target[4] + np.clip(yaw_delta, -yaw_step, yaw_step)))

    def _set_supervisory_mode(self, mode: str):
        if mode != self.supervisory_mode:
            prev_mode = self.supervisory_mode
            self.prev_supervisory_mode = prev_mode
            self.supervisory_mode = mode
            self.mode_dwell_timer = 0.0
            if mode in ('balance_hold', 'recover', 'fall_lock'):
                self._reset_control_memory()
            self.get_logger().info(f'监督模式切换 -> {mode}')

    def _freeze_targets_to_current_state(self):
        self.target[0] = self.state[0]
        self.target[4] = self.state[4]
        self.target_cmd[0] = self.state[0]
        self.target_cmd[4] = self.state[4]

    def _is_emergency_condition(self) -> bool:
        return abs(float(self.state[2])) > self.pitch_emergency_cut

    def _in_recover_region(self) -> bool:
        return (
            abs(float(self.state[2])) > self.recover_pitch_threshold
            or abs(float(self.state[3])) > self.recover_pitch_rate_threshold
        )

    def _get_position_velocity_target(self) -> float:
        pos_err = float(np.clip(self.target[0] - self.state[0], -self.position_error_max, self.position_error_max))
        if abs(pos_err) < self.motion_position_deadband:
            return 0.0
        return float(np.clip(self.outer_position_kp * pos_err, -self.velocity_max, self.velocity_max))

    def _update_supervisory_mode(self):
        dt = 1.0 / self.control_rate
        self.mode_dwell_timer += dt

        if self.fall_latched:
            self._set_supervisory_mode('fall_lock')
            return

        if self._in_recover_region():
            if self.supervisory_mode != 'recover':
                self._freeze_targets_to_current_state()
            self._set_supervisory_mode('recover')
            return

        stable_now = (
            abs(float(self.state[2])) < self.lean_track_exit_pitch
            and abs(float(self.state[3])) < self.recover_pitch_rate_threshold
        )

        if self.supervisory_mode == 'recover':
            if stable_now:
                self.recover_stable_timer += dt
            else:
                self.recover_stable_timer = 0.0
            if self.recover_stable_timer >= self.recover_hold_sec:
                self.recover_stable_timer = 0.0
                self._set_supervisory_mode('balance_hold')
            return

        motion_request = abs(self.velocity_cmd_ref) > self.cmd_vel_deadband
        if motion_request or abs(self.pitch_ref - self.target_pitch_bias) > self.lean_track_enter_pitch:
            self._set_supervisory_mode('lean_track')
        else:
            self._set_supervisory_mode('balance_hold')

    def _update_motion_targets(self):
        cmd_v_target = 0.0
        cmd_w_target = 0.0
        if self._is_cmd_vel_active():
            mapped_cmd_v = self._map_drive_command(self.cmd_v)
            if abs(mapped_cmd_v) >= self.cmd_vel_deadband:
                cmd_v_target = mapped_cmd_v
            if abs(self.cmd_w) >= 1e-3:
                cmd_w_target = self.cmd_w
        else:
            cmd_v_target = self._get_position_velocity_target()
            yaw_err = self._wrap_angle(float(self.target[4] - self.state[4]))
            yaw_err = float(np.clip(yaw_err, -self.yaw_error_max, self.yaw_error_max))
            cmd_w_target = float(np.clip(self.outer_yaw_kp * yaw_err, -self.yaw_rate_cmd_max, self.yaw_rate_cmd_max))

        self.velocity_cmd_ref = self._slew_scalar(self.velocity_cmd_ref, cmd_v_target, self.cmd_vel_slew_rate)
        self.velocity_ref = self._slew_scalar(self.velocity_ref, self.velocity_cmd_ref, self.velocity_target_slew_rate)
        self.yaw_rate_ref = self._slew_scalar(self.yaw_rate_ref, cmd_w_target, self.yaw_target_slew_rate)

    def _compute_accel_ref(self):
        dt = 1.0 / self.control_rate
        if self.supervisory_mode != 'lean_track':
            self.velocity_error_int = 0.0
            target_accel = 0.0
        else:
            v_err = float(self.velocity_ref - self.state[1])
            if np.all(np.abs(self.u_prev) < 0.98 * self.torque_max):
                self.velocity_error_int += v_err * dt
                self.velocity_error_int = float(np.clip(
                    self.velocity_error_int,
                    -self.velocity_reg_integral_limit,
                    self.velocity_reg_integral_limit,
                ))
            target_accel = self.velocity_reg_kp * v_err + self.velocity_reg_ki * self.velocity_error_int
            target_accel = float(np.clip(target_accel, -self.velocity_reg_accel_limit, self.velocity_reg_accel_limit))

        self.accel_ref = self._slew_scalar(self.accel_ref, target_accel, self.outer_accel_ref_slew_rate)

    def _compute_balance_pitch_ref(self):
        if self.supervisory_mode == 'recover':
            pitch_limit = min(self.pitch_ref_limit, self.balance_recover_pitch_limit)
            pitch_target = self.target_pitch_bias
        elif self.supervisory_mode == 'lean_track':
            pitch_limit = self.pitch_ref_limit
            pitch_from_accel = self.accel_to_pitch_gain * self.accel_ref
            pitch_from_vel = self.motion_pitch_from_velocity_gain * self.velocity_ref
            pitch_target = self.target_pitch_bias + pitch_from_accel + pitch_from_vel
        else:
            pitch_limit = self.pitch_ref_limit
            pitch_target = self.target_pitch_bias

        pitch_target = float(np.clip(
            pitch_target,
            self.target_pitch_bias - pitch_limit,
            self.target_pitch_bias + pitch_limit,
        ))
        self.pitch_ref = self._slew_scalar(self.pitch_ref, pitch_target, self.pitch_ref_slew_rate)

    def _update_balance_integrator(self, pitch_error: float):
        dt = 1.0 / self.control_rate
        saturated = np.any(np.abs(self.wheel_cmd_prev) >= 0.95 * self.wheel_velocity_max)
        integrator_enabled = (
            abs(float(self.state[2])) <= self.balance_integrator_enable_pitch
            and abs(float(self.state[1])) <= self.balance_integrator_enable_velocity
            and self.supervisory_mode != 'fall_lock'
        )
        if integrator_enabled and not saturated:
            self.balance_pitch_error_int += pitch_error * dt
            self.balance_pitch_error_int = float(np.clip(
                self.balance_pitch_error_int,
                -self.balance_pitch_integral_limit,
                self.balance_pitch_integral_limit,
            ))
        leak = float(np.clip(self.balance_pitch_integral_leak, 0.0, 5.0))
        self.balance_pitch_error_int *= max(0.0, 1.0 - leak * dt)

    def _compute_balance_linear_velocity(self, pitch_error: float) -> float:
        self._update_balance_integrator(pitch_error)
        velocity_damp_error = float(np.clip(
            self.state[1] - self.velocity_ref,
            -self.velocity_max,
            self.velocity_max,
        ))
        linear_velocity_cmd = (
            self.balance_pitch_kp * pitch_error
            + self.balance_pitch_ki * self.balance_pitch_error_int
            + self.balance_pitch_kd * (0.0 - float(self.state[3]))
            - self.balance_velocity_damping_k * velocity_damp_error
        )
        linear_velocity_limit = self.balance_linear_velocity_limit
        if self.supervisory_mode == 'recover':
            linear_velocity_cmd *= self.balance_recover_pitch_scale
            linear_velocity_limit = min(
                linear_velocity_limit,
                self.balance_recover_linear_velocity_limit,
            )
        return float(np.clip(linear_velocity_cmd, -linear_velocity_limit, linear_velocity_limit))

    def _compute_pitch_ref(self):
        self._compute_balance_pitch_ref()

    def _compute_error_vector(self) -> np.ndarray:
        error = np.zeros(6)
        error[1] = self.state[1] - self.velocity_ref
        error[2] = self.state[2] - self.pitch_ref
        error[3] = self.state[3]
        error[5] = self.state[5] - self.yaw_rate_ref

        error[1] = float(np.clip(error[1], -self.velocity_max, self.velocity_max))
        error[2] = float(np.clip(error[2], -self.pitch_error_max, self.pitch_error_max))
        error[3] = float(np.clip(error[3], -self.pitch_rate_error_max, self.pitch_rate_error_max))
        error[5] = float(np.clip(error[5], -self.yaw_rate_error_max, self.yaw_rate_error_max))
        return error

    def _compute_control_action(self) -> np.ndarray:
        pitch_error = float(self.pitch_ref - self.state[2])
        linear_velocity_cmd = self._compute_balance_linear_velocity(pitch_error)
        yaw_rate_cmd = self.balance_yaw_gain * float(np.clip(
            self.yaw_rate_ref - self.state[5],
            -self.yaw_rate_error_max,
            self.yaw_rate_error_max,
        ))
        u = self._wheel_velocity_from_body_commands(linear_velocity_cmd, yaw_rate_cmd)

        if self.balance_debug_log:
            now = self.get_clock().now()
            if self.last_debug_log_time is None or (now - self.last_debug_log_time).nanoseconds >= int(0.2 * 1e9):
                self.get_logger().info(
                    'unified_balance '
                    f'mode={self.supervisory_mode} '
                    f'pitch={self.state[2]:+.3f} pitch_ref={self.pitch_ref:+.3f} '
                    f'pitch_err={pitch_error:+.3f} pitch_rate={self.state[3]:+.3f} '
                    f'vel={self.state[1]:+.3f} vel_ref={self.velocity_ref:+.3f} '
                    f'int={self.balance_pitch_error_int:+.3f} '
                    f'wheel_v={linear_velocity_cmd:+.3f} yaw_term={yaw_rate_cmd:+.3f}'
                )
                self.last_debug_log_time = now

        return self._apply_output_mapping(u)

    def _handle_fall_lock(self) -> bool:
        pitch_abs = abs(float(self.state[2]))
        pitch_rate_abs = abs(float(self.state[3]))

        if self._is_emergency_condition() or pitch_abs > self.fall_lock_pitch:
            if not self.fall_latched:
                reason = 'emergency cut' if self._is_emergency_condition() else 'fall lock'
                self.get_logger().warn(
                    f'{reason} engaged: '
                    f'theta={math.degrees(self.state[2]):.2f}deg '
                    f'theta_dot={math.degrees(self.state[3]):.2f}deg/s '
                    f'v={self.state[1]:.3f}(raw={self.v_raw:.3f}) '
                    f'v_ref={self.velocity_ref:.3f} accel_ref={self.accel_ref:.3f} '
                    f'pitch_ref={math.degrees(self.pitch_ref):.2f}deg '
                    f'sign[pitch={self.pitch_sign:+.0f},drive={self.drive_sign:+.0f},'
                    f'odom={self.odom_velocity_sign:+.0f},out={self.output_sign:+.0f},'
                    f'recover={self.recover_sign:+.0f}]'
                )
            self.fall_latched = True
            self._set_supervisory_mode('fall_lock')

        if not self.fall_latched:
            return False

        recover_now = (
            pitch_abs < math.radians(self.balance_release_pitch_deg)
            and pitch_rate_abs < self.balance_release_pitch_rate
            and abs(float(self.state[1])) < 0.08
        )
        dt = 1.0 / self.control_rate
        if recover_now:
            self.fall_recover_timer += dt
        else:
            self.fall_recover_timer = 0.0

        self._publish_fall_brake_velocity()

        if self.fall_recover_timer >= self.fall_recover_hold_sec:
            self.fall_latched = False
            self.fall_recover_timer = 0.0
            self._reset_control_memory(full=True)
            self._freeze_targets_to_current_state()
            self._set_supervisory_mode('balance_hold')
            self.get_logger().info('fall lock released')
        return True

    def _control_loop(self):
        if not (self.imu_ready and self.odom_ready):
            return

        self._update_target_with_slew()
        if self._handle_fall_lock():
            return

        self._update_supervisory_mode()
        self._update_motion_targets()
        self._compute_accel_ref()
        self._compute_pitch_ref()
        u = self._compute_control_action()

        du_max = self.wheel_velocity_rate_max / self.control_rate
        u = np.clip(u, self.wheel_cmd_prev - du_max, self.wheel_cmd_prev + du_max)
        u = np.clip(u, -self.wheel_velocity_max, self.wheel_velocity_max)
        self.wheel_cmd_prev = u.copy()
        self.u_prev = u.copy()

        self._publish_wheel_velocity(float(u[0]), float(u[1]))


def main(args=None):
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
