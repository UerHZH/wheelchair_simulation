"""
级联 LQR 控制器 — 二轮自平衡轮椅
ROS2 Python 节点

状态向量: x = [p, v, θ, ω, ψ, ψ̇]
控制输入: u = [τ_L, τ_R]
控制结构:
  外环: 位置 / 航向误差 -> 速度 / 偏航角速度参考
  内环: LQR 跟踪 [v, θ, ω, ψ̇]

工程保护:
  1) 目标斜坡跟踪（避免目标一步跳变导致前倾过猛）
  2) 外环参考限幅（避免前进目标直接把车拉倒）
  3) 力矩变化率限幅（抑制瞬时力矩冲击）

订阅:
  /imu/data       (sensor_msgs/Imu)        — IMU 数据（俯仰角、偏航角、角速度）
  /odom           (nav_msgs/Odometry)       — 里程计数据（位移、速度）
  /target_pose    (geometry_msgs/PoseStamped) — 目标位姿

发布:
  /cmd_torque     (geometry_msgs/Wrench)    — 左右轮力矩命令
"""

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseStamped, Twist, Wrench


class LQRController(Node):
    """级联 LQR 控制器节点"""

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

        self.declare_parameter('lqr.Q', [2000.0, 500.0, 100000.0, 1000.0, 100.0, 100.0])
        self.declare_parameter('lqr.R', [2.0, 2.0])
        self.declare_parameter('lqi.enabled', False)
        self.declare_parameter('lqi.Qi', [120.0, 45000.0, 80.0])
        self.declare_parameter('lqi.integral_limit', [0.35, 0.20, 0.50])
        self.declare_parameter('lqi.manual_integral_gains', [4.0, 60.0, 2.0])

        self.declare_parameter('limits.torque_max', 50.0)
        self.declare_parameter('limits.velocity_max', 1.0)
        self.declare_parameter('limits.position_error_max', 0.25)
        self.declare_parameter('limits.pitch_error_max', 0.35)
        self.declare_parameter('limits.pitch_rate_error_max', 4.0)
        self.declare_parameter('limits.yaw_error_max', 0.35)
        self.declare_parameter('limits.yaw_rate_error_max', 2.0)
        self.declare_parameter('limits.torque_rate_max', 120.0)
        self.declare_parameter('limits.fall_lock_pitch_deg', 30.0)
        self.declare_parameter('limits.fall_brake_kv', 60.0)
        self.declare_parameter('limits.fall_brake_torque_max', 15.0)
        self.declare_parameter('limits.fall_brake_v_deadband', 0.01)
        self.declare_parameter('limits.cmd_vel_linear_max', 0.20)
        self.declare_parameter('limits.cmd_vel_angular_max', 1.0)

        self.declare_parameter('control.rate', 100.0)
        self.declare_parameter('control.position_target_slew_rate', 0.25)
        self.declare_parameter('control.yaw_target_slew_rate', 0.5)
        self.declare_parameter('control.velocity_target_slew_rate', 0.35)
        self.declare_parameter('control.use_cmd_vel', True)
        self.declare_parameter('control.cmd_vel_timeout_sec', 0.5)
        self.declare_parameter('control.pitch_sign', 1.0)
        self.declare_parameter('control.drive_sign', 1.0)
        self.declare_parameter('control.odom_velocity_sign', 1.0)
        self.declare_parameter('control.output_sign', -1.0)
        self.declare_parameter('control.auto_flip_output_sign', True)
        self.declare_parameter('control.auto_flip_recover_sign', True)
        self.declare_parameter('control.auto_flip_max_count', 2)
        self.declare_parameter('control.opposite_motion_hold_sec', 0.06)
        self.declare_parameter('control.auto_flip_cooldown_sec', 0.8)
        self.declare_parameter('control.fast_flip_pitch_deg', 8.0)
        self.declare_parameter('control.fast_flip_speed', 0.40)
        self.declare_parameter('control.fall_recover_hold_sec', 0.8)
        self.declare_parameter('control.balance_priority_pitch_deg', 4.0)
        self.declare_parameter('control.balance_release_pitch_deg', 2.0)
        self.declare_parameter('control.balance_release_pitch_rate', 0.4)
        self.declare_parameter('control.recover_pitch_k', 0.7)
        self.declare_parameter('control.recover_pitch_rate_k', 0.06)
        self.declare_parameter('control.recover_sign', 1.0)
        self.declare_parameter('control.recover_velocity_max', 0.25)
        self.declare_parameter('control.recover_velocity_slew_rate', 1.2)
        self.declare_parameter('control.recover_pitch_ref_k', 0.9)
        self.declare_parameter('control.recover_pitch_rate_ref_k', 0.10)
        self.declare_parameter('control.recover_pitch_ref_max_deg', 8.0)
        self.declare_parameter('control.use_nonlinear_recover', True)
        self.declare_parameter('control.recover_override_pitch_deg', 8.0)
        self.declare_parameter('control.recover_pd_kp', 180.0)
        self.declare_parameter('control.recover_pd_kd', 28.0)
        self.declare_parameter('control.recover_pd_kv', 25.0)
        self.declare_parameter('control.recover_high_speed_mps', 0.30)
        self.declare_parameter('control.recover_high_speed_kv_scale', 1.8)
        self.declare_parameter('control.outer_position_kp', 1.2)
        self.declare_parameter('control.outer_velocity_to_accel_kp', 2.0)
        self.declare_parameter('control.outer_velocity_to_accel_ki', 0.0)
        self.declare_parameter('control.outer_velocity_integral_limit', 0.4)
        self.declare_parameter('control.outer_accel_ref_max', 1.0)
        self.declare_parameter('control.outer_accel_ref_slew_rate', 2.5)
        self.declare_parameter('control.outer_yaw_kp', 1.5)
        self.declare_parameter('control.yaw_rate_cmd_max', 0.8)
        self.declare_parameter('control.motion_pitch_from_velocity_gain', 0.10)
        self.declare_parameter('control.motion_pitch_from_accel_gain', 0.05)
        self.declare_parameter('control.motion_pitch_ref_max_deg', 1.2)
        self.declare_parameter('control.motion_pitch_abort_deg', 1.0)
        self.declare_parameter('control.stable_hold_sec', 1.0)
        self.declare_parameter('control.creep_hold_sec', 1.5)
        self.declare_parameter('control.creep_velocity_max', 0.05)
        self.declare_parameter('control.creep_yaw_rate_max', 0.20)
        self.declare_parameter('control.creep_pitch_limit_deg', 0.35)
        self.declare_parameter('control.normal_pitch_limit_deg', 1.2)
        self.declare_parameter('control.enable_normal_move', False)
        self.declare_parameter('control.motion_position_deadband', 0.02)
        self.declare_parameter('control.motion_yaw_deadband_deg', 3.0)

        self.declare_parameter('target.position', 0.0)
        self.declare_parameter('target.yaw', 0.0)
        self.declare_parameter('target.pitch_bias', 0.0)
        self.declare_parameter('target.pitch_bias_limit', 0.02)

        self.declare_parameter('topics.imu', '/imu/data')
        self.declare_parameter('topics.odom', '/odom')
        self.declare_parameter('topics.cmd_torque', '/cmd_torque')
        self.declare_parameter('topics.target_pose', '/target_pose')
        self.declare_parameter('topics.cmd_vel', '/cmd_vel')

        # ---- 读取参数 ----
        self._load_params()

        # ---- 构建 A、B 矩阵并求解 K ----
        self._build_system()

        # ---- 状态变量 ----
        # x = [p, v, θ, ω, ψ, ψ̇]
        self.state = np.zeros(6)
        self.target_cmd = np.array([self.target_position, 0.0, self.target_pitch_bias, 0.0, self.target_yaw, 0.0])
        self.target = np.array([self.target_position, 0.0, self.target_pitch_bias, 0.0, self.target_yaw, 0.0])
        self.velocity_ref = 0.0
        self.accel_ref = 0.0
        self.yaw_rate_ref = 0.0
        self.pitch_ref = self.target_pitch_bias
        self.velocity_error_int = 0.0
        self.int_error = np.zeros(3)
        self.u_prev = np.zeros(2)
        self.balance_hold_active = False
        self.recover_active = False
        self.motion_mode = 'balance_only'
        self.stable_timer_sec = 0.0
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.last_cmd_vel_time = None
        self.v_raw = 0.0
        self.fall_latched = False
        self.fall_recover_timer = 0.0
        self.opposite_motion_timer = 0.0
        self.output_flip_count = 0
        self.recover_flip_count = 0
        self.last_flip_time_sec = -1e9

        # ---- 数据就绪标志 ----
        self.imu_ready = False
        self.odom_ready = False

        # ---- QoS: IMU 通常用 BEST_EFFORT ----
        imu_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---- 订阅 ----
        imu_topic = self.get_parameter('topics.imu').value
        odom_topic = self.get_parameter('topics.odom').value
        target_topic = self.get_parameter('topics.target_pose').value
        cmd_vel_topic = self.get_parameter('topics.cmd_vel').value

        self.imu_sub = self.create_subscription(
            Imu, imu_topic, self._imu_callback, imu_qos)
        self.odom_sub = self.create_subscription(
            Odometry, odom_topic, self._odom_callback, 10)
        self.target_sub = self.create_subscription(
            PoseStamped, target_topic, self._target_callback, 10)
        self.cmd_vel_sub = self.create_subscription(
            Twist, cmd_vel_topic, self._cmd_vel_callback, 10)

        # ---- 发布 ----
        cmd_topic = self.get_parameter('topics.cmd_torque').value
        self.cmd_pub = self.create_publisher(Wrench, cmd_topic, 10)
        self.add_on_set_parameters_callback(self._on_param_update)

        # ---- 控制定时器 ----
        dt = 1.0 / self.control_rate
        self.timer = self.create_timer(dt, self._control_loop)

        self.get_logger().info('=' * 50)
        self.get_logger().info('级联 LQR 控制器已启动')
        self.get_logger().info(f'控制频率: {self.control_rate} Hz')
        self.get_logger().info(f'力矩限幅: ±{self.torque_max} N·m')
        self.get_logger().info(f'力矩变化率限幅: {self.torque_rate_max:.1f} N·m/s')
        self.get_logger().info(
            f'平衡优先阈值: 进入>{self.balance_priority_pitch_deg:.1f}°, '
            f'退出<{self.balance_release_pitch_deg:.1f}°'
        )
        self.get_logger().info(f'俯仰平衡偏置: {math.degrees(self.target_pitch_bias):.2f}°')
        self.get_logger().info(f'目标位置: {self.target_position} m')
        self.get_logger().info(f'目标航向: {math.degrees(self.target_yaw):.1f}°')
        self.get_logger().info(
            f'外环增益: k_pos={self.outer_position_kp:.2f}, '
            f'k_yaw={self.outer_yaw_kp:.2f}'
        )
        self.get_logger().info(
            f'运动状态机: stable_hold={self.stable_hold_sec:.2f}s, '
            f'creep_hold={self.creep_hold_sec:.2f}s, '
            f'creep_vmax={self.creep_velocity_max:.2f}m/s'
        )
        self.get_logger().info(f'K 矩阵:\n{self.K}')
        self.get_logger().info('=' * 50)

    def _on_param_update(self, _params):
        """Runtime parameter hot-reload for RL/auto-tuning."""
        try:
            self._load_params()
            self._build_system()
            self.target_cmd[0] = self.target_position
            self.target_cmd[2] = self.target_pitch_bias
            self.target_cmd[4] = self.target_yaw
            self.target[2] = self.target_pitch_bias
            self.velocity_ref = 0.0
            self.accel_ref = 0.0
            self.yaw_rate_ref = 0.0
            self.pitch_ref = self.target_pitch_bias
            self.velocity_error_int = 0.0
            self.int_error = np.zeros(3)
            self.motion_mode = 'balance_only'
            self.stable_timer_sec = 0.0
            self.recover_active = False
            self.fall_latched = False
            self.fall_recover_timer = 0.0
            self.opposite_motion_timer = 0.0
            self.output_flip_count = 0
            self.recover_flip_count = 0
            self.last_flip_time_sec = -1e9
            self.get_logger().info('参数已热更新并重建 K 矩阵')
            return SetParametersResult(successful=True)
        except Exception as exc:
            return SetParametersResult(successful=False, reason=str(exc))

    # ================================================================
    #  参数加载
    # ================================================================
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

        Q_list = self.get_parameter('lqr.Q').value
        R_list = self.get_parameter('lqr.R').value
        self.Q = np.diag(Q_list)
        self.R = np.diag(R_list)
        self.lqi_enabled = self.get_parameter('lqi.enabled').value
        self.Qi = np.diag(self.get_parameter('lqi.Qi').value)
        self.integral_limit = np.array(self.get_parameter('lqi.integral_limit').value, dtype=float)
        self.manual_integral_gains = np.array(
            self.get_parameter('lqi.manual_integral_gains').value,
            dtype=float,
        )

        self.torque_max = self.get_parameter('limits.torque_max').value
        self.velocity_max = self.get_parameter('limits.velocity_max').value
        self.position_error_max = self.get_parameter('limits.position_error_max').value
        self.pitch_error_max = self.get_parameter('limits.pitch_error_max').value
        self.pitch_rate_error_max = self.get_parameter('limits.pitch_rate_error_max').value
        self.yaw_error_max = self.get_parameter('limits.yaw_error_max').value
        self.yaw_rate_error_max = self.get_parameter('limits.yaw_rate_error_max').value
        self.torque_rate_max = self.get_parameter('limits.torque_rate_max').value
        self.fall_lock_pitch = math.radians(self.get_parameter('limits.fall_lock_pitch_deg').value)
        self.fall_brake_kv = self.get_parameter('limits.fall_brake_kv').value
        self.fall_brake_torque_max = self.get_parameter('limits.fall_brake_torque_max').value
        self.fall_brake_v_deadband = self.get_parameter('limits.fall_brake_v_deadband').value
        self.cmd_vel_linear_max = self.get_parameter('limits.cmd_vel_linear_max').value
        self.cmd_vel_angular_max = self.get_parameter('limits.cmd_vel_angular_max').value

        self.control_rate = self.get_parameter('control.rate').value
        self.position_target_slew_rate = self.get_parameter('control.position_target_slew_rate').value
        self.yaw_target_slew_rate = self.get_parameter('control.yaw_target_slew_rate').value
        self.velocity_target_slew_rate = self.get_parameter('control.velocity_target_slew_rate').value
        self.use_cmd_vel = self.get_parameter('control.use_cmd_vel').value
        self.cmd_vel_timeout_sec = self.get_parameter('control.cmd_vel_timeout_sec').value
        self.pitch_sign = 1.0 if self.get_parameter('control.pitch_sign').value >= 0.0 else -1.0
        self.drive_sign = 1.0 if self.get_parameter('control.drive_sign').value >= 0.0 else -1.0
        self.odom_velocity_sign = (
            1.0 if self.get_parameter('control.odom_velocity_sign').value >= 0.0 else -1.0
        )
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
        self.outer_velocity_to_accel_kp = self.get_parameter(
            'control.outer_velocity_to_accel_kp'
        ).value
        self.outer_velocity_to_accel_ki = self.get_parameter(
            'control.outer_velocity_to_accel_ki'
        ).value
        self.outer_velocity_integral_limit = self.get_parameter(
            'control.outer_velocity_integral_limit'
        ).value
        self.outer_accel_ref_max = self.get_parameter('control.outer_accel_ref_max').value
        self.outer_accel_ref_slew_rate = self.get_parameter(
            'control.outer_accel_ref_slew_rate'
        ).value
        self.outer_yaw_kp = self.get_parameter('control.outer_yaw_kp').value
        self.yaw_rate_cmd_max = self.get_parameter('control.yaw_rate_cmd_max').value
        self.motion_pitch_from_velocity_gain = self.get_parameter(
            'control.motion_pitch_from_velocity_gain'
        ).value
        self.motion_pitch_from_accel_gain = self.get_parameter(
            'control.motion_pitch_from_accel_gain'
        ).value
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
        self.target_position = self.get_parameter('target.position').value
        self.target_yaw = self.get_parameter('target.yaw').value
        pitch_bias_limit = abs(self.get_parameter('target.pitch_bias_limit').value)
        raw_pitch_bias = self.get_parameter('target.pitch_bias').value
        self.target_pitch_bias = float(np.clip(raw_pitch_bias, -pitch_bias_limit, pitch_bias_limit))
        if abs(raw_pitch_bias - self.target_pitch_bias) > 1e-9:
            self.get_logger().warn(
                f'pitch_bias={raw_pitch_bias:.5f} exceeds safe limit ±{pitch_bias_limit:.5f}, '
                f'clamped to {self.target_pitch_bias:.5f}'
            )

    # ================================================================
    #  构建状态空间 & 求解 LQR
    # ================================================================
    def _build_system(self):
        """构建 A、B 矩阵，调用 scipy.linalg.solve_continuous_are 求解 K"""
        from scipy.linalg import solve_continuous_are
        from numpy.linalg import LinAlgError

        det_pitch = (self.M + self.m) * self.J_pitch + self.M ** 2 * self.L ** 2

        # A 矩阵 (6x6)
        self.A = np.zeros((6, 6))
        self.A[0, 1] = 1.0                                              # ṗ = v
        self.A[1, 1] = -self.beta_pitch / (self.M + self.m)             # v̇ 阻尼
        self.A[1, 2] = self.M * self.g * self.L / det_pitch             # v̇ 受 θ 影响
        self.A[2, 3] = 1.0                                              # θ̇ = ω
        self.A[3, 1] = self.beta_pitch / det_pitch                      # ω̇ 受 v 影响
        self.A[3, 2] = (self.M + self.m) * self.g * self.L / det_pitch  # ω̇ 受 θ 影响
        self.A[4, 5] = 1.0                                              # ψ̇ = ψ̇
        self.A[5, 5] = -self.beta_yaw / self.J_yaw                      # ψ̈ 阻尼

        # B 矩阵 (6x2)
        self.B = np.zeros((6, 2))
        self.B[1, 0] = (self.J_pitch + self.M * self.L ** 2) / det_pitch
        self.B[1, 1] = (self.J_pitch + self.M * self.L ** 2) / det_pitch
        self.B[3, 0] = -self.M * self.L / det_pitch
        self.B[3, 1] = -self.M * self.L / det_pitch
        self.B[5, 0] = self.d / (2 * self.R_wheel * self.J_yaw)
        self.B[5, 1] = -self.d / (2 * self.R_wheel * self.J_yaw)

        if self.lqi_enabled:
            self.C_int = np.zeros((3, 6))
            self.C_int[0, 1] = 1.0  # velocity error integral
            self.C_int[1, 2] = 1.0  # pitch error integral
            self.C_int[2, 5] = 1.0  # yaw-rate error integral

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

        self.get_logger().info('A 矩阵构建完成')
        self.get_logger().info('B 矩阵构建完成')
        self.get_logger().info(f'Riccati 方程求解完成, integral_mode={self.lqi_mode}')

    # ================================================================
    #  回调函数
    # ================================================================
    def _imu_callback(self, msg: Imu):
        """从 IMU 提取俯仰角 θ、偏航角 ψ、角速度 ω、ψ̇"""
        qx, qy, qz, qw = (
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )

        # 四元数 → 欧拉角 (roll, pitch, yaw)
        # roll  (x轴旋转) — 不使用
        # pitch (y轴旋转) — 俯仰角 θ
        # yaw   (z轴旋转) — 偏航角 ψ
        sinr_cosp = 2.0 * (qw * qx + qy * qz)
        cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
        # roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (qw * qy - qz * qx)
        sinp = max(-1.0, min(1.0, sinp))  # 数值保护
        pitch = math.asin(sinp)

        siny_cosp = 2.0 * (qw * qz + qx * qy)
        cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        # 角速度 (rad/s)
        omega = msg.angular_velocity.y   # 俯仰角速度 ω
        psi_dot = msg.angular_velocity.z  # 偏航角速度 ψ̇

        self.state[2] = self.pitch_sign * pitch       # θ
        self.state[3] = self.pitch_sign * omega       # ω
        self.state[4] = yaw         # ψ
        self.state[5] = psi_dot     # ψ̇

        self.imu_ready = True

    def _odom_callback(self, msg: Odometry):
        """从里程计提取位移 p、速度 v"""
        self.state[0] = msg.pose.pose.position.x  # p
        self.v_raw = msg.twist.twist.linear.x
        self.state[1] = self.odom_velocity_sign * self.v_raw   # v
        self.odom_ready = True

    def _target_callback(self, msg: PoseStamped):
        """更新目标位姿"""
        self.target_cmd[0] = msg.pose.position.x                # 目标位移
        # 从四元数提取目标 yaw
        qz = msg.pose.orientation.z
        qw = msg.pose.orientation.w
        self.target_cmd[4] = 2.0 * math.atan2(qz, qw)          # 目标偏航角
        self.get_logger().info(
            f'目标更新: 位置={self.target_cmd[0]:.2f}m, '
            f'航向={math.degrees(self.target_cmd[4]):.1f}°'
        )

    def _cmd_vel_callback(self, msg: Twist):
        """速度指令输入，用于速度模式测试。"""
        self.cmd_v = float(np.clip(msg.linear.x, -self.cmd_vel_linear_max, self.cmd_vel_linear_max))
        self.cmd_w = float(np.clip(msg.angular.z, -self.cmd_vel_angular_max, self.cmd_vel_angular_max))
        self.last_cmd_vel_time = self.get_clock().now()

    def _is_cmd_vel_active(self) -> bool:
        if not self.use_cmd_vel or self.last_cmd_vel_time is None:
            return False
        now = self.get_clock().now()
        age_ns = (now - self.last_cmd_vel_time).nanoseconds
        return age_ns >= 0 and age_ns < int(self.cmd_vel_timeout_sec * 1e9)

    def _publish_torque(self, tau_l: float, tau_r: float):
        cmd = Wrench()
        cmd.force.x = 0.0
        cmd.force.y = 0.0
        cmd.force.z = 0.0
        cmd.torque.x = float(tau_l)
        cmd.torque.y = float(tau_r)
        cmd.torque.z = 0.0
        self.cmd_pub.publish(cmd)

    def _publish_fall_brake_torque(self):
        v_for_brake = float(self.state[1])
        if abs(v_for_brake) < self.fall_brake_v_deadband:
            brake = 0.0
        else:
            brake = -self.fall_brake_kv * v_for_brake
            brake = float(np.clip(brake, -self.fall_brake_torque_max, self.fall_brake_torque_max))
        self._publish_torque(brake, brake)

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        """Wrap angle into [-pi, pi]."""
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    def _update_target_with_slew(self):
        """Limit target update speed to avoid step command induced tipping."""
        dt = 1.0 / self.control_rate

        pos_step = self.position_target_slew_rate * dt
        pos_delta = float(self.target_cmd[0] - self.target[0])
        self.target[0] += float(np.clip(pos_delta, -pos_step, pos_step))

        yaw_step = self.yaw_target_slew_rate * dt
        yaw_delta = self._wrap_angle(float(self.target_cmd[4] - self.target[4]))
        self.target[4] = self._wrap_angle(
            float(self.target[4] + np.clip(yaw_delta, -yaw_step, yaw_step))
        )

    def _update_balance_priority(self):
        """When tilt is large, freeze motion targets and prioritize balancing."""
        pitch = float(abs(self.state[2]))
        pitch_rate = float(abs(self.state[3]))
        enter_th = math.radians(self.balance_priority_pitch_deg)
        release_th = math.radians(self.balance_release_pitch_deg)

        if pitch > enter_th:
            self.balance_hold_active = True
        elif self.balance_hold_active and pitch < release_th and pitch_rate < self.balance_release_pitch_rate:
            self.balance_hold_active = False

        if self.balance_hold_active:
            # Freeze moving targets at current posture to avoid "chasing distance while falling".
            self.target[0] = self.state[0]
            self.target[4] = self.state[4]

    def _set_motion_mode(self, mode: str):
        if mode != self.motion_mode:
            self.motion_mode = mode
            self.get_logger().info(f'运动模式切换 -> {mode}')

    def _update_motion_mode(self):
        dt = 1.0 / self.control_rate
        pitch = float(abs(self.state[2]))
        pitch_rate = float(abs(self.state[3]))
        pos_err = abs(float(self.target[0] - self.state[0]))
        yaw_err = abs(self._wrap_angle(float(self.target[4] - self.state[4])))

        stable_pitch = math.radians(self.balance_release_pitch_deg)
        motion_abort_pitch = math.radians(self.motion_pitch_abort_deg)
        creep_pitch = math.radians(self.creep_pitch_limit_deg)
        normal_pitch = math.radians(self.normal_pitch_limit_deg)
        yaw_deadband = math.radians(self.motion_yaw_deadband_deg)
        cmd_vel_active = self._is_cmd_vel_active()
        cmd_motion_requested = cmd_vel_active and (
            abs(self.cmd_v) > 1e-4 or abs(self.cmd_w) > 1e-3
        )

        stable_now = pitch < stable_pitch and pitch_rate < self.balance_release_pitch_rate
        motion_requested = (
            pos_err > self.motion_position_deadband
            or yaw_err > yaw_deadband
            or cmd_motion_requested
        )

        if stable_now:
            self.stable_timer_sec += dt
        else:
            self.stable_timer_sec = 0.0

        if self.balance_hold_active:
            self._set_motion_mode('balance_only')
            return

        if pitch > motion_abort_pitch:
            self._set_motion_mode('balance_only')
            return

        if not motion_requested:
            self._set_motion_mode('balance_only')
            return

        if self.motion_mode == 'balance_only':
            if self.stable_timer_sec >= self.stable_hold_sec:
                self._set_motion_mode('creep_move')
        elif self.motion_mode == 'creep_move':
            if pitch > creep_pitch or pitch_rate > self.balance_release_pitch_rate:
                self._set_motion_mode('balance_only')
                return
            if self.enable_normal_move and self.stable_timer_sec >= self.creep_hold_sec:
                self._set_motion_mode('normal_move')
        else:
            if pitch > normal_pitch or pitch_rate > self.balance_release_pitch_rate:
                self._set_motion_mode('creep_move')

    def _slew_scalar(self, current: float, target: float, rate: float) -> float:
        dt = 1.0 / self.control_rate
        step = max(rate, 0.0) * dt
        return float(current + np.clip(target - current, -step, step))

    def _update_outer_refs(self):
        """Convert position / yaw error into conservative velocity / yaw-rate references."""
        cmd_vel_active = self._is_cmd_vel_active()
        cmd_motion_requested = cmd_vel_active and (
            abs(self.cmd_v) > 1e-4 or abs(self.cmd_w) > 1e-3
        )
        pitch_abs = abs(float(self.state[2]))
        pitch_rate_abs = abs(float(self.state[3]))
        recover_now = (
            pitch_abs > math.radians(self.balance_release_pitch_deg)
            or pitch_rate_abs > self.balance_release_pitch_rate
        )
        self.recover_active = recover_now

        if self.balance_hold_active or recover_now:
            # Active balancing: generate recovery velocity from tilt states.
            target_v = self.recover_sign * (
                self.recover_pitch_k * float(self.state[2])
                + self.recover_pitch_rate_k * float(self.state[3])
            )
            target_v = float(np.clip(target_v, -self.recover_velocity_max, self.recover_velocity_max))
            target_yaw_rate = 0.0
        elif cmd_motion_requested:
            target_v = self.drive_sign * self.cmd_v
            target_yaw_rate = self.cmd_w
        elif self.motion_mode == 'balance_only':
            target_v = 0.0
            target_yaw_rate = 0.0
        else:
            pos_err = float(np.clip(self.target[0] - self.state[0], -self.position_error_max, self.position_error_max))
            yaw_err = self._wrap_angle(float(self.target[4] - self.state[4]))
            yaw_err = float(np.clip(yaw_err, -self.yaw_error_max, self.yaw_error_max))

            if self.motion_mode == 'creep_move':
                velocity_cap = min(self.velocity_max, self.creep_velocity_max)
                yaw_rate_cap = min(self.yaw_rate_cmd_max, self.creep_yaw_rate_max)
            else:
                velocity_cap = self.velocity_max
                yaw_rate_cap = self.yaw_rate_cmd_max

            target_v = float(np.clip(
                self.outer_position_kp * pos_err,
                -velocity_cap,
                velocity_cap,
            ))
            target_yaw_rate = float(np.clip(
                self.outer_yaw_kp * yaw_err,
                -yaw_rate_cap,
                yaw_rate_cap,
            ))

        v_slew_rate = self.recover_velocity_slew_rate if recover_now else self.velocity_target_slew_rate
        self.velocity_ref = self._slew_scalar(
            self.velocity_ref,
            target_v,
            v_slew_rate,
        )
        self.yaw_rate_ref = self._slew_scalar(
            self.yaw_rate_ref,
            target_yaw_rate,
            self.yaw_target_slew_rate,
        )

    def _update_pitch_ref(self):
        """Generate pitch reference from acceleration reference (velocity loop output)."""
        dt = 1.0 / self.control_rate
        if self.motion_mode == 'balance_only' and (not self.recover_active):
            self.velocity_error_int = 0.0
            accel_target = 0.0
        else:
            v_err = float(self.velocity_ref - self.state[1])
            self.velocity_error_int += v_err * dt
            self.velocity_error_int = float(np.clip(
                self.velocity_error_int,
                -self.outer_velocity_integral_limit,
                self.outer_velocity_integral_limit,
            ))
            accel_target = (
                self.outer_velocity_to_accel_kp * v_err
                + self.outer_velocity_to_accel_ki * self.velocity_error_int
            )
            accel_target = float(np.clip(
                accel_target,
                -self.outer_accel_ref_max,
                self.outer_accel_ref_max,
            ))

        self.accel_ref = self._slew_scalar(
            self.accel_ref,
            accel_target,
            self.outer_accel_ref_slew_rate,
        )

        if self.recover_active:
            recover_pitch = self.recover_sign * (
                self.recover_pitch_ref_k * float(self.state[2])
                + self.recover_pitch_rate_ref_k * float(self.state[3])
            )
            recover_pitch_limit = math.radians(self.recover_pitch_ref_max_deg)
            pitch_cmd = self.target_pitch_bias + float(
                np.clip(recover_pitch, -recover_pitch_limit, recover_pitch_limit)
            )
        else:
            pitch_ff = (
                self.motion_pitch_from_velocity_gain * self.velocity_ref
                + self.motion_pitch_from_accel_gain * self.accel_ref
            )
            pitch_limit = math.radians(self.motion_pitch_ref_max_deg)
            pitch_cmd = self.target_pitch_bias + float(np.clip(pitch_ff, -pitch_limit, pitch_limit))

        if self.motion_mode == 'balance_only' and (not self.recover_active):
            pitch_cmd = self.target_pitch_bias

        self.pitch_ref = pitch_cmd

    # ================================================================
    #  控制循环
    # ================================================================
    def _control_loop(self):
        """主控制循环：计算 LQR 控制量并发布"""
        if not self.imu_ready or not self.odom_ready:
            return

        pitch_abs = abs(float(self.state[2]))
        pitch_rate_abs = abs(float(self.state[3]))

        if pitch_abs > self.fall_lock_pitch:
            if not self.fall_latched:
                self.get_logger().warn(
                    'fall lock engaged: '
                    f'theta={math.degrees(self.state[2]):.2f}deg '
                    f'theta_dot={math.degrees(self.state[3]):.2f}deg/s '
                    f'v={self.state[1]:.3f}(raw={self.v_raw:.3f}) '
                    f'v_ref={self.velocity_ref:.3f} pitch_ref={math.degrees(self.pitch_ref):.2f}deg '
                    f'sign[pitch={self.pitch_sign:+.0f},drive={self.drive_sign:+.0f},'
                    f'odom={self.odom_velocity_sign:+.0f},out={self.output_sign:+.0f},'
                    f'recover={self.recover_sign:+.0f}]'
                )
            self.fall_latched = True

        if self.fall_latched:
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

            self.velocity_ref = 0.0
            self.accel_ref = 0.0
            self.yaw_rate_ref = 0.0
            self.pitch_ref = self.target_pitch_bias
            self.velocity_error_int = 0.0
            self.int_error = np.zeros(3)
            self.u_prev = np.zeros(2)
            self._set_motion_mode('balance_only')
            self._publish_fall_brake_torque()

            if self.fall_recover_timer >= self.fall_recover_hold_sec:
                self.fall_latched = False
                self.fall_recover_timer = 0.0
                self.get_logger().info('fall lock released')
            return

        self._update_target_with_slew()
        self._update_balance_priority()
        self._update_motion_mode()
        self._update_outer_refs()
        self._update_pitch_ref()

        # Auto-diagnose signs in recovery:
        # 1) flip output_sign first
        # 2) if still opposite and output flips exhausted, flip recover_sign
        if self.recover_active and abs(self.velocity_ref) > 0.015 and abs(float(self.state[1])) > 0.06:
            opposite_motion = self.velocity_ref * float(self.state[1]) < 0.0
            fast_flip_now = (
                opposite_motion
                and abs(float(self.state[2])) >= self.fast_flip_pitch
                and abs(float(self.state[1])) >= self.fast_flip_speed
            )
            now_sec = self.get_clock().now().nanoseconds * 1e-9
            cooldown_ok = (now_sec - self.last_flip_time_sec) >= self.auto_flip_cooldown_sec
            if opposite_motion:
                self.opposite_motion_timer += 1.0 / self.control_rate
            else:
                self.opposite_motion_timer = 0.0
            if fast_flip_now:
                self.opposite_motion_timer = self.opposite_motion_hold_sec
            if self.opposite_motion_timer >= self.opposite_motion_hold_sec and cooldown_ok:
                flipped = False
                if self.auto_flip_output_sign and self.output_flip_count < self.auto_flip_max_count:
                    self.output_sign *= -1.0
                    self.output_flip_count += 1
                    flipped = True
                    self.get_logger().warn(
                        f'auto flipped control.output_sign to {self.output_sign:+.0f} '
                        f'(count={self.output_flip_count}) due to opposite recovery motion'
                    )
                elif self.auto_flip_recover_sign and self.recover_flip_count < self.auto_flip_max_count:
                    self.recover_sign *= -1.0
                    self.recover_flip_count += 1
                    flipped = True
                    # Reset refs and integrators to avoid immediately re-applying stale wrong-direction action.
                    self.velocity_ref = 0.0
                    self.accel_ref = 0.0
                    self.pitch_ref = self.target_pitch_bias
                    self.velocity_error_int = 0.0
                    self.int_error = np.zeros(3)
                    self.u_prev = np.zeros(2)
                    self.get_logger().warn(
                        f'auto flipped control.recover_sign to {self.recover_sign:+.0f} '
                        f'(count={self.recover_flip_count}) due to opposite recovery motion'
                    )
                else:
                    self.get_logger().warn(
                        'opposite recovery motion persists but auto-flip limits reached. '
                        'Please verify control.pitch_sign / control.odom_velocity_sign.'
                    )
                if flipped:
                    self.last_flip_time_sec = now_sec
                    self.opposite_motion_timer = 0.0
        else:
            self.opposite_motion_timer = 0.0

        # 级联控制:
        # 1) 外环把位置/航向误差变成速度/偏航角速度参考
        # 2) 根据速度/加速度参考生成动态俯仰参考
        # 3) 内环 LQR 主要负责跟踪速度、俯仰、俯仰角速度和偏航角速度
        error = np.zeros(6)
        error[1] = self.state[1] - self.velocity_ref
        error[2] = self.state[2] - self.pitch_ref
        error[3] = self.state[3]
        error[5] = self.state[5] - self.yaw_rate_ref

        error[1] = np.clip(error[1], -self.velocity_max, self.velocity_max)
        error[2] = np.clip(error[2], -self.pitch_error_max, self.pitch_error_max)
        error[3] = np.clip(error[3], -self.pitch_rate_error_max, self.pitch_rate_error_max)
        error[5] = np.clip(error[5], -self.yaw_rate_error_max, self.yaw_rate_error_max)

        if self.lqi_enabled:
            dt = 1.0 / self.control_rate
            int_input = np.array([error[1], error[2], error[5]])
            if np.all(np.abs(self.u_prev) < 0.98 * self.torque_max):
                self.int_error += int_input * dt
                self.int_error = np.clip(self.int_error, -self.integral_limit, self.integral_limit)

        # LQI / LQR 控制律（小角度） + 大倾角非线性恢复（大角度）
        use_recover_override = (
            self.use_nonlinear_recover
            and abs(float(self.state[2])) > math.radians(self.recover_override_pitch_deg)
        )
        if use_recover_override:
            # Large-angle recovery: prioritize direct stabilization over reference tracking.
            # This is a common open-source balancing pattern:
            #   torque ~ -k_theta*theta - k_omega*theta_dot - k_v*v
            # It avoids runaway when v_ref/pitch_ref become temporarily unreliable.
            theta_err = float(-self.state[2])
            v_err = float(-self.state[1])
            kv = self.recover_pd_kv
            if abs(float(self.state[1])) > self.recover_high_speed_mps:
                kv *= self.recover_high_speed_kv_scale
            torque_sum = (
                self.recover_pd_kp * theta_err
                + self.recover_pd_kd * (0.0 - float(self.state[3]))
                + kv * v_err
            )
            u = np.array([torque_sum, torque_sum], dtype=float)
        else:
            u = -self.K @ error - self.Ki @ self.int_error
        u = self.output_sign * u

        # 力矩变化率限幅，抑制冲击
        max_du = self.torque_rate_max / self.control_rate
        du = np.clip(u - self.u_prev, -max_du, max_du)
        u = self.u_prev + du

        # 力矩限幅
        u = np.clip(u, -self.torque_max, self.torque_max)
        self.u_prev = u

        # 发布力矩命令
        self._publish_torque(float(u[0]), float(u[1]))

        # 低频日志（每秒一次）
        self._log_counter = getattr(self, '_log_counter', 0) + 1
        if self._log_counter % int(self.control_rate) == 0:
            recover_flag = (
                self.use_nonlinear_recover
                and abs(float(self.state[2])) > math.radians(self.recover_override_pitch_deg)
            )
            self.get_logger().info(
                f'mode={self.motion_mode}  '
                f'p={self.state[0]:.3f}m  v={self.state[1]:.3f}(raw={self.v_raw:.3f})/{self.velocity_ref:.3f}m/s  '
                f'θ={math.degrees(self.state[2]):.2f}/{math.degrees(self.pitch_ref):.2f}°  '
                f'ψ={math.degrees(self.state[4]):.2f}°  '
                f'ψdot={math.degrees(self.state[5]):.2f}/{math.degrees(self.yaw_rate_ref):.2f}°/s  '
                f'int=[{self.int_error[0]:.3f},{self.int_error[1]:.3f},{self.int_error[2]:.3f}]  '
                f'τ_L={u[0]:.2f}  τ_R={u[1]:.2f}  '
                f'recover={recover_flag}  '
                f'sign[pitch={self.pitch_sign:+.0f},drive={self.drive_sign:+.0f},'
                f'odom={self.odom_velocity_sign:+.0f},out={self.output_sign:+.0f}]'
            )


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
