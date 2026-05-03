#!/usr/bin/env python3
"""
RL tuner for lean-centered LQR parameters using CEM (Cross-Entropy Method).

Default behavior targets the failure case observed in Gazebo:
1) settle at zero command,
2) keep balance with zero cmd_vel,
3) apply a tiny cmd_vel,
4) remove the command and reward a stable stop.

The tuner supports both a fast in-process reset path and a slower full-stack
external restart fallback. The fast reset path preserves the running
Gazebo/RViz session and is the default for iterative tuning.
"""

import math
import random
import re
import shlex
import subprocess
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import rclpy
from geometry_msgs.msg import PoseStamped, Twist, Wrench
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as MsgParameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Empty


ROS2_YAML_HEADER = "/**:\n  ros__parameters:\n"


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


@dataclass
class EpisodeStats:
    fallen: bool
    survived_sec: float
    progress_x: float
    move_avg_speed: float
    move_pitch_rate_rms: float
    stop_pitch_rate_rms: float
    torque_rate_mean: float
    final_speed: float
    stop_avg_speed: float
    max_tilt_deg: float
    final_pitch_deg: float
    reward: float


class RLLQRCEMTuner(Node):
    def __init__(self):
        super().__init__('rl_lqr_cem_tuner')

        # CEM settings
        self.declare_parameter('iterations', 10)
        self.declare_parameter('population', 12)
        self.declare_parameter('elites', 3)
        self.declare_parameter('seed', 7)
        self.declare_parameter('two_stage', True)
        self.declare_parameter('balance_iterations', 6)
        self.declare_parameter('motion_iterations', 6)

        # Episode settings
        self.declare_parameter('settle_sec', 2.0)
        self.declare_parameter('balance_run_sec', 8.0)
        self.declare_parameter('move_sec', 2.0)
        self.declare_parameter('stop_sec', 4.0)
        self.declare_parameter('cmd_v_test', 0.01)
        self.declare_parameter('cmd_w_test', 0.0)
        self.declare_parameter('fall_tilt_deg', 35.0)
        self.declare_parameter('publish_hz', 40.0)
        self.declare_parameter('min_progress_m', 0.004)
        self.declare_parameter('min_move_speed', 0.004)
        self.declare_parameter('reward_pitch_rate_rms_w', 0.08)
        self.declare_parameter('reward_torque_rate_w', 0.01)
        self.declare_parameter(
            'reset_services',
            ['/gazebo/reset_world', '/reset_world', '/gazebo/reset_simulation', '/reset_simulation'],
        )

        # Reset / external restart settings
        self.declare_parameter('reset_mode', 'in_process_reset')
        self.declare_parameter('external_restart_cmd', '')
        self.declare_parameter('external_restart_timeout_sec', 90.0)
        self.declare_parameter(
            'pause_services',
            ['/gazebo/pause_physics', '/pause_physics'],
        )
        self.declare_parameter(
            'unpause_services',
            ['/gazebo/unpause_physics', '/unpause_physics'],
        )
        self.declare_parameter(
            'bridge_reset_services',
            ['/torque_bridge/reset_episode'],
        )
        self.declare_parameter(
            'controller_reset_services',
            ['/lqr_controller/reset_episode'],
        )
        self.declare_parameter('post_reset_settle_sec', 0.35)
        self.declare_parameter('pose_reset_services', ['/episode_reset_manager/reset_episode_pose'])
        self.declare_parameter('reset_manager_node', '/episode_reset_manager')
        self.declare_parameter('episode_initial_x', 0.0)
        self.declare_parameter('episode_initial_y', 0.0)
        self.declare_parameter('episode_initial_z', 0.45)
        self.declare_parameter('episode_initial_roll_deg', 0.0)
        self.declare_parameter('episode_initial_pitch_deg', 4.0)
        self.declare_parameter('episode_initial_yaw_deg', 0.0)
        self.declare_parameter('balance_only_cmd_v', 0.0)
        self.declare_parameter('balance_only_cmd_w', 0.0)

        # IO / persistence
        self.declare_parameter('controller_node', '/lqr_controller')
        self.declare_parameter('export_yaml', '/tmp/rl_lqr_best_params.yaml')
        self.declare_parameter('write_back_source_yaml', True)
        self.declare_parameter('source_yaml', '')
        self.declare_parameter('episode_mode', 'cmd_vel')
        self.declare_parameter('tuning_mode', 'balance_then_move')

        self.iterations = int(self.get_parameter('iterations').value)
        self.population = int(self.get_parameter('population').value)
        self.elites = int(self.get_parameter('elites').value)
        self.two_stage = bool(self.get_parameter('two_stage').value)
        self.balance_iterations = int(self.get_parameter('balance_iterations').value)
        self.motion_iterations = int(self.get_parameter('motion_iterations').value)

        self.settle_sec = float(self.get_parameter('settle_sec').value)
        self.balance_run_sec = float(self.get_parameter('balance_run_sec').value)
        self.move_sec = float(self.get_parameter('move_sec').value)
        self.stop_sec = float(self.get_parameter('stop_sec').value)
        self.cmd_v_test = float(self.get_parameter('cmd_v_test').value)
        self.cmd_w_test = float(self.get_parameter('cmd_w_test').value)
        self.fall_tilt_deg = float(self.get_parameter('fall_tilt_deg').value)
        self.publish_hz = float(self.get_parameter('publish_hz').value)
        self.min_progress_m = float(self.get_parameter('min_progress_m').value)
        self.min_move_speed = float(self.get_parameter('min_move_speed').value)
        self.reward_pitch_rate_rms_w = float(self.get_parameter('reward_pitch_rate_rms_w').value)
        self.reward_torque_rate_w = float(self.get_parameter('reward_torque_rate_w').value)
        self.reset_services = list(self.get_parameter('reset_services').value)

        self.reset_mode = str(self.get_parameter('reset_mode').value)
        self.external_restart_cmd = str(self.get_parameter('external_restart_cmd').value)
        self.external_restart_timeout_sec = float(self.get_parameter('external_restart_timeout_sec').value)
        self.pause_services = list(self.get_parameter('pause_services').value)
        self.unpause_services = list(self.get_parameter('unpause_services').value)
        self.bridge_reset_services = list(self.get_parameter('bridge_reset_services').value)
        self.controller_reset_services = list(self.get_parameter('controller_reset_services').value)
        self.post_reset_settle_sec = float(self.get_parameter('post_reset_settle_sec').value)
        self.pose_reset_services = list(self.get_parameter('pose_reset_services').value)
        self.reset_manager_node = str(self.get_parameter('reset_manager_node').value)
        self.episode_initial_x = float(self.get_parameter('episode_initial_x').value)
        self.episode_initial_y = float(self.get_parameter('episode_initial_y').value)
        self.episode_initial_z = float(self.get_parameter('episode_initial_z').value)
        self.episode_initial_roll_deg = float(self.get_parameter('episode_initial_roll_deg').value)
        self.episode_initial_pitch_deg = float(self.get_parameter('episode_initial_pitch_deg').value)
        self.episode_initial_yaw_deg = float(self.get_parameter('episode_initial_yaw_deg').value)
        self.balance_only_cmd_v = float(self.get_parameter('balance_only_cmd_v').value)
        self.balance_only_cmd_w = float(self.get_parameter('balance_only_cmd_w').value)

        self.controller_node = str(self.get_parameter('controller_node').value)
        self.export_yaml = str(self.get_parameter('export_yaml').value)
        self.write_back_source_yaml = bool(self.get_parameter('write_back_source_yaml').value)
        self.source_yaml = str(self.get_parameter('source_yaml').value)
        self.episode_mode = str(self.get_parameter('episode_mode').value)
        self.tuning_mode = str(self.get_parameter('tuning_mode').value)

        random.seed(int(self.get_parameter('seed').value))

        self.x = 0.0
        self.v = 0.0
        self.yaw = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.max_tilt_deg = 0.0
        self.torque_l = 0.0
        self.torque_r = 0.0
        self.odom_ready = False
        self.imu_ready = False

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 20)
        self.create_subscription(Wrench, '/cmd_torque', self._torque_cb, 20)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 20)
        self.target_pub = self.create_publisher(PoseStamped, '/target_pose', 10)

        set_param_service = f'{self.controller_node}/set_parameters'
        self.param_client = self.create_client(SetParameters, set_param_service)
        self.pose_param_client = self.create_client(SetParameters, f'{self.reset_manager_node}/set_parameters')
        self.reset_client = None
        self.reset_service_name = ''
        self.pause_client = None
        self.pause_service_name = ''
        self.unpause_client = None
        self.unpause_service_name = ''
        self.bridge_reset_client = None
        self.bridge_reset_service_name = ''
        self.controller_reset_client = None
        self.controller_reset_service_name = ''
        self.pose_reset_client = None
        self.pose_reset_service_name = ''
        self.pose_param_client = None
        self._reset_unavailable_warned = False

        self.param_specs = self._build_param_specs()

    def _workspace_root(self) -> Path:
        return Path(__file__).resolve().parents[3]

    def _default_restart_cmd(self) -> str:
        script = self._workspace_root() / 'scripts' / 'reset_sim_fast.sh'
        return f'bash {shlex.quote(str(script))} --run-lqr true --target-sender false'

    @staticmethod
    def _float_list_expr(values: Sequence[float]) -> str:
        return '[' + ', '.join(f'{float(v):.8f}' for v in values) + ']'

    @staticmethod
    def _replace_line(text: str, key: str, value_expr: str) -> str:
        pattern = rf'^(\s*{re.escape(key)}:\s*).*$'
        repl = rf'\g<1>{value_expr}'
        return re.sub(pattern, repl, text, flags=re.MULTILINE)

    @staticmethod
    def _replace_section_line(text: str, section: str, key: str, value_expr: str) -> str:
        pattern = rf'(^\s*{re.escape(section)}:\s*\n)([\s\S]*?)(^\s*[A-Za-z_][A-Za-z0-9_]*:\s*\n|$)'
        match = re.search(pattern, text, flags=re.MULTILINE)
        if not match:
            return text
        block = match.group(2)
        block_new = RLLQRCEMTuner._replace_line(block, key, value_expr)
        return text[:match.start(2)] + block_new + text[match.end(2):]

    def _build_param_specs(self) -> Dict[str, Dict[str, object]]:
        return {
            'q_p': {'section': 'lqr', 'key': 'Q', 'index': 0, 'param': 'lqr.Q', 'type': 'array'},
            'q_v': {'section': 'lqr', 'key': 'Q', 'index': 1, 'param': 'lqr.Q', 'type': 'array'},
            'q_theta': {'section': 'lqr', 'key': 'Q', 'index': 2, 'param': 'lqr.Q', 'type': 'array'},
            'q_omega': {'section': 'lqr', 'key': 'Q', 'index': 3, 'param': 'lqr.Q', 'type': 'array'},
            'q_psi': {'section': 'lqr', 'key': 'Q', 'index': 4, 'param': 'lqr.Q', 'type': 'array'},
            'q_psidot': {'section': 'lqr', 'key': 'Q', 'index': 5, 'param': 'lqr.Q', 'type': 'array'},
            'r_torque': {'section': 'lqr', 'key': 'R', 'index': None, 'param': 'lqr.R', 'type': 'mirror_array'},
            'torque_rate': {
                'section': 'limits', 'key': 'torque_rate_max', 'param': 'limits.torque_rate_max', 'type': 'scalar'
            },
            'pitch_bias': {
                'section': 'target', 'key': 'pitch_bias', 'param': 'target.pitch_bias', 'type': 'scalar'
            },
            'velocity_target_slew_rate': {
                'section': 'control', 'key': 'velocity_target_slew_rate',
                'param': 'control.velocity_target_slew_rate', 'type': 'scalar'
            },
            'outer_velocity_to_accel_kp': {
                'section': 'control', 'key': 'outer_velocity_to_accel_kp',
                'param': 'control.outer_velocity_to_accel_kp', 'type': 'scalar'
            },
            'outer_velocity_to_accel_ki': {
                'section': 'control', 'key': 'outer_velocity_to_accel_ki',
                'param': 'control.outer_velocity_to_accel_ki', 'type': 'scalar'
            },
            'outer_accel_ref_max': {
                'section': 'control', 'key': 'outer_accel_ref_max',
                'param': 'control.outer_accel_ref_max', 'type': 'scalar'
            },
            'outer_accel_ref_slew_rate': {
                'section': 'control', 'key': 'outer_accel_ref_slew_rate',
                'param': 'control.outer_accel_ref_slew_rate', 'type': 'scalar'
            },
            'motion_pitch_from_velocity_gain': {
                'section': 'control', 'key': 'motion_pitch_from_velocity_gain',
                'param': 'control.motion_pitch_from_velocity_gain', 'type': 'scalar'
            },
            'motion_pitch_from_accel_gain': {
                'section': 'control', 'key': 'motion_pitch_from_accel_gain',
                'param': 'control.motion_pitch_from_accel_gain', 'type': 'scalar'
            },
            'motion_pitch_ref_max_deg': {
                'section': 'control', 'key': 'motion_pitch_ref_max_deg',
                'param': 'control.motion_pitch_ref_max_deg', 'type': 'scalar'
            },
            'creep_velocity_max': {
                'section': 'control', 'key': 'creep_velocity_max',
                'param': 'control.creep_velocity_max', 'type': 'scalar'
            },
            'creep_pitch_limit_deg': {
                'section': 'control', 'key': 'creep_pitch_limit_deg',
                'param': 'control.creep_pitch_limit_deg', 'type': 'scalar'
            },
            'normal_pitch_limit_deg': {
                'section': 'control', 'key': 'normal_pitch_limit_deg',
                'param': 'control.normal_pitch_limit_deg', 'type': 'scalar'
            },
            'balance_release_pitch_deg': {
                'section': 'control', 'key': 'balance_release_pitch_deg',
                'param': 'control.balance_release_pitch_deg', 'type': 'scalar'
            },
            'balance_release_pitch_rate': {
                'section': 'control', 'key': 'balance_release_pitch_rate',
                'param': 'control.balance_release_pitch_rate', 'type': 'scalar'
            },
            'stable_hold_sec': {
                'section': 'control', 'key': 'stable_hold_sec',
                'param': 'control.stable_hold_sec', 'type': 'scalar'
            },
            'creep_hold_sec': {
                'section': 'control', 'key': 'creep_hold_sec',
                'param': 'control.creep_hold_sec', 'type': 'scalar'
            },
            'cmd_vel_slew_rate': {
                'section': 'command', 'key': 'cmd_vel_slew_rate',
                'param': 'command.cmd_vel_slew_rate', 'type': 'scalar'
            },
            'velocity_reg_kp': {
                'section': 'velocity_regulator', 'key': 'kp',
                'param': 'velocity_regulator.kp', 'type': 'scalar'
            },
            'velocity_reg_ki': {
                'section': 'velocity_regulator', 'key': 'ki',
                'param': 'velocity_regulator.ki', 'type': 'scalar'
            },
            'velocity_reg_integral_limit': {
                'section': 'velocity_regulator', 'key': 'integral_limit',
                'param': 'velocity_regulator.integral_limit', 'type': 'scalar'
            },
            'velocity_reg_accel_limit': {
                'section': 'velocity_regulator', 'key': 'accel_limit',
                'param': 'velocity_regulator.accel_limit', 'type': 'scalar'
            },
            'accel_to_pitch_gain': {
                'section': 'lean_mapping', 'key': 'accel_to_pitch_gain',
                'param': 'lean_mapping.accel_to_pitch_gain', 'type': 'scalar'
            },
            'pitch_ref_max_deg': {
                'section': 'lean_mapping', 'key': 'pitch_ref_max_deg',
                'param': 'lean_mapping.pitch_ref_max_deg', 'type': 'scalar'
            },
            'pitch_ref_slew_rate': {
                'section': 'lean_mapping', 'key': 'pitch_ref_slew_rate',
                'param': 'lean_mapping.pitch_ref_slew_rate', 'type': 'scalar'
            },
            'recover_pitch_deg': {
                'section': 'supervisory', 'key': 'recover_pitch_deg',
                'param': 'supervisory.recover_pitch_deg', 'type': 'scalar'
            },
            'recover_pitch_rate': {
                'section': 'supervisory', 'key': 'recover_pitch_rate',
                'param': 'supervisory.recover_pitch_rate', 'type': 'scalar'
            },
            'recover_hold_sec': {
                'section': 'supervisory', 'key': 'recover_hold_sec',
                'param': 'supervisory.recover_hold_sec', 'type': 'scalar'
            },
            'lean_track_enter_pitch_deg': {
                'section': 'supervisory', 'key': 'lean_track_enter_pitch_deg',
                'param': 'supervisory.lean_track_enter_pitch_deg', 'type': 'scalar'
            },
            'lean_track_exit_pitch_deg': {
                'section': 'supervisory', 'key': 'lean_track_exit_pitch_deg',
                'param': 'supervisory.lean_track_exit_pitch_deg', 'type': 'scalar'
            },
        }

    def _build_param_arrays(self, params: Dict[str, float]) -> Dict[str, List[float]]:
        return {
            'lqr.Q': [
                params['q_p'], params['q_v'], params['q_theta'],
                params['q_omega'], params['q_psi'], params['q_psidot'],
            ],
            'lqr.R': [params['r_torque'], params['r_torque']],
        }

    def _find_source_yaml(self) -> str:
        if self.source_yaml and Path(self.source_yaml).exists():
            return self.source_yaml
        default_path = self._workspace_root() / 'src' / 'wheelchair_lqr_control' / 'config' / 'lqr_params.yaml'
        if default_path.exists():
            return str(default_path)
        return ''

    @staticmethod
    def _quat_to_euler(qx: float, qy: float, qz: float, qw: float) -> Tuple[float, float, float]:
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

    def _odom_cb(self, msg: Odometry):
        self.x = float(msg.pose.pose.position.x)
        self.v = float(msg.twist.twist.linear.x)
        _, _, self.yaw = self._quat_to_euler(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        self.odom_ready = True

    def _imu_cb(self, msg: Imu):
        self.roll, self.pitch, _ = self._quat_to_euler(
            msg.orientation.x,
            msg.orientation.y,
            msg.orientation.z,
            msg.orientation.w,
        )
        self.pitch_rate = float(msg.angular_velocity.y)
        tilt = math.degrees(max(abs(self.roll), abs(self.pitch)))
        self.max_tilt_deg = max(self.max_tilt_deg, tilt)
        self.imu_ready = True

    def _torque_cb(self, msg: Wrench):
        self.torque_l = float(msg.torque.x)
        self.torque_r = float(msg.torque.y)

    def _publish_cmd_vel(self, v: float, w: float):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_vel_pub.publish(msg)

    def _publish_zero_command(self):
        self._publish_cmd_vel(0.0, 0.0)

    def _publish_target(self, x: float, yaw: float):
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.position.x = float(x)
        msg.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.orientation.w = math.cos(yaw / 2.0)
        self.target_pub.publish(msg)

    def _spin_for(
        self,
        sec: float,
        cmd_v: float,
        cmd_w: float,
        publish_target: bool = False,
    ) -> Tuple[bool, float, List[float], List[float], List[float]]:
        dt = 1.0 / max(self.publish_hz, 1.0)
        end = self.get_clock().now().nanoseconds / 1e9 + sec
        speed_hist: List[float] = []
        pitch_rate_hist: List[float] = []
        torque_rate_hist: List[float] = []
        fallen = False
        survived = 0.0
        start = self.get_clock().now().nanoseconds / 1e9
        prev_torque_l = self.torque_l
        prev_torque_r = self.torque_r

        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9) < end:
            if self.episode_mode == 'target_pose' and publish_target:
                self._publish_target(cmd_v, cmd_w)
            else:
                self._publish_cmd_vel(cmd_v, cmd_w)
            rclpy.spin_once(self, timeout_sec=min(0.05, dt))
            speed_hist.append(abs(self.v))
            pitch_rate_hist.append(abs(math.degrees(self.pitch_rate)))
            dl = self.torque_l - prev_torque_l
            dr = self.torque_r - prev_torque_r
            torque_rate = (abs(dl) + abs(dr)) / max(dt, 1e-6)
            torque_rate_hist.append(torque_rate)
            prev_torque_l = self.torque_l
            prev_torque_r = self.torque_r
            survived = self.get_clock().now().nanoseconds / 1e9 - start
            if self.max_tilt_deg > self.fall_tilt_deg:
                fallen = True
                break
        return fallen, survived, speed_hist, pitch_rate_hist, torque_rate_hist

    def _wait_for_topics(self, timeout_sec: float = 12.0) -> bool:
        t0 = self.get_clock().now().nanoseconds / 1e9
        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9 - t0) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.odom_ready and self.imu_ready:
                return True
        return False

    def _wait_for_controller(self, timeout_sec: float = 15.0) -> bool:
        end = self.get_clock().now().nanoseconds / 1e9 + timeout_sec
        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9) < end:
            if self.param_client.wait_for_service(timeout_sec=0.5):
                return True
        return False

    def _resolve_service_client(
        self,
        attr_name: str,
        service_name_attr: str,
        candidates: Sequence[str],
        timeout_per_service: float = 0.35,
    ):
        client = getattr(self, attr_name)
        if client is not None:
            return client

        for srv in candidates:
            candidate = self.create_client(Empty, srv)
            if candidate.wait_for_service(timeout_sec=timeout_per_service):
                setattr(self, attr_name, candidate)
                setattr(self, service_name_attr, srv)
                self.get_logger().info(f'Using service: {srv}')
                return candidate
        return None

    def _call_empty_service(self, client, service_name: str, timeout_sec: float = 3.0) -> bool:
        if client is None:
            return False
        future = client.call_async(Empty.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if future.result() is None:
            self.get_logger().error(f'Service call failed: {service_name}')
            return False
        return True

    def _set_pose_reset_params(self) -> bool:
        if self.pose_param_client is None:
            self.get_logger().error('Pose reset parameter client unavailable')
            return False
        if not self.pose_param_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('episode_reset_manager param service unavailable')
            return False

        req = SetParameters.Request()
        req.parameters = [
            MsgParameter(
                name='initial_x',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_x),
            ),
            MsgParameter(
                name='initial_y',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_y),
            ),
            MsgParameter(
                name='initial_z',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_z),
            ),
            MsgParameter(
                name='initial_roll_deg',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_roll_deg),
            ),
            MsgParameter(
                name='initial_pitch_deg',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_pitch_deg),
            ),
            MsgParameter(
                name='initial_yaw_deg',
                value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=self.episode_initial_yaw_deg),
            ),
        ]
        future = self.pose_param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            return False
        return all(r.successful for r in result.results)

    def _set_lqr_params(self, p: Dict[str, float], keys: Optional[Sequence[str]] = None) -> bool:
        if not self.param_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('lqr_controller param service unavailable')
            return False

        active_keys = list(keys) if keys is not None else list(p.keys())
        array_values = self._build_param_arrays(p)
        sent_arrays = set()
        req = SetParameters.Request()
        req.parameters = []

        for key in active_keys:
            spec = self.param_specs[key]
            param_name = str(spec['param'])
            param_type = str(spec['type'])
            if param_type in ('array', 'mirror_array'):
                if param_name in sent_arrays:
                    continue
                req.parameters.append(
                    MsgParameter(
                        name=param_name,
                        value=ParameterValue(
                            type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                            double_array_value=array_values[param_name],
                        ),
                    )
                )
                sent_arrays.add(param_name)
            else:
                req.parameters.append(
                    MsgParameter(
                        name=param_name,
                        value=ParameterValue(
                            type=ParameterType.PARAMETER_DOUBLE,
                            double_value=float(p[key]),
                        ),
                    )
                )

        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            return False
        return all(r.successful for r in result.results)

    def _reset_sim_service(self) -> bool:
        if self.reset_client is None:
            self.reset_client = self._resolve_service_client(
                'reset_client', 'reset_service_name', self.reset_services, timeout_per_service=0.5
            )

        if self.reset_client is None:
            if not self._reset_unavailable_warned:
                self.get_logger().error('No reset service available: ' + ', '.join(self.reset_services))
                self._reset_unavailable_warned = True
            return False

        if not self._call_empty_service(self.reset_client, self.reset_service_name, timeout_sec=3.0):
            return False
        self.odom_ready = False
        self.imu_ready = False
        self.max_tilt_deg = 0.0
        self._publish_zero_command()
        return self._wait_for_topics(timeout_sec=8.0)

    def _reset_sim_in_process(self) -> bool:
        pause_client = self._resolve_service_client(
            'pause_client', 'pause_service_name', self.pause_services, timeout_per_service=0.4
        )
        unpause_client = self._resolve_service_client(
            'unpause_client', 'unpause_service_name', self.unpause_services, timeout_per_service=0.4
        )
        pose_reset_client = self._resolve_service_client(
            'pose_reset_client', 'pose_reset_service_name', self.pose_reset_services, timeout_per_service=0.4
        )
        bridge_reset_client = self._resolve_service_client(
            'bridge_reset_client', 'bridge_reset_service_name', self.bridge_reset_services, timeout_per_service=0.4
        )
        controller_reset_client = self._resolve_service_client(
            'controller_reset_client', 'controller_reset_service_name', self.controller_reset_services, timeout_per_service=0.4
        )
        reset_client = self._resolve_service_client(
            'reset_client', 'reset_service_name', self.reset_services, timeout_per_service=0.4
        )

        missing = []
        if pause_client is None:
            missing.append('pause_physics')
        if unpause_client is None:
            missing.append('unpause_physics')
        if pose_reset_client is None:
            missing.append('episode_reset_manager reset')
        if bridge_reset_client is None:
            missing.append('torque_bridge reset')
        if controller_reset_client is None:
            missing.append('lqr_controller reset')
        if reset_client is None:
            missing.append('gazebo reset_world/reset_simulation')
        if missing:
            self.get_logger().error('In-process reset unavailable: ' + ', '.join(missing))
            return False

        if not self._set_pose_reset_params():
            self.get_logger().error('Failed to apply episode pose reset parameters')
            return False

        self._publish_zero_command()
        if self.episode_mode == 'target_pose':
            self._publish_target(0.0, 0.0)
        rclpy.spin_once(self, timeout_sec=0.05)

        if not self._call_empty_service(pause_client, self.pause_service_name, timeout_sec=2.0):
            return False
        if not self._call_empty_service(reset_client, self.reset_service_name, timeout_sec=3.0):
            return False
        if not self._call_empty_service(pose_reset_client, self.pose_reset_service_name, timeout_sec=2.0):
            return False
        if not self._call_empty_service(bridge_reset_client, self.bridge_reset_service_name, timeout_sec=2.0):
            return False
        if not self._call_empty_service(controller_reset_client, self.controller_reset_service_name, timeout_sec=2.0):
            return False

        self.x = 0.0
        self.v = 0.0
        self.yaw = 0.0
        self.roll = 0.0
        self.pitch = 0.0
        self.pitch_rate = 0.0
        self.torque_l = 0.0
        self.torque_r = 0.0
        self.max_tilt_deg = 0.0
        self.odom_ready = False
        self.imu_ready = False
        self._publish_zero_command()
        if self.episode_mode == 'target_pose':
            self._publish_target(0.0, 0.0)

        if not self._call_empty_service(unpause_client, self.unpause_service_name, timeout_sec=2.0):
            return False

        settle_end = self.get_clock().now().nanoseconds / 1e9 + max(self.post_reset_settle_sec, 0.0)
        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9) < settle_end:
            self._publish_zero_command()
            if self.episode_mode == 'target_pose':
                self._publish_target(0.0, 0.0)
            rclpy.spin_once(self, timeout_sec=0.05)

        if not self._wait_for_topics(timeout_sec=8.0):
            self.get_logger().error('Topics did not recover after in-process reset')
            return False
        if not self._wait_for_controller(timeout_sec=6.0):
            self.get_logger().error('Controller parameter service unavailable after in-process reset')
            return False
        return True

    def _reset_sim_external_restart(self) -> bool:
        cmd = self.external_restart_cmd.strip() or self._default_restart_cmd()
        self.get_logger().info(f'Running external restart: {cmd}')
        try:
            result = subprocess.run(
                cmd,
                shell=True,
                check=False,
                timeout=self.external_restart_timeout_sec,
                cwd=str(self._workspace_root()),
                text=True,
                capture_output=True,
            )
        except subprocess.TimeoutExpired:
            self.get_logger().error('External restart timed out')
            return False

        if result.stdout:
            self.get_logger().info(result.stdout.strip())
        if result.returncode != 0:
            stderr = result.stderr.strip() if result.stderr else 'no stderr'
            self.get_logger().error(f'External restart failed: {stderr}')
            return False

        self.odom_ready = False
        self.imu_ready = False
        self.max_tilt_deg = 0.0
        if not self._wait_for_topics(timeout_sec=15.0):
            self.get_logger().error('Topics did not recover after external restart')
            return False
        if not self._wait_for_controller(timeout_sec=15.0):
            self.get_logger().error('Controller parameter service did not recover after external restart')
            return False
        return True

    def _reset_episode(self) -> bool:
        if self.reset_mode in ('in_process_reset', 'fast_service'):
            return self._reset_sim_in_process()
        if self.reset_mode == 'service':
            return self._reset_sim_service()
        if self.reset_mode == 'external_restart':
            return self._reset_sim_external_restart()
        self.get_logger().error(f'Unknown reset_mode: {self.reset_mode}')
        return False

    def _sample_candidate(
        self,
        mean: Dict[str, float],
        std: Dict[str, float],
        active_keys: Sequence[str],
    ) -> Dict[str, float]:
        candidate = dict(mean)
        for key in active_keys:
            candidate[key] = random.gauss(mean[key], std[key])

        candidate['q_p'] = clamp(candidate['q_p'], 10.0, 200.0)
        candidate['q_v'] = clamp(candidate['q_v'], 10.0, 200.0)
        candidate['q_theta'] = clamp(candidate['q_theta'], 8e4, 6e5)
        candidate['q_omega'] = clamp(candidate['q_omega'], 5e3, 6e4)
        candidate['q_psi'] = clamp(candidate['q_psi'], 20.0, 2000.0)
        candidate['q_psidot'] = clamp(candidate['q_psidot'], 20.0, 1200.0)
        candidate['r_torque'] = clamp(candidate['r_torque'], 1.0, 20.0)
        candidate['torque_rate'] = clamp(candidate['torque_rate'], 30.0, 300.0)
        candidate['pitch_bias'] = clamp(candidate['pitch_bias'], -0.02, 0.02)

        candidate['velocity_target_slew_rate'] = clamp(candidate['velocity_target_slew_rate'], 0.02, 0.30)
        candidate['outer_velocity_to_accel_kp'] = clamp(candidate['outer_velocity_to_accel_kp'], 0.1, 3.0)
        candidate['outer_velocity_to_accel_ki'] = clamp(candidate['outer_velocity_to_accel_ki'], 0.0, 0.8)
        candidate['outer_accel_ref_max'] = clamp(candidate['outer_accel_ref_max'], 0.01, 0.25)
        candidate['outer_accel_ref_slew_rate'] = clamp(candidate['outer_accel_ref_slew_rate'], 0.02, 0.80)
        candidate['motion_pitch_from_velocity_gain'] = clamp(candidate['motion_pitch_from_velocity_gain'], 0.0, 0.05)
        candidate['motion_pitch_from_accel_gain'] = clamp(candidate['motion_pitch_from_accel_gain'], 0.0, 0.08)
        candidate['motion_pitch_ref_max_deg'] = clamp(candidate['motion_pitch_ref_max_deg'], 0.10, 1.20)
        candidate['creep_velocity_max'] = clamp(candidate['creep_velocity_max'], 0.002, 0.03)
        candidate['creep_pitch_limit_deg'] = clamp(candidate['creep_pitch_limit_deg'], 0.10, 0.80)
        candidate['normal_pitch_limit_deg'] = clamp(candidate['normal_pitch_limit_deg'], 0.25, 1.50)
        candidate['balance_release_pitch_deg'] = clamp(candidate['balance_release_pitch_deg'], 0.4, 2.0)
        candidate['balance_release_pitch_rate'] = clamp(candidate['balance_release_pitch_rate'], 0.05, 0.8)
        candidate['stable_hold_sec'] = clamp(candidate['stable_hold_sec'], 0.4, 3.0)
        candidate['creep_hold_sec'] = clamp(candidate['creep_hold_sec'], 0.4, 3.0)
        candidate['cmd_vel_slew_rate'] = clamp(candidate['cmd_vel_slew_rate'], 0.005, 0.12)
        candidate['velocity_reg_kp'] = clamp(candidate['velocity_reg_kp'], 0.05, 2.0)
        candidate['velocity_reg_ki'] = clamp(candidate['velocity_reg_ki'], 0.0, 0.4)
        candidate['velocity_reg_integral_limit'] = clamp(candidate['velocity_reg_integral_limit'], 0.02, 0.30)
        candidate['velocity_reg_accel_limit'] = clamp(candidate['velocity_reg_accel_limit'], 0.01, 0.20)
        candidate['accel_to_pitch_gain'] = clamp(candidate['accel_to_pitch_gain'], 0.0, 0.20)
        candidate['pitch_ref_max_deg'] = clamp(candidate['pitch_ref_max_deg'], 0.10, 1.50)
        candidate['pitch_ref_slew_rate'] = clamp(candidate['pitch_ref_slew_rate'], 0.05, 1.5)
        candidate['recover_pitch_deg'] = clamp(candidate['recover_pitch_deg'], 0.8, 4.0)
        candidate['recover_pitch_rate'] = clamp(candidate['recover_pitch_rate'], 0.1, 1.2)
        candidate['recover_hold_sec'] = clamp(candidate['recover_hold_sec'], 0.3, 2.0)
        candidate['lean_track_enter_pitch_deg'] = clamp(candidate['lean_track_enter_pitch_deg'], 0.03, 0.40)
        candidate['lean_track_exit_pitch_deg'] = clamp(candidate['lean_track_exit_pitch_deg'], 0.02, 0.20)
        return candidate

    @staticmethod
    def _shrink_std(std: Dict[str, float], factor: float, floor: Dict[str, float]) -> Dict[str, float]:
        out = {}
        for k, v in std.items():
            out[k] = max(v * factor, floor.get(k, 1e-6))
        return out

    def _write_back_yaml(self, params: Dict[str, float], keys: Optional[Sequence[str]] = None) -> bool:
        source_yaml = self._find_source_yaml()
        if not source_yaml:
            self.get_logger().error('Cannot find source lqr_params.yaml for write-back.')
            return False

        path = Path(source_yaml)
        text = path.read_text(encoding='utf-8')
        active_keys = list(keys) if keys is not None else list(params.keys())
        arrays = self._build_param_arrays(params)
        updated_array_params = set()

        for key in active_keys:
            spec = self.param_specs[key]
            section = str(spec['section'])
            yaml_key = str(spec['key'])
            param_type = str(spec['type'])

            if param_type in ('array', 'mirror_array'):
                param_name = str(spec['param'])
                if param_name in updated_array_params:
                    continue
                value_expr = self._float_list_expr(arrays[param_name])
                text = self._replace_section_line(text, section, yaml_key, value_expr)
                updated_array_params.add(param_name)
            else:
                text = self._replace_section_line(text, section, yaml_key, f'{float(params[key]):.8f}')

        path.write_text(text, encoding='utf-8')
        self.get_logger().info(f'Best parameters wrote back to source yaml: {source_yaml}')
        return True

    def _export_best_yaml(self, params: Dict[str, float], reward: float, keys: Optional[Sequence[str]] = None):
        active_keys = list(keys) if keys is not None else list(params.keys())
        arrays = self._build_param_arrays(params)
        sections: Dict[str, List[str]] = {}
        seen_arrays = set()

        for key in active_keys:
            spec = self.param_specs[key]
            section = str(spec['section'])
            yaml_key = str(spec['key'])
            param_type = str(spec['type'])
            if section not in sections:
                sections[section] = []

            if param_type in ('array', 'mirror_array'):
                param_name = str(spec['param'])
                if param_name in seen_arrays:
                    continue
                value_expr = self._float_list_expr(arrays[param_name])
                sections[section].append(f'    {yaml_key}: {value_expr}')
                seen_arrays.add(param_name)
            else:
                sections[section].append(f'    {yaml_key}: {float(params[key]):.8f}')

        lines = [ROS2_YAML_HEADER.rstrip('\n')]
        for section in ('lqr', 'limits', 'target', 'control', 'command', 'velocity_regulator', 'lean_mapping', 'supervisory'):
            if section in sections and sections[section]:
                lines.append(f'    {section}:')
                lines.extend(sections[section])
        lines.append('meta:')
        lines.append(f'  reward: {reward:.8f}')

        out = Path(self.export_yaml)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text('\n'.join(lines) + '\n', encoding='utf-8')
        self.get_logger().info(f'Best parameters exported to: {self.export_yaml}')

    def _evaluate(self, params: Dict[str, float], phase: str, active_keys: Sequence[str]) -> EpisodeStats:
        if not self._reset_episode():
            return EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, 99.0, -1e9)
        if not self._set_lqr_params(params, keys=active_keys):
            return EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, 99.0, -1e9)

        self.max_tilt_deg = 0.0
        self._publish_zero_command()
        if self.episode_mode == 'target_pose':
            self._publish_target(0.0, 0.0)

        self._spin_for(self.settle_sec, 0.0, 0.0)

        start_x = self.x
        if phase == 'balance':
            fallen_move, t_move, move_speed_hist, move_pitch_rate_hist, move_torque_rate_hist = self._spin_for(
                self.balance_run_sec,
                self.balance_only_cmd_v,
                self.balance_only_cmd_w,
            )
            fallen = fallen_move
            t_total = t_move
            progress_x = self.x - start_x
            move_avg = sum(move_speed_hist) / max(1, len(move_speed_hist))
            move_pitch_rate_rms = math.sqrt(
                sum(v * v for v in move_pitch_rate_hist) / max(1, len(move_pitch_rate_hist))
            )
            torque_rate_mean = sum(move_torque_rate_hist) / max(1, len(move_torque_rate_hist))
            final_speed = abs(self.v)
            stop_avg = final_speed
            stop_pitch_rate_rms = abs(math.degrees(self.pitch_rate))
            final_pitch_deg = abs(math.degrees(self.pitch))
            remain = max(self.balance_run_sec - t_total, 0.0)

            reward = 0.0
            reward += 14.0 * t_total
            reward -= 2.4 * self.max_tilt_deg
            reward -= 2.5 * final_pitch_deg
            reward -= 20.0 * abs(progress_x)
            reward -= 25.0 * move_avg
            reward -= self.reward_pitch_rate_rms_w * move_pitch_rate_rms
            reward -= self.reward_torque_rate_w * torque_rate_mean
            if fallen:
                reward -= 260.0 + 25.0 * remain
            else:
                reward += 120.0
        else:
            fallen_move, t_move, move_speed_hist, move_pitch_rate_hist, move_torque_rate_hist = self._spin_for(
                self.move_sec,
                self.cmd_v_test,
                self.cmd_w_test,
            )
            fallen = fallen_move
            t_total = t_move
            progress_x = self.x - start_x
            move_avg = sum(move_speed_hist) / max(1, len(move_speed_hist))
            move_pitch_rate_rms = math.sqrt(
                sum(v * v for v in move_pitch_rate_hist) / max(1, len(move_pitch_rate_hist))
            )
            torque_rate_samples = list(move_torque_rate_hist)
            stop_avg = abs(self.v)
            stop_pitch_rate_rms = abs(math.degrees(self.pitch_rate))

            if not fallen:
                fallen_stop, t_stop, stop_speed_hist, stop_pitch_rate_hist, stop_torque_rate_hist = self._spin_for(
                    self.stop_sec, 0.0, 0.0
                )
                fallen = fallen or fallen_stop
                t_total += t_stop
                if stop_speed_hist:
                    tail = stop_speed_hist[max(0, len(stop_speed_hist) - int(self.publish_hz)):]
                    stop_avg = sum(tail) / max(1, len(tail))
                if stop_pitch_rate_hist:
                    stop_pitch_rate_rms = math.sqrt(
                        sum(v * v for v in stop_pitch_rate_hist) / max(1, len(stop_pitch_rate_hist))
                    )
                torque_rate_samples.extend(stop_torque_rate_hist)

            torque_rate_mean = sum(torque_rate_samples) / max(1, len(torque_rate_samples))
            final_speed = abs(self.v)
            final_pitch_deg = abs(math.degrees(self.pitch))
            remain = max(self.move_sec + self.stop_sec - t_total, 0.0)

            reward = 0.0
            reward += 8.0 * t_total
            reward += 90.0 * max(progress_x, 0.0)
            reward += 40.0 * move_avg
            reward -= 2.2 * self.max_tilt_deg
            reward -= 180.0 * final_speed
            reward -= 110.0 * stop_avg
            reward -= 1.8 * final_pitch_deg
            reward -= self.reward_pitch_rate_rms_w * (0.8 * move_pitch_rate_rms + 1.4 * stop_pitch_rate_rms)
            reward -= self.reward_torque_rate_w * torque_rate_mean
            if progress_x < self.min_progress_m:
                reward -= 260.0 * (self.min_progress_m - progress_x)
            if move_avg < self.min_move_speed:
                reward -= 220.0 * (self.min_move_speed - move_avg)
            if fallen:
                reward -= 320.0 + 35.0 * remain
            else:
                reward += 100.0

        return EpisodeStats(
            fallen=fallen,
            survived_sec=t_total,
            progress_x=progress_x,
            move_avg_speed=move_avg,
            move_pitch_rate_rms=move_pitch_rate_rms,
            stop_pitch_rate_rms=stop_pitch_rate_rms,
            torque_rate_mean=torque_rate_mean,
            final_speed=final_speed,
            stop_avg_speed=stop_avg,
            max_tilt_deg=self.max_tilt_deg,
            final_pitch_deg=final_pitch_deg,
            reward=reward,
        )

    def _run_cem_phase(
        self,
        phase: str,
        iterations: int,
        mean: Dict[str, float],
        std: Dict[str, float],
        active_keys: Sequence[str],
    ) -> Tuple[Dict[str, float], Dict[str, float], Dict[str, float], float, EpisodeStats]:
        phase_mean = dict(mean)
        phase_std = dict(std)
        best_params = dict(mean)
        best_reward = -1e18
        best_stats = EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, 99.0, -1e18)

        for it in range(iterations):
            scored: List[Tuple[float, Dict[str, float], EpisodeStats]] = []
            self.get_logger().info(f'=== {phase.upper()} iter {it + 1}/{iterations} ===')

            for i in range(self.population):
                cand = self._sample_candidate(phase_mean, phase_std, active_keys)
                st = self._evaluate(cand, phase, active_keys)
                scored.append((st.reward, cand, st))
                self.get_logger().info(
                    f'[{i + 1}/{self.population}] reward={st.reward:.2f} fallen={st.fallen} '
                    f'survive={st.survived_sec:.2f}s x={st.progress_x:.4f} '
                    f'v_move={st.move_avg_speed:.4f} v_end={st.final_speed:.4f} '
                    f'v_stop={st.stop_avg_speed:.4f} pr_move={st.move_pitch_rate_rms:.2f} '
                    f'pr_stop={st.stop_pitch_rate_rms:.2f} tr_mean={st.torque_rate_mean:.2f} '
                    f'tilt_max={st.max_tilt_deg:.2f}deg pitch_end={st.final_pitch_deg:.2f}deg'
                )

            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[:self.elites]
            if elites[0][0] > best_reward:
                best_reward = elites[0][0]
                best_params = dict(elites[0][1])
                best_stats = elites[0][2]

            for k in active_keys:
                vals = [e[1][k] for e in elites]
                m = sum(vals) / len(vals)
                var = sum((v - m) ** 2 for v in vals) / len(vals)
                phase_mean[k] = m
                phase_std[k] = max(math.sqrt(var), 1e-6)

            self.get_logger().info(
                f'{phase} iter best={elites[0][0]:.2f}, {phase} global best={best_reward:.2f}'
            )

        return phase_mean, phase_std, best_params, best_reward, best_stats

    def run(self):
        self.get_logger().info('Waiting for /odom and /imu/data ...')
        if not self._wait_for_topics(timeout_sec=10.0):
            self.get_logger().error('Timeout waiting /odom or /imu/data')
            return
        if not self._wait_for_controller(timeout_sec=10.0):
            self.get_logger().error('Timeout waiting lqr_controller parameter service')
            return

        mean = {
            'q_p': 20.0,
            'q_v': 40.0,
            'q_theta': 420000.0,
            'q_omega': 26000.0,
            'q_psi': 100.0,
            'q_psidot': 80.0,
            'r_torque': 6.0,
            'torque_rate': 250.0,
            'pitch_bias': 0.0,
            'velocity_target_slew_rate': 0.08,
            'outer_velocity_to_accel_kp': 1.0,
            'outer_velocity_to_accel_ki': 0.0,
            'outer_accel_ref_max': 0.05,
            'outer_accel_ref_slew_rate': 0.15,
            'motion_pitch_from_velocity_gain': 0.008,
            'motion_pitch_from_accel_gain': 0.01,
            'motion_pitch_ref_max_deg': 0.35,
            'creep_velocity_max': 0.008,
            'creep_pitch_limit_deg': 0.25,
            'normal_pitch_limit_deg': 0.60,
            'balance_release_pitch_deg': 1.0,
            'balance_release_pitch_rate': 0.25,
            'stable_hold_sec': 1.20,
            'creep_hold_sec': 1.80,
            'cmd_vel_slew_rate': 0.02,
            'velocity_reg_kp': 0.8,
            'velocity_reg_ki': 0.0,
            'velocity_reg_integral_limit': 0.10,
            'velocity_reg_accel_limit': 0.05,
            'accel_to_pitch_gain': 0.05,
            'pitch_ref_max_deg': 0.35,
            'pitch_ref_slew_rate': 0.25,
            'recover_pitch_deg': 2.5,
            'recover_pitch_rate': 0.45,
            'recover_hold_sec': 1.0,
            'lean_track_enter_pitch_deg': 0.12,
            'lean_track_exit_pitch_deg': 0.06,
        }
        std = {
            'q_p': 8.0,
            'q_v': 10.0,
            'q_theta': 40000.0,
            'q_omega': 3000.0,
            'q_psi': 20.0,
            'q_psidot': 20.0,
            'r_torque': 1.5,
            'torque_rate': 35.0,
            'pitch_bias': 0.003,
            'velocity_target_slew_rate': 0.025,
            'outer_velocity_to_accel_kp': 0.25,
            'outer_velocity_to_accel_ki': 0.03,
            'outer_accel_ref_max': 0.015,
            'outer_accel_ref_slew_rate': 0.05,
            'motion_pitch_from_velocity_gain': 0.003,
            'motion_pitch_from_accel_gain': 0.004,
            'motion_pitch_ref_max_deg': 0.08,
            'creep_velocity_max': 0.002,
            'creep_pitch_limit_deg': 0.05,
            'normal_pitch_limit_deg': 0.10,
            'balance_release_pitch_deg': 0.15,
            'balance_release_pitch_rate': 0.05,
            'stable_hold_sec': 0.20,
            'creep_hold_sec': 0.20,
            'cmd_vel_slew_rate': 0.005,
            'velocity_reg_kp': 0.15,
            'velocity_reg_ki': 0.02,
            'velocity_reg_integral_limit': 0.03,
            'velocity_reg_accel_limit': 0.01,
            'accel_to_pitch_gain': 0.015,
            'pitch_ref_max_deg': 0.08,
            'pitch_ref_slew_rate': 0.05,
            'recover_pitch_deg': 0.20,
            'recover_pitch_rate': 0.08,
            'recover_hold_sec': 0.15,
            'lean_track_enter_pitch_deg': 0.02,
            'lean_track_exit_pitch_deg': 0.01,
        }

        balance_keys = [
            'q_p', 'q_v', 'q_theta', 'q_omega', 'q_psi', 'q_psidot',
            'r_torque', 'torque_rate', 'pitch_bias',
            'recover_pitch_deg', 'recover_pitch_rate', 'recover_hold_sec',
        ]
        motion_keys = [
            'velocity_target_slew_rate',
            'outer_velocity_to_accel_kp',
            'outer_velocity_to_accel_ki',
            'outer_accel_ref_max',
            'outer_accel_ref_slew_rate',
            'motion_pitch_from_velocity_gain',
            'motion_pitch_from_accel_gain',
            'motion_pitch_ref_max_deg',
            'creep_velocity_max',
            'creep_pitch_limit_deg',
            'normal_pitch_limit_deg',
            'balance_release_pitch_deg',
            'balance_release_pitch_rate',
            'stable_hold_sec',
            'creep_hold_sec',
            'cmd_vel_slew_rate',
            'velocity_reg_kp',
            'velocity_reg_ki',
            'velocity_reg_integral_limit',
            'velocity_reg_accel_limit',
            'accel_to_pitch_gain',
            'pitch_ref_max_deg',
            'pitch_ref_slew_rate',
            'lean_track_enter_pitch_deg',
            'lean_track_exit_pitch_deg',
        ]

        if self.tuning_mode == 'balance_only':
            self.get_logger().info(
                'Running balance-only tuning with controlled initial pose: '
                f'pitch={self.episode_initial_pitch_deg:.2f}deg, '
                f'cmd_v={self.balance_only_cmd_v:.3f}, cmd_w={self.balance_only_cmd_w:.3f}'
            )
        elif self.two_stage:
            self.get_logger().info('=== Stage 1: balance-first tuning ===')
            mean, std, balance_best_params, balance_best_reward, balance_best_stats = self._run_cem_phase(
                phase='balance',
                iterations=self.balance_iterations,
                mean=mean,
                std=std,
                active_keys=balance_keys,
            )
            self.get_logger().info(
                f'Balance stage best reward={balance_best_reward:.2f}. '
                'Refining around stable region for motion stage.'
            )
            std = self._shrink_std(
                std,
                factor=0.45,
                floor={
                    'q_p': 2.0,
                    'q_v': 2.0,
                    'q_theta': 5000.0,
                    'q_omega': 500.0,
                    'q_psi': 5.0,
                    'q_psidot': 5.0,
                    'r_torque': 0.2,
                    'torque_rate': 5.0,
                    'pitch_bias': 0.0005,
                    'velocity_target_slew_rate': 0.005,
                    'outer_velocity_to_accel_kp': 0.03,
                    'outer_velocity_to_accel_ki': 0.005,
                    'outer_accel_ref_max': 0.003,
                    'outer_accel_ref_slew_rate': 0.01,
                    'motion_pitch_from_velocity_gain': 0.0005,
                    'motion_pitch_from_accel_gain': 0.0005,
                    'motion_pitch_ref_max_deg': 0.02,
                    'creep_velocity_max': 0.0005,
                    'creep_pitch_limit_deg': 0.01,
                    'normal_pitch_limit_deg': 0.02,
                    'balance_release_pitch_deg': 0.03,
                    'balance_release_pitch_rate': 0.01,
                    'stable_hold_sec': 0.05,
                    'creep_hold_sec': 0.05,
                    'cmd_vel_slew_rate': 0.001,
                    'velocity_reg_kp': 0.03,
                    'velocity_reg_ki': 0.003,
                    'velocity_reg_integral_limit': 0.005,
                    'velocity_reg_accel_limit': 0.003,
                    'accel_to_pitch_gain': 0.003,
                    'pitch_ref_max_deg': 0.02,
                    'pitch_ref_slew_rate': 0.01,
                    'recover_pitch_deg': 0.05,
                    'recover_pitch_rate': 0.02,
                    'recover_hold_sec': 0.03,
                    'lean_track_enter_pitch_deg': 0.005,
                    'lean_track_exit_pitch_deg': 0.003,
                },
            )
            mean = dict(balance_best_params)
            self.get_logger().info('=== Stage 2: move-and-stop tuning ===')
            _, _, motion_best_params, motion_best_reward, motion_best_stats = self._run_cem_phase(
                phase='motion',
                iterations=self.motion_iterations,
                mean=mean,
                std=std,
                active_keys=motion_keys,
            )
            if motion_best_stats.fallen and not balance_best_stats.fallen:
                self.get_logger().warn(
                    'Motion stage best candidate still falls; keeping balance-stage best parameters.'
                )
                best_params = balance_best_params
                best_reward = balance_best_reward
                best_keys = balance_keys
            else:
                best_params = motion_best_params
                best_reward = motion_best_reward
                best_keys = list(dict.fromkeys(balance_keys + motion_keys))
        else:
            best_keys = balance_keys if self.tuning_mode == 'balance_only' else list(dict.fromkeys(balance_keys + motion_keys))
            phase_name = 'balance' if self.tuning_mode == 'balance_only' else 'motion'
            iterations = self.balance_iterations if self.tuning_mode == 'balance_only' else self.iterations
            _, _, best_params, best_reward, _ = self._run_cem_phase(
                phase=phase_name,
                iterations=iterations,
                mean=mean,
                std=std,
                active_keys=best_keys,
            )

        self.get_logger().info('=== Tuning finished ===')
        self.get_logger().info(f'Best reward: {best_reward:.2f}')
        for k, v in best_params.items():
            self.get_logger().info(f'{k}: {v}')

        ok = self._set_lqr_params(best_params, keys=best_keys)
        if ok:
            self.get_logger().info('Best parameters applied to /lqr_controller.')
        else:
            self.get_logger().error('Failed to apply best parameters.')

        self._export_best_yaml(best_params, best_reward, keys=best_keys)
        if self.write_back_source_yaml:
            self._write_back_yaml(best_params, keys=best_keys)



def main(args=None):
    rclpy.init(args=args)
    node = RLLQRCEMTuner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
