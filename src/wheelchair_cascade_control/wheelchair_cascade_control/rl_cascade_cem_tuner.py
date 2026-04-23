#!/usr/bin/env python3
"""
RL tuner for cascade controller parameters using CEM (Cross-Entropy Method).

This tuner is designed for velocity command behavior:
1) keep balance,
2) move with a small cmd_vel,
3) stop quickly after cmd_vel returns to zero.
"""

import math
import random
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import rclpy
from geometry_msgs.msg import Twist, Wrench
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter as MsgParameter
from rcl_interfaces.msg import ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_srvs.srv import Empty


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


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
    reward: float


class RLCascadeCEMTuner(Node):
    def __init__(self):
        super().__init__('rl_cascade_cem_tuner')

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
        self.declare_parameter('cmd_v_test', 0.06)
        self.declare_parameter('cmd_w_test', 0.0)
        self.declare_parameter('fall_tilt_deg', 35.0)
        self.declare_parameter('publish_hz', 40.0)
        self.declare_parameter('min_progress_m', 0.05)
        self.declare_parameter('min_move_speed', 0.03)
        self.declare_parameter('reward_pitch_rate_rms_w', 20.0)
        self.declare_parameter('reward_torque_rate_w', 0.02)
        self.declare_parameter(
            'reset_services',
            ['/gazebo/reset_world', '/reset_world', '/gazebo/reset_simulation', '/reset_simulation'],
        )

        # IO
        self.declare_parameter('controller_node', '/cascade_controller')
        self.declare_parameter('export_yaml', '/tmp/rl_cascade_best_params.yaml')
        self.declare_parameter('write_back_source_yaml', True)
        self.declare_parameter('source_yaml', '')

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

        self.controller_node = str(self.get_parameter('controller_node').value)
        self.export_yaml = str(self.get_parameter('export_yaml').value)
        self.write_back_source_yaml = bool(self.get_parameter('write_back_source_yaml').value)
        self.source_yaml = str(self.get_parameter('source_yaml').value)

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

        set_param_service = f'{self.controller_node}/set_parameters'
        self.param_client = self.create_client(SetParameters, set_param_service)
        self.reset_client = None
        self.reset_service_name = ''
        self._reset_unavailable_warned = False

    def _odom_cb(self, msg: Odometry):
        self.x = float(msg.pose.pose.position.x)
        self.v = float(msg.twist.twist.linear.x)
        _, _, self.yaw = quat_to_euler(
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        self.odom_ready = True

    def _imu_cb(self, msg: Imu):
        self.roll, self.pitch, _ = quat_to_euler(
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

    def _spin_for(
        self,
        sec: float,
        cmd_v: float,
        cmd_w: float,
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

    def _find_source_yaml(self) -> str:
        if self.source_yaml and Path(self.source_yaml).exists():
            return self.source_yaml
        default_path = Path('/home/hzh/wheelchair_simulation/src/wheelchair_cascade_control/config/cascade_params.yaml')
        if default_path.exists():
            return str(default_path)
        here = Path(__file__).resolve()
        for parent in [here] + list(here.parents):
            cand = parent / 'src' / 'wheelchair_cascade_control' / 'config' / 'cascade_params.yaml'
            if cand.exists():
                return str(cand)
        return ''

    @staticmethod
    def _replace_line(text: str, key: str, value_expr: str) -> str:
        pattern = rf'^(\s*{re.escape(key)}:\s*).*$'
        repl = rf'\g<1>{value_expr}'
        return re.sub(pattern, repl, text, flags=re.MULTILINE)

    @staticmethod
    def _replace_section_line(text: str, section: str, key: str, value_expr: str) -> str:
        pattern = rf'(^\s*{re.escape(section)}:\s*\n)([\s\S]*?)(^\s*[A-Za-z_][A-Za-z0-9_]*:\s*\n|$)'
        m = re.search(pattern, text, flags=re.MULTILINE)
        if not m:
            return text
        block = m.group(2)
        block_new = RLCascadeCEMTuner._replace_line(block, key, value_expr)
        return text[:m.start(2)] + block_new + text[m.end(2):]

    def _write_back_yaml(self, params: Dict[str, float]) -> bool:
        source_yaml = self._find_source_yaml()
        if not source_yaml:
            self.get_logger().error('Cannot find source cascade_params.yaml for write-back.')
            return False

        path = Path(source_yaml)
        text = path.read_text(encoding='utf-8')

        replacements = [
            ('limits', 'cmd_vel_linear_max', f"{params['cmd_vel_linear_max']:.8f}"),
            ('limits', 'pitch_ref_max_deg', f"{params['pitch_ref_max_deg']:.8f}"),
            ('velocity_loop', 'kp', f"{params['v_kp']:.8f}"),
            ('velocity_loop', 'ki', f"{params['v_ki']:.8f}"),
            ('velocity_loop', 'v_ref_slew', f"{params['v_ref_slew']:.8f}"),
            ('velocity_loop', 'accel_ref_slew', f"{params['accel_slew']:.8f}"),
            ('velocity_loop', 'pitch_ff_accel', f"{params['pitch_ff_accel']:.8f}"),
            ('balance_loop', 'kp_pitch', f"{params['theta_kp']:.8f}"),
            ('balance_loop', 'kd_pitch', f"{params['theta_kd']:.8f}"),
            ('balance_loop', 'ki_pitch', f"{params['theta_ki']:.8f}"),
            ('balance_loop', 'int_leak', f"{params['int_leak']:.8f}"),
            ('balance_loop', 'kp_velocity_damp', f"{params['vel_damp']:.8f}"),
            ('target', 'pitch_bias', f"{params['pitch_bias']:.8f}"),
        ]
        for section, key, value_expr in replacements:
            text = self._replace_section_line(text, section, key, value_expr)

        path.write_text(text, encoding='utf-8')
        self.get_logger().info(f'Best parameters wrote back to source yaml: {source_yaml}')
        return True

    def _export_best_yaml(self, params: Dict[str, float], reward: float):
        out = Path(self.export_yaml)
        out.parent.mkdir(parents=True, exist_ok=True)
        content = (
            "/**:\n"
            "  ros__parameters:\n"
            "    limits:\n"
            f"      cmd_vel_linear_max: {params['cmd_vel_linear_max']:.8f}\n"
            f"      pitch_ref_max_deg: {params['pitch_ref_max_deg']:.8f}\n"
            "    target:\n"
            f"      pitch_bias: {params['pitch_bias']:.8f}\n"
            "    velocity_loop:\n"
            f"      kp: {params['v_kp']:.8f}\n"
            f"      ki: {params['v_ki']:.8f}\n"
            f"      v_ref_slew: {params['v_ref_slew']:.8f}\n"
            f"      accel_ref_slew: {params['accel_slew']:.8f}\n"
            f"      pitch_ff_accel: {params['pitch_ff_accel']:.8f}\n"
            "    balance_loop:\n"
            f"      kp_pitch: {params['theta_kp']:.8f}\n"
            f"      kd_pitch: {params['theta_kd']:.8f}\n"
            f"      ki_pitch: {params['theta_ki']:.8f}\n"
            f"      int_leak: {params['int_leak']:.8f}\n"
            f"      kp_velocity_damp: {params['vel_damp']:.8f}\n"
            "meta:\n"
            f"  reward: {reward:.8f}\n"
        )
        out.write_text(content, encoding='utf-8')
        self.get_logger().info(f'Best parameters exported to: {self.export_yaml}')

    def _set_cascade_params(self, p: Dict[str, float]) -> bool:
        if not self.param_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('cascade_controller param service unavailable')
            return False

        req = SetParameters.Request()
        req.parameters = [
            MsgParameter(
                name='limits.cmd_vel_linear_max',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['cmd_vel_linear_max'],
                ),
            ),
            MsgParameter(
                name='limits.pitch_ref_max_deg',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['pitch_ref_max_deg'],
                ),
            ),
            MsgParameter(
                name='target.pitch_bias',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['pitch_bias'],
                ),
            ),
            MsgParameter(
                name='velocity_loop.kp',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['v_kp'],
                ),
            ),
            MsgParameter(
                name='velocity_loop.ki',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['v_ki'],
                ),
            ),
            MsgParameter(
                name='velocity_loop.v_ref_slew',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['v_ref_slew'],
                ),
            ),
            MsgParameter(
                name='velocity_loop.accel_ref_slew',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['accel_slew'],
                ),
            ),
            MsgParameter(
                name='velocity_loop.pitch_ff_accel',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['pitch_ff_accel'],
                ),
            ),
            MsgParameter(
                name='balance_loop.kp_pitch',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['theta_kp'],
                ),
            ),
            MsgParameter(
                name='balance_loop.kd_pitch',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['theta_kd'],
                ),
            ),
            MsgParameter(
                name='balance_loop.ki_pitch',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['theta_ki'],
                ),
            ),
            MsgParameter(
                name='balance_loop.int_leak',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['int_leak'],
                ),
            ),
            MsgParameter(
                name='balance_loop.kp_velocity_damp',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['vel_damp'],
                ),
            ),
        ]
        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            return False
        return all(r.successful for r in result.results)

    def _reset_sim(self) -> bool:
        if self.reset_client is None:
            for srv in self.reset_services:
                client = self.create_client(Empty, srv)
                if client.wait_for_service(timeout_sec=0.5):
                    self.reset_client = client
                    self.reset_service_name = srv
                    self.get_logger().info(f'Using reset service: {srv}')
                    break

        if self.reset_client is None:
            if not self._reset_unavailable_warned:
                self.get_logger().error('No reset service available: ' + ', '.join(self.reset_services))
                self._reset_unavailable_warned = True
            return False

        req = Empty.Request()
        future = self.reset_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        return future.result() is not None

    def _sample_candidate(self, mean: Dict[str, float], std: Dict[str, float]) -> Dict[str, float]:
        c = {k: random.gauss(mean[k], std[k]) for k in mean}
        cmd_vel_floor = clamp(abs(self.cmd_v_test) + 0.01, 0.03, 0.20)
        c['cmd_vel_linear_max'] = clamp(c['cmd_vel_linear_max'], cmd_vel_floor, 0.25)
        c['pitch_ref_max_deg'] = clamp(c['pitch_ref_max_deg'], 0.5, 4.0)
        c['pitch_bias'] = clamp(c['pitch_bias'], -0.05, 0.05)
        c['v_kp'] = clamp(c['v_kp'], 0.05, 1.20)
        c['v_ki'] = clamp(c['v_ki'], 0.0, 0.8)
        c['v_ref_slew'] = clamp(c['v_ref_slew'], 0.02, 0.35)
        c['accel_slew'] = clamp(c['accel_slew'], 0.05, 1.8)
        c['pitch_ff_accel'] = clamp(c['pitch_ff_accel'], -0.05, 0.12)
        c['theta_kp'] = clamp(c['theta_kp'], 30.0, 220.0)
        c['theta_kd'] = clamp(c['theta_kd'], 5.0, 60.0)
        c['theta_ki'] = clamp(c['theta_ki'], 0.0, 40.0)
        c['int_leak'] = clamp(c['int_leak'], 0.01, 0.25)
        c['vel_damp'] = clamp(c['vel_damp'], 0.0, 60.0)
        return c

    @staticmethod
    def _shrink_std(std: Dict[str, float], factor: float, floor: Dict[str, float]) -> Dict[str, float]:
        out = {}
        for k, v in std.items():
            out[k] = max(v * factor, floor.get(k, 1e-6))
        return out

    def _evaluate(self, p: Dict[str, float], phase: str) -> EpisodeStats:
        ok = self._set_cascade_params(p)
        if not ok:
            return EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, -1e9)
        if not self._reset_sim():
            return EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, -1e9)

        self.max_tilt_deg = 0.0
        self._spin_for(self.settle_sec, 0.0, 0.0)

        start_x = self.x
        fallen_a, t_a, move_speed_hist, move_pitch_rate_hist, move_torque_rate_hist = self._spin_for(
            self.balance_run_sec if phase == 'balance' else self.move_sec,
            self.cmd_v_test if phase != 'balance' else 0.0,
            self.cmd_w_test if phase != 'balance' else 0.0,
        )
        fallen = fallen_a
        stop_avg = abs(self.v)
        move_avg = sum(move_speed_hist) / max(1, len(move_speed_hist))
        move_pitch_rate_rms = math.sqrt(
            sum(v * v for v in move_pitch_rate_hist) / max(1, len(move_pitch_rate_hist))
        )
        torque_rate_samples = list(move_torque_rate_hist)
        t_total = t_a
        stop_pitch_rate_rms = abs(math.degrees(self.pitch_rate))

        if phase != 'balance' and not fallen:
            fallen_b, t_b, speed_hist, stop_pitch_rate_hist, stop_torque_rate_hist = self._spin_for(
                self.stop_sec, 0.0, 0.0
            )
            fallen = fallen or fallen_b
            t_total += t_b
            if speed_hist:
                tail = speed_hist[max(0, len(speed_hist) - int(self.publish_hz)):]
                stop_avg = sum(tail) / max(1, len(tail))
            if stop_pitch_rate_hist:
                stop_pitch_rate_rms = math.sqrt(
                    sum(v * v for v in stop_pitch_rate_hist) / max(1, len(stop_pitch_rate_hist))
                )
            torque_rate_samples.extend(stop_torque_rate_hist)

        torque_rate_mean = sum(torque_rate_samples) / max(1, len(torque_rate_samples))

        progress_x = self.x - start_x
        final_speed = abs(self.v)
        final_pitch_deg = abs(math.degrees(self.pitch))
        remain = (self.balance_run_sec if phase == 'balance' else (self.move_sec + self.stop_sec)) - t_total
        remain = max(remain, 0.0)

        if phase == 'balance':
            reward = 0.0
            reward += 14.0 * t_total
            reward -= 2.2 * self.max_tilt_deg
            reward -= 2.5 * final_pitch_deg
            reward -= 15.0 * abs(progress_x)
            reward -= self.reward_pitch_rate_rms_w * move_pitch_rate_rms
            reward -= self.reward_torque_rate_w * torque_rate_mean
            if fallen:
                reward -= 260.0 + 25.0 * remain
            else:
                reward += 120.0
        else:
            reward = 0.0
            reward += 8.0 * t_total
            reward += 45.0 * max(progress_x, 0.0)
            reward += 50.0 * move_avg
            reward -= 2.0 * self.max_tilt_deg
            reward -= 140.0 * final_speed
            reward -= 80.0 * stop_avg
            reward -= 1.5 * final_pitch_deg
            reward -= self.reward_pitch_rate_rms_w * (0.6 * move_pitch_rate_rms + 1.2 * stop_pitch_rate_rms)
            reward -= self.reward_torque_rate_w * torque_rate_mean
            # Strongly penalize "stable but not moving" candidates.
            if progress_x < self.min_progress_m:
                reward -= 220.0 * (self.min_progress_m - progress_x)
            if move_avg < self.min_move_speed:
                reward -= 180.0 * (self.min_move_speed - move_avg)
            if fallen:
                reward -= 300.0 + 30.0 * remain
            else:
                reward += 90.0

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
            reward=reward,
        )

    def _run_cem_phase(
        self,
        phase: str,
        iterations: int,
        mean: Dict[str, float],
        std: Dict[str, float],
    ) -> Tuple[Dict[str, float], Dict[str, float], Dict[str, float], float, EpisodeStats]:
        phase_mean = dict(mean)
        phase_std = dict(std)
        best_params = dict(mean)
        best_reward = -1e18
        best_stats = EpisodeStats(True, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 99.0, -1e18)

        for it in range(iterations):
            scored: List[Tuple[float, Dict[str, float], EpisodeStats]] = []
            self.get_logger().info(f'=== {phase.upper()} iter {it + 1}/{iterations} ===')

            for i in range(self.population):
                cand = self._sample_candidate(phase_mean, phase_std)
                st = self._evaluate(cand, phase)
                scored.append((st.reward, cand, st))
                self.get_logger().info(
                    f'[{i + 1}/{self.population}] reward={st.reward:.2f} fallen={st.fallen} '
                    f'survive={st.survived_sec:.2f}s x={st.progress_x:.3f} '
                    f'v_move={st.move_avg_speed:.3f} v_end={st.final_speed:.3f} '
                    f'v_stop={st.stop_avg_speed:.3f} pr_move={st.move_pitch_rate_rms:.2f} '
                    f'pr_stop={st.stop_pitch_rate_rms:.2f} tr_mean={st.torque_rate_mean:.2f} '
                    f'tilt_max={st.max_tilt_deg:.2f}deg'
                )

            scored.sort(key=lambda x: x[0], reverse=True)
            elites = scored[:self.elites]
            if elites[0][0] > best_reward:
                best_reward = elites[0][0]
                best_params = dict(elites[0][1])
                best_stats = elites[0][2]

            for k in phase_mean:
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
        t0 = self.get_clock().now().nanoseconds / 1e9
        while rclpy.ok() and (not self.odom_ready or not self.imu_ready):
            rclpy.spin_once(self, timeout_sec=0.1)
            if (self.get_clock().now().nanoseconds / 1e9 - t0) > 10.0:
                self.get_logger().error('Timeout waiting /odom or /imu/data')
                return

        mean = {
            'cmd_vel_linear_max': 0.08,
            'pitch_ref_max_deg': 1.0,
            'pitch_bias': 0.0,
            'v_kp': 0.35,
            'v_ki': 0.0,
            'v_ref_slew': 0.05,
            'accel_slew': 0.35,
            'pitch_ff_accel': 0.02,
            'theta_kp': 70.0,
            'theta_kd': 20.0,
            'theta_ki': 8.0,
            'int_leak': 0.06,
            'vel_damp': 20.0,
        }
        std = {
            'cmd_vel_linear_max': 0.03,
            'pitch_ref_max_deg': 0.4,
            'pitch_bias': 0.01,
            'v_kp': 0.20,
            'v_ki': 0.10,
            'v_ref_slew': 0.04,
            'accel_slew': 0.20,
            'pitch_ff_accel': 0.03,
            'theta_kp': 18.0,
            'theta_kd': 6.0,
            'theta_ki': 4.0,
            'int_leak': 0.03,
            'vel_damp': 8.0,
        }

        if self.two_stage:
            self.get_logger().info('=== Stage 1: balance-first tuning ===')
            mean, std, balance_best_params, balance_best_reward, balance_best_stats = self._run_cem_phase(
                phase='balance',
                iterations=self.balance_iterations,
                mean=mean,
                std=std,
            )
            self.get_logger().info(
                f'Balance stage best reward={balance_best_reward:.2f}. '
                'Refining around stable area for move/stop stage.'
            )
            std = self._shrink_std(
                std,
                factor=0.45,
                floor={
                    'cmd_vel_linear_max': 0.005,
                    'pitch_ref_max_deg': 0.05,
                    'pitch_bias': 0.001,
                    'v_kp': 0.03,
                    'v_ki': 0.02,
                    'v_ref_slew': 0.005,
                    'accel_slew': 0.03,
                    'pitch_ff_accel': 0.003,
                    'theta_kp': 2.0,
                    'theta_kd': 1.0,
                    'theta_ki': 0.5,
                    'int_leak': 0.005,
                    'vel_damp': 1.0,
                },
            )
            mean = dict(balance_best_params)
            self.get_logger().info('=== Stage 2: move-and-stop tuning ===')
            _, _, motion_best_params, motion_best_reward, motion_best_stats = self._run_cem_phase(
                phase='motion',
                iterations=self.motion_iterations,
                mean=mean,
                std=std,
            )
            if motion_best_stats.fallen and not balance_best_stats.fallen:
                self.get_logger().warn(
                    'Motion stage best candidate still falls, keep balance-stage best parameters.'
                )
                best_params = balance_best_params
                best_reward = balance_best_reward
            else:
                best_params = motion_best_params
                best_reward = motion_best_reward
        else:
            _, _, best_params, best_reward, _ = self._run_cem_phase(
                phase='motion',
                iterations=self.iterations,
                mean=mean,
                std=std,
            )

        self.get_logger().info('=== Tuning finished ===')
        self.get_logger().info(f'Best reward: {best_reward:.2f}')
        for k, v in best_params.items():
            self.get_logger().info(f'{k}: {v}')

        ok = self._set_cascade_params(best_params)
        if ok:
            self.get_logger().info('Best parameters applied to /cascade_controller.')
        else:
            self.get_logger().error('Failed to apply best parameters.')

        self._export_best_yaml(best_params, best_reward)
        if self.write_back_source_yaml:
            self._write_back_yaml(best_params)


def main(args=None):
    rclpy.init(args=args)
    node = RLCascadeCEMTuner()
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
