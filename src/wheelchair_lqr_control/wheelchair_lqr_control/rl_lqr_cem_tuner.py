#!/usr/bin/env python3
"""
RL tuner for LQR parameters using CEM (Cross-Entropy Method).

Usage (run while sim + lqr_controller are already running):
  ros2 run wheelchair_lqr_control rl_lqr_cem_tuner --ros-args \
    -p iterations:=8 -p population:=10 -p elites:=3 -p target_x:=0.8
"""

import math
import random
import re
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Tuple

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_srvs.srv import Empty
from rcl_interfaces.srv import SetParameters
from rcl_interfaces.msg import Parameter as MsgParameter
from rcl_interfaces.msg import ParameterValue, ParameterType


def clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


def yaw_to_quat(yaw: float) -> Tuple[float, float]:
    return math.sin(yaw / 2.0), math.cos(yaw / 2.0)


@dataclass
class EpisodeStats:
    fallen: bool
    survived_sec: float
    final_x: float
    final_yaw: float
    final_pitch_deg: float
    max_tilt_deg: float
    reward: float


class RLLQRCEMTuner(Node):
    def __init__(self):
        super().__init__('rl_lqr_cem_tuner')

        # CEM settings
        self.declare_parameter('iterations', 8)
        self.declare_parameter('population', 10)
        self.declare_parameter('elites', 3)
        self.declare_parameter('seed', 7)

        # Episode settings
        self.declare_parameter('target_x', 0.8)
        self.declare_parameter('target_yaw', 0.0)
        self.declare_parameter('settle_sec', 2.0)
        self.declare_parameter('run_sec', 8.0)
        self.declare_parameter('two_stage', True)
        self.declare_parameter('balance_iterations', 6)
        self.declare_parameter('motion_iterations', 4)
        self.declare_parameter('balance_run_sec', 12.0)
        self.declare_parameter('fall_tilt_deg', 35.0)
        self.declare_parameter(
            'reset_services',
            ['/gazebo/reset_world', '/reset_world', '/gazebo/reset_simulation', '/reset_simulation'],
        )
        self.declare_parameter('export_yaml', '/tmp/rl_lqr_best_params.yaml')
        self.declare_parameter('write_back_source_yaml', True)
        self.declare_parameter('source_yaml', '')

        self.iterations = int(self.get_parameter('iterations').value)
        self.population = int(self.get_parameter('population').value)
        self.elites = int(self.get_parameter('elites').value)
        self.target_x = float(self.get_parameter('target_x').value)
        self.target_yaw = float(self.get_parameter('target_yaw').value)
        self.settle_sec = float(self.get_parameter('settle_sec').value)
        self.run_sec = float(self.get_parameter('run_sec').value)
        self.two_stage = bool(self.get_parameter('two_stage').value)
        self.balance_iterations = int(self.get_parameter('balance_iterations').value)
        self.motion_iterations = int(self.get_parameter('motion_iterations').value)
        self.balance_run_sec = float(self.get_parameter('balance_run_sec').value)
        self.fall_tilt_deg = float(self.get_parameter('fall_tilt_deg').value)
        self.export_yaml = str(self.get_parameter('export_yaml').value)
        self.write_back_source_yaml = bool(self.get_parameter('write_back_source_yaml').value)
        self.source_yaml = str(self.get_parameter('source_yaml').value)

        random.seed(int(self.get_parameter('seed').value))

        self.x = 0.0
        self.yaw = 0.0
        self.pitch = 0.0
        self.roll = 0.0
        self.max_tilt_deg = 0.0
        self.odom_ready = False
        self.imu_ready = False

        self.create_subscription(Odometry, '/odom', self._odom_cb, 20)
        self.create_subscription(Imu, '/imu/data', self._imu_cb, 20)
        self.target_pub = self.create_publisher(PoseStamped, '/target_pose', 10)

        self.param_client = self.create_client(SetParameters, '/lqr_controller/set_parameters')
        self.reset_services = list(self.get_parameter('reset_services').value)
        self.reset_client = None
        self.reset_service_name = ''
        self._reset_unavailable_warned = False

    def _find_source_yaml(self) -> str:
        if self.source_yaml and Path(self.source_yaml).exists():
            return self.source_yaml
        default_path = Path('/home/hzh/wheelchair_simulation/src/wheelchair_lqr_control/config/lqr_params.yaml')
        if default_path.exists():
            return str(default_path)
        here = Path(__file__).resolve()
        for parent in [here] + list(here.parents):
            cand = parent / 'src' / 'wheelchair_lqr_control' / 'config' / 'lqr_params.yaml'
            if cand.exists():
                return str(cand)
        return ''

    @staticmethod
    def _replace_line(text: str, key: str, value_expr: str) -> str:
        pattern = rf'^(\s*{re.escape(key)}:\s*).*$'
        repl = rf'\g<1>{value_expr}'
        return re.sub(pattern, repl, text, flags=re.MULTILINE)

    @staticmethod
    def _replace_lqr_block_line(text: str, key: str, value_expr: str) -> str:
        # Only replace keys inside `lqr:` block to avoid clobbering `physical.R`.
        pattern = rf'(^\s*lqr:\s*\n)([\s\S]*?)(^\s*[A-Za-z_][A-Za-z0-9_]*:\s*\n|$)'
        m = re.search(pattern, text, flags=re.MULTILINE)
        if not m:
            return text
        block = m.group(2)
        block_new = RLLQRCEMTuner._replace_line(block, key, value_expr)
        return text[:m.start(2)] + block_new + text[m.end(2):]

    def _write_back_yaml(self, params: Dict[str, float]) -> bool:
        source_yaml = self._find_source_yaml()
        if not source_yaml:
            self.get_logger().error('Cannot find source lqr_params.yaml for write-back.')
            return False
        path = Path(source_yaml)
        text = path.read_text(encoding='utf-8')

        q_expr = (
            f"[{params['q_p']:.8f}, {params['q_v']:.8f}, {params['q_theta']:.8f}, "
            f"{params['q_omega']:.8f}, {params['q_psi']:.8f}, {params['q_psidot']:.8f}]"
        )
        r_expr = f"[{params['r_torque']:.8f}, {params['r_torque']:.8f}]"

        text = self._replace_lqr_block_line(text, 'Q', q_expr)
        text = self._replace_lqr_block_line(text, 'R', r_expr)
        text = self._replace_line(text, 'position_target_slew_rate', f"{params['pos_slew']:.8f}")
        text = self._replace_line(text, 'torque_rate_max', f"{params['torque_rate']:.8f}")
        text = self._replace_line(text, 'pitch_bias', f"{params['pitch_bias']:.8f}")

        path.write_text(text, encoding='utf-8')
        self.get_logger().info(f'Best parameters wrote back to source yaml: {source_yaml}')
        return True

    def _export_best_yaml(self, params: Dict[str, float], reward: float):
        out = Path(self.export_yaml)
        out.parent.mkdir(parents=True, exist_ok=True)
        content = (
            "best:\n"
            f"  reward: {reward:.8f}\n"
            "  lqr:\n"
            f"    Q: [{params['q_p']:.8f}, {params['q_v']:.8f}, {params['q_theta']:.8f}, "
            f"{params['q_omega']:.8f}, {params['q_psi']:.8f}, {params['q_psidot']:.8f}]\n"
            f"    R: [{params['r_torque']:.8f}, {params['r_torque']:.8f}]\n"
            "  control:\n"
            f"    position_target_slew_rate: {params['pos_slew']:.8f}\n"
            "  limits:\n"
            f"    torque_rate_max: {params['torque_rate']:.8f}\n"
            "  target:\n"
            f"    pitch_bias: {params['pitch_bias']:.8f}\n"
        )
        out.write_text(content, encoding='utf-8')
        self.get_logger().info(f'Best parameters exported to: {self.export_yaml}')

    def _odom_cb(self, msg: Odometry):
        self.x = msg.pose.pose.position.x
        qz = msg.pose.pose.orientation.z
        qw = msg.pose.pose.orientation.w
        self.yaw = 2.0 * math.atan2(qz, qw)
        self.odom_ready = True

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
        tilt = math.degrees(max(abs(self.roll), abs(self.pitch)))
        self.max_tilt_deg = max(self.max_tilt_deg, tilt)
        self.imu_ready = True

    def _publish_target(self, x: float, yaw: float):
        z, w = yaw_to_quat(yaw)
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.position.x = x
        msg.pose.position.y = 0.0
        msg.pose.position.z = 0.0
        msg.pose.orientation.z = z
        msg.pose.orientation.w = w
        self.target_pub.publish(msg)

    def _wait_seconds(self, sec: float):
        end = self.get_clock().now().nanoseconds / 1e9 + sec
        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9) < end:
            rclpy.spin_once(self, timeout_sec=0.05)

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
                self.get_logger().error(
                    'No reset service available. Checked: '
                    + ', '.join(self.reset_services)
                )
                self._reset_unavailable_warned = True
            return False

        req = Empty.Request()
        future = self.reset_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=3.0)
        if future.result() is None:
            self.get_logger().error(f'Reset call failed: {self.reset_service_name}')
            return False
        return True

    def _set_lqr_params(self, p: Dict[str, float]) -> bool:
        if not self.param_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error('lqr_controller param service unavailable')
            return False

        req = SetParameters.Request()
        req.parameters = [
            MsgParameter(
                name='lqr.Q',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=[
                        p['q_p'], p['q_v'], p['q_theta'],
                        p['q_omega'], p['q_psi'], p['q_psidot'],
                    ],
                ),
            ),
            MsgParameter(
                name='lqr.R',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE_ARRAY,
                    double_array_value=[p['r_torque'], p['r_torque']],
                ),
            ),
            MsgParameter(
                name='control.position_target_slew_rate',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['pos_slew'],
                ),
            ),
            MsgParameter(
                name='limits.torque_rate_max',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['torque_rate'],
                ),
            ),
            MsgParameter(
                name='target.pitch_bias',
                value=ParameterValue(
                    type=ParameterType.PARAMETER_DOUBLE,
                    double_value=p['pitch_bias'],
                ),
            ),
        ]
        future = self.param_client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=5.0)
        result = future.result()
        if result is None:
            return False
        return all(r.successful for r in result.results)

    def _sample_candidate(self, mean: Dict[str, float], std: Dict[str, float]) -> Dict[str, float]:
        c = {}
        for k in mean:
            c[k] = random.gauss(mean[k], std[k])

        # Clamp into safe ranges
        c['q_p'] = clamp(c['q_p'], 10.0, 800.0)
        c['q_v'] = clamp(c['q_v'], 10.0, 400.0)
        c['q_theta'] = clamp(c['q_theta'], 5e4, 4e5)
        c['q_omega'] = clamp(c['q_omega'], 1e3, 3e4)
        c['q_psi'] = clamp(c['q_psi'], 50.0, 3000.0)
        c['q_psidot'] = clamp(c['q_psidot'], 50.0, 2000.0)
        c['r_torque'] = clamp(c['r_torque'], 2.0, 40.0)
        c['pos_slew'] = clamp(c['pos_slew'], 0.03, 0.30)
        c['torque_rate'] = clamp(c['torque_rate'], 20.0, 180.0)
        c['pitch_bias'] = clamp(c['pitch_bias'], -0.02, 0.02)
        return c

    def _evaluate(self, p: Dict[str, float], phase: str, target_x: float, target_yaw: float, run_sec: float) -> EpisodeStats:
        ok = self._set_lqr_params(p)
        if not ok:
            return EpisodeStats(True, 0.0, self.x, self.yaw, 90.0, 90.0, -1e9)
        if not self._reset_sim():
            return EpisodeStats(True, 0.0, self.x, self.yaw, 90.0, 90.0, -1e9)

        self.max_tilt_deg = 0.0
        self._publish_target(0.0, 0.0)
        self._wait_seconds(self.settle_sec)

        self._publish_target(target_x, target_yaw)
        start = self.get_clock().now().nanoseconds / 1e9
        fallen = False
        survived_sec = 0.0
        while rclpy.ok() and (self.get_clock().now().nanoseconds / 1e9 - start) < run_sec:
            rclpy.spin_once(self, timeout_sec=0.05)
            survived_sec = self.get_clock().now().nanoseconds / 1e9 - start
            if self.max_tilt_deg > self.fall_tilt_deg:
                fallen = True
                break

        survived_sec = min(survived_sec, run_sec)
        pos_err = abs(target_x - self.x)
        yaw_err = abs(target_yaw - self.yaw)
        yaw_err = min(yaw_err, abs(yaw_err - 2.0 * math.pi))

        if phase == 'balance':
            reward = 0.0
            reward += 12.0 * survived_sec
            reward -= 2.5 * self.max_tilt_deg
            reward -= 1.2 * abs(math.degrees(self.pitch))
            reward -= 30.0 * abs(self.x)
            reward -= 8.0 * yaw_err
            if not fallen:
                reward += 120.0
            else:
                reward -= 220.0
                reward -= 20.0 * (run_sec - survived_sec)
        else:
            reward = 0.0
            reward += 8.0 * survived_sec
            reward -= 14.0 * pos_err
            reward -= 4.0 * yaw_err
            reward -= 0.8 * self.max_tilt_deg
            reward -= 0.5 * abs(math.degrees(self.pitch))
            reward += 4.0 * max(0.0, self.x)
            if not fallen:
                reward += 60.0
            else:
                reward -= 180.0
                reward -= 15.0 * (run_sec - survived_sec)

        return EpisodeStats(
            fallen=fallen,
            survived_sec=survived_sec,
            final_x=self.x,
            final_yaw=self.yaw,
            final_pitch_deg=math.degrees(self.pitch),
            max_tilt_deg=self.max_tilt_deg,
            reward=reward,
        )

    @staticmethod
    def _shrink_std(std: Dict[str, float], factor: float, floor: Dict[str, float]) -> Dict[str, float]:
        out = {}
        for k, v in std.items():
            out[k] = max(v * factor, floor.get(k, 1e-6))
        return out

    def _run_cem_phase(
        self,
        phase: str,
        iterations: int,
        mean: Dict[str, float],
        std: Dict[str, float],
        target_x: float,
        target_yaw: float,
        run_sec: float,
    ) -> Tuple[Dict[str, float], Dict[str, float], Dict[str, float], float, EpisodeStats]:
        phase_mean = dict(mean)
        phase_std = dict(std)
        best_params = dict(mean)
        best_reward = -1e18
        best_stats = EpisodeStats(True, 0.0, self.x, self.yaw, 90.0, 90.0, -1e18)

        for it in range(iterations):
            scored: List[Tuple[float, Dict[str, float], EpisodeStats]] = []
            self.get_logger().info(
                f'=== {phase.upper()} iter {it + 1}/{iterations} '
                f'target_x={target_x:.2f} run_sec={run_sec:.1f} ==='
            )

            for i in range(self.population):
                cand = self._sample_candidate(phase_mean, phase_std)
                st = self._evaluate(cand, phase, target_x, target_yaw, run_sec)
                scored.append((st.reward, cand, st))
                self.get_logger().info(
                    f'[{i + 1}/{self.population}] reward={st.reward:.2f} '
                    f'fallen={st.fallen} survive={st.survived_sec:.2f}s '
                    f'x={st.final_x:.3f} pitch={st.final_pitch_deg:.2f}deg '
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
                f'{phase} iter best reward={elites[0][0]:.2f}, '
                f'{phase} global best={best_reward:.2f}'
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
            'q_p': 80.0,
            'q_v': 60.0,
            'q_theta': 260000.0,
            'q_omega': 12000.0,
            'q_psi': 500.0,
            'q_psidot': 300.0,
            'r_torque': 16.0,
            'pos_slew': 0.08,
            'torque_rate': 60.0,
            'pitch_bias': 0.0,
        }
        std = {
            'q_p': 30.0,
            'q_v': 20.0,
            'q_theta': 40000.0,
            'q_omega': 3000.0,
            'q_psi': 150.0,
            'q_psidot': 100.0,
            'r_torque': 4.0,
            'pos_slew': 0.02,
            'torque_rate': 20.0,
            'pitch_bias': 0.02,
        }

        if self.two_stage:
            self.get_logger().info('=== Stage 1: balance-first tuning ===')
            mean, std, balance_best_params, balance_best_reward, balance_best_stats = self._run_cem_phase(
                phase='balance',
                iterations=self.balance_iterations,
                mean=mean,
                std=std,
                target_x=0.0,
                target_yaw=0.0,
                run_sec=self.balance_run_sec,
            )
            self.get_logger().info(
                f'Balance stage best reward={balance_best_reward:.2f}. '
                'Refining around stable region for motion stage.'
            )
            std = self._shrink_std(
                std,
                factor=0.45,
                floor={
                    'q_p': 5.0,
                    'q_v': 5.0,
                    'q_theta': 5000.0,
                    'q_omega': 500.0,
                    'q_psi': 20.0,
                    'q_psidot': 20.0,
                    'r_torque': 0.5,
                    'pos_slew': 0.005,
                    'torque_rate': 5.0,
                    'pitch_bias': 0.002,
                },
            )
            mean = dict(balance_best_params)
            self.get_logger().info('=== Stage 2: motion tuning on top of balance ===')
            _, _, motion_best_params, motion_best_reward, motion_best_stats = self._run_cem_phase(
                phase='motion',
                iterations=self.motion_iterations,
                mean=mean,
                std=std,
                target_x=self.target_x,
                target_yaw=self.target_yaw,
                run_sec=self.run_sec,
            )
            if motion_best_stats.fallen and not balance_best_stats.fallen:
                self.get_logger().warn(
                    'Motion stage best candidate still falls. '
                    'Keeping stable parameters from balance stage.'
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
                target_x=self.target_x,
                target_yaw=self.target_yaw,
                run_sec=self.run_sec,
            )

        self.get_logger().info('=== Tuning finished ===')
        self.get_logger().info(f'Best reward: {best_reward:.2f}')
        for k, v in best_params.items():
            self.get_logger().info(f'{k}: {v}')

        # Apply best set to controller
        ok = self._set_lqr_params(best_params)
        if ok:
            self.get_logger().info('Best parameters applied to /lqr_controller.')
        else:
            self.get_logger().error('Failed to apply best parameters.')

        self._export_best_yaml(best_params, best_reward)
        if self.write_back_source_yaml:
            self._write_back_yaml(best_params)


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
