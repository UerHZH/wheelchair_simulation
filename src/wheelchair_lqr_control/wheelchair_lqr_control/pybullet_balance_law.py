import math
from dataclasses import dataclass


@dataclass
class PyBulletBalanceConfig:
    pitch_gain: float
    pitch_rate_gain: float
    velocity_gain: float
    velocity_error_gain: float
    pitch_filter_tau: float
    pitch_rate_filter_tau: float
    velocity_filter_tau: float
    velocity_error_filter_tau: float
    effort_limit: float


class PyBulletBalanceLaw:
    def __init__(self, config: PyBulletBalanceConfig):
        self.config = config
        self.reset()

    def reset(self) -> None:
        self.pitch_filtered = 0.0
        self.pitch_rate_filtered = 0.0
        self.velocity_filtered = 0.0
        self.velocity_error_filtered = 0.0

    @staticmethod
    def _lpf(prev: float, value: float, dt: float, tau: float) -> float:
        tau = max(float(tau), 0.0)
        if tau <= 1e-6:
            return float(value)
        alpha = dt / (tau + dt)
        alpha = max(0.0, min(1.0, alpha))
        return float(prev + alpha * (value - prev))

    def update(
        self,
        dt: float,
        pitch: float,
        pitch_rate: float,
        velocity: float,
        velocity_ref: float,
        pitch_ref: float,
    ) -> float:
        velocity_error = velocity_ref - velocity

        self.pitch_filtered = self._lpf(self.pitch_filtered, pitch, dt, self.config.pitch_filter_tau)
        self.pitch_rate_filtered = self._lpf(
            self.pitch_rate_filtered,
            pitch_rate,
            dt,
            self.config.pitch_rate_filter_tau,
        )
        self.velocity_filtered = self._lpf(
            self.velocity_filtered,
            velocity,
            dt,
            self.config.velocity_filter_tau,
        )
        self.velocity_error_filtered = self._lpf(
            self.velocity_error_filtered,
            velocity_error,
            dt,
            self.config.velocity_error_filter_tau,
        )

        effort = (
            self.config.pitch_gain * (pitch_ref - self.pitch_filtered)
            + self.config.pitch_rate_gain * (0.0 - self.pitch_rate_filtered)
            + self.config.velocity_gain * (0.0 - self.velocity_filtered)
            + self.config.velocity_error_gain * self.velocity_error_filtered
        )
        return float(max(-self.config.effort_limit, min(self.config.effort_limit, effort)))

    def snapshot(self) -> dict:
        return {
            'pitch_filtered': self.pitch_filtered,
            'pitch_rate_filtered': self.pitch_rate_filtered,
            'velocity_filtered': self.velocity_filtered,
            'velocity_error_filtered': self.velocity_error_filtered,
        }
