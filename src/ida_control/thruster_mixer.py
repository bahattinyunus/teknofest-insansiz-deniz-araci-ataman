"""Differential-drive thruster mixer for dual BlueRobotics T200 thrusters."""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class MixerConfig:
    """Configuration for the dual T200 differential-drive catamaran mixer.

    Attributes:
        pwm_min: Minimum ESC PWM pulse width in microseconds (full reverse).
        pwm_neutral: Neutral ESC PWM pulse width in microseconds (zero thrust).
        pwm_max: Maximum ESC PWM pulse width in microseconds (full forward).
        pwm_deadband: Half-width of the ESC/thruster PWM deadband around neutral (µs).
        command_deadband: Normalized command magnitude below which output snaps to neutral.
        max_slew_rate_us_per_s: Maximum PWM rate of change in µs/s (0 disables limiting).
        nominal_voltage: Nominal 4S LiPo pack voltage (V) used for voltage compensation.
        min_comp_voltage: Lower clamp on measured voltage for safe compensation scaling (V).
        max_comp_voltage: Upper clamp on measured voltage for safe compensation scaling (V).
    """

    pwm_min: float = 1100.0
    pwm_neutral: float = 1500.0
    pwm_max: float = 1900.0
    pwm_deadband: float = 25.0
    command_deadband: float = 1e-3
    max_slew_rate_us_per_s: float = 800.0
    nominal_voltage: float = 16.0
    min_comp_voltage: float = 11.0
    max_comp_voltage: float = 18.0

    def __post_init__(self) -> None:
        if not (self.pwm_min < self.pwm_neutral < self.pwm_max):
            raise ValueError("PWM limits must satisfy pwm_min < pwm_neutral < pwm_max.")
        if self.pwm_deadband < 0.0:
            raise ValueError("pwm_deadband must be non-negative.")
        if (self.pwm_neutral - self.pwm_deadband) <= self.pwm_min or (
            self.pwm_neutral + self.pwm_deadband
        ) >= self.pwm_max:
            raise ValueError("pwm_deadband is too large for the configured PWM range.")
        if self.command_deadband < 0.0 or self.command_deadband >= 1.0:
            raise ValueError("command_deadband must be in [0.0, 1.0).")
        if self.max_slew_rate_us_per_s < 0.0:
            raise ValueError("max_slew_rate_us_per_s must be non-negative.")
        if self.nominal_voltage <= 0.0:
            raise ValueError("nominal_voltage must be positive.")


def estimate_thrust_kgf(pwm: float, voltage: float = 16.0) -> float:
    """Approximate BlueRobotics T200 static thrust in kgf.

    Models the T200 forward/reverse thrust curve:
    - Deadband around neutral: [1475, 1525] µs -> 0.0 kgf.
    - At 16.0 V nominal (4S LiPo): ~5.1 kgf forward at 1900 µs, ~-4.0 kgf reverse at 1100 µs.
    - Scales with supply voltage as (voltage / 16.0) ** 1.5.

    Args:
        pwm: ESC PWM pulse width in microseconds, clamped to [1100, 1900].
        voltage: Battery supply voltage in volts.

    Returns:
        Estimated thrust in kgf (positive forward, negative reverse).
    """
    if voltage <= 0.0:
        return 0.0

    pwm_clamped = float(np.clip(pwm, 1100.0, 1900.0))
    deadband_low = 1475.0
    deadband_high = 1525.0

    if deadband_low <= pwm_clamped <= deadband_high:
        return 0.0

    voltage_scale = (voltage / 16.0) ** 1.5

    if pwm_clamped > deadband_high:
        # Normalized effective forward throttle in (0, 1]
        u = (pwm_clamped - deadband_high) / (1900.0 - deadband_high)
        max_forward_kgf_16v = 5.1
        return float(max_forward_kgf_16v * (0.25 * u + 0.75 * u * u) * voltage_scale)

    # Normalized effective reverse throttle in (0, 1]
    u = (deadband_low - pwm_clamped) / (deadband_low - 1100.0)
    max_reverse_kgf_16v = 4.0
    return float(-max_reverse_kgf_16v * (0.25 * u + 0.75 * u * u) * voltage_scale)


class T200ThrusterMixer:
    """Differential-drive mixer for dual BlueRobotics T200 thrusters.

    Coordinate convention (ROS REP-103 / ENU):
        - Positive `surge` drives both thrusters forward (PWM > 1500 µs).
        - Positive `yaw` commands a counter-clockwise (left/port) turn, increasing
          starboard (right) thrust relative to port (left) thrust:
              left_cmd  = surge - yaw
              right_cmd = surge + yaw
    """

    def __init__(self, config: MixerConfig | None = None) -> None:
        self.config = config or MixerConfig()
        self._prev_left_pwm: float = self.config.pwm_neutral
        self._prev_right_pwm: float = self.config.pwm_neutral

    @property
    def last_pwm(self) -> tuple[float, float]:
        """Most recently output (left_pwm, right_pwm) in microseconds."""
        return (self._prev_left_pwm, self._prev_right_pwm)

    def reset(self) -> None:
        """Reset slew-rate limiter state to neutral PWM."""
        self._prev_left_pwm = self.config.pwm_neutral
        self._prev_right_pwm = self.config.pwm_neutral

    @staticmethod
    def estimate_thrust_kgf(pwm: float, voltage: float = 16.0) -> float:
        """Approximate BlueRobotics T200 thrust in kgf at a given PWM and voltage."""
        return estimate_thrust_kgf(pwm, voltage)

    def _voltage_scale(self, battery_voltage: float | None) -> float:
        """Compute command scale factor to compensate for battery voltage sag."""
        if battery_voltage is None:
            return 1.0
        clamped_v = float(
            np.clip(
                battery_voltage,
                self.config.min_comp_voltage,
                self.config.max_comp_voltage,
            )
        )
        return self.config.nominal_voltage / clamped_v

    @staticmethod
    def _desaturate(left_cmd: float, right_cmd: float) -> tuple[float, float]:
        """Desaturate thruster commands while preserving yaw differential authority."""
        max_val = max(left_cmd, right_cmd)
        min_val = min(left_cmd, right_cmd)

        if max_val > 1.0:
            excess = max_val - 1.0
            left_cmd -= excess
            right_cmd -= excess
        elif min_val < -1.0:
            deficit = -1.0 - min_val
            left_cmd += deficit
            right_cmd += deficit

        left_cmd = float(np.clip(left_cmd, -1.0, 1.0))
        right_cmd = float(np.clip(right_cmd, -1.0, 1.0))
        return left_cmd, right_cmd

    def _command_to_pwm(self, cmd: float) -> float:
        """Map a normalized command in [-1.0, 1.0] to ESC PWM with deadband handling."""
        cfg = self.config
        if abs(cmd) <= cfg.command_deadband:
            return cfg.pwm_neutral

        if cmd > 0.0:
            active_min = cfg.pwm_neutral + cfg.pwm_deadband
            return float(active_min + cmd * (cfg.pwm_max - active_min))

        active_max = cfg.pwm_neutral - cfg.pwm_deadband
        return float(active_max + cmd * (active_max - cfg.pwm_min))

    def _apply_slew_rate(
        self, target_left: float, target_right: float, dt: float | None
    ) -> tuple[float, float]:
        """Limit PWM rate of change to protect ESCs and battery from current spikes."""
        if dt is None or self.config.max_slew_rate_us_per_s <= 0.0:
            self._prev_left_pwm = target_left
            self._prev_right_pwm = target_right
            return target_left, target_right

        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError(f"dt must be a positive finite number, got {dt}.")

        max_delta = self.config.max_slew_rate_us_per_s * dt
        left_pwm = self._prev_left_pwm + float(
            np.clip(target_left - self._prev_left_pwm, -max_delta, max_delta)
        )
        right_pwm = self._prev_right_pwm + float(
            np.clip(target_right - self._prev_right_pwm, -max_delta, max_delta)
        )
        self._prev_left_pwm = left_pwm
        self._prev_right_pwm = right_pwm
        return left_pwm, right_pwm

    def mix(
        self,
        surge: float,
        yaw: float,
        dt: float | None = None,
        battery_voltage: float | None = None,
    ) -> tuple[float, float]:
        """Convert normalized (surge, yaw) commands in [-1, 1] to (left_pwm, right_pwm).

        Args:
            surge: Normalized forward/reverse command in [-1.0, 1.0].
            yaw: Normalized CCW/CW turning command in [-1.0, 1.0].
            dt: Optional timestep in seconds for slew-rate limiting. Pass None to
                bypass slew-rate limiting.
            battery_voltage: Optional measured battery voltage (V) for voltage
                compensation relative to `nominal_voltage` (16.0 V).

        Returns:
            Tuple of `(left_pwm, right_pwm)` in `[pwm_min, pwm_max]` microseconds.
        """
        surge_c = float(np.clip(surge, -1.0, 1.0))
        yaw_c = float(np.clip(yaw, -1.0, 1.0))

        # Apply battery voltage compensation before desaturation so yaw authority
        # remains prioritized even under voltage sag.
        v_scale = self._voltage_scale(battery_voltage)
        left_raw = (surge_c - yaw_c) * v_scale
        right_raw = (surge_c + yaw_c) * v_scale

        left_cmd, right_cmd = self._desaturate(left_raw, right_raw)

        target_left_pwm = self._command_to_pwm(left_cmd)
        target_right_pwm = self._command_to_pwm(right_cmd)

        return self._apply_slew_rate(target_left_pwm, target_right_pwm, dt)
