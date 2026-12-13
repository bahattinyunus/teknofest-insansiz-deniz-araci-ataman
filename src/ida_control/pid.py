"""PID and angular heading controllers for the SUNGUR-D USV."""

from __future__ import annotations

from dataclasses import dataclass
import math
import numpy as np


def wrap_angle(angle_rad: float) -> float:
    """Wrap an angle in radians into the interval [-pi, pi]."""
    return float(math.atan2(math.sin(angle_rad), math.cos(angle_rad)))


@dataclass(frozen=True)
class PIDGains:
    """Tuning parameters for a PID controller.

    Attributes:
        kp: Proportional gain.
        ki: Integral gain.
        kd: Derivative gain.
        derivative_filter_tau: Low-pass filter time constant (seconds) for the
            derivative term. Set to 0.0 to disable derivative filtering.
        integral_limit: Optional symmetric clamp on the integral accumulator
            (in error*seconds). When None, the integral contribution ki*integral
            is clamped to [output_min, output_max].
    """

    kp: float
    ki: float = 0.0
    kd: float = 0.0
    derivative_filter_tau: float = 0.05
    integral_limit: float | None = None

    def __post_init__(self) -> None:
        if self.derivative_filter_tau < 0.0:
            raise ValueError("derivative_filter_tau must be non-negative.")
        if self.integral_limit is not None and self.integral_limit <= 0.0:
            raise ValueError("integral_limit must be positive when provided.")


class PIDController:
    """Discrete-time PID controller with anti-windup and filtered derivative."""

    def __init__(
        self,
        gains: PIDGains,
        output_min: float = -1.0,
        output_max: float = 1.0,
    ) -> None:
        if output_min >= output_max:
            raise ValueError(
                f"output_min ({output_min}) must be strictly less than output_max ({output_max})."
            )
        self.gains = gains
        self.output_min = float(output_min)
        self.output_max = float(output_max)

        self._integral: float = 0.0
        self._prev_error: float | None = None
        self._filtered_derivative: float = 0.0
        self._last_output: float = 0.0

    @property
    def integral(self) -> float:
        """Current integral accumulator value."""
        return self._integral

    @property
    def last_error(self) -> float | None:
        """Most recent control error, or None if not yet updated."""
        return self._prev_error

    @property
    def filtered_derivative(self) -> float:
        """Most recent filtered error derivative."""
        return self._filtered_derivative

    @property
    def last_output(self) -> float:
        """Most recent saturated controller output."""
        return self._last_output

    def reset(self) -> None:
        """Reset all internal controller states."""
        self._integral = 0.0
        self._prev_error = None
        self._filtered_derivative = 0.0
        self._last_output = 0.0

    def _compute_error(self, setpoint: float, measurement: float) -> float:
        """Compute control error from setpoint and measurement."""
        return float(setpoint - measurement)

    def _compute_error_delta(self, error: float, prev_error: float) -> float:
        """Compute change in error between consecutive timesteps."""
        return float(error - prev_error)

    def _clamp_integral(self, value: float) -> float:
        """Clamp integral accumulator according to configured limits."""
        if self.gains.integral_limit is not None:
            limit = self.gains.integral_limit
            return float(np.clip(value, -limit, limit))
        if self.gains.ki != 0.0:
            low = self.output_min / abs(self.gains.ki)
            high = self.output_max / abs(self.gains.ki)
            return float(np.clip(value, min(low, high), max(low, high)))
        return value

    def update(self, setpoint: float, measurement: float, dt: float) -> float:
        """Compute the next control output for timestep `dt` (seconds)."""
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError(f"dt must be a positive finite number, got {dt}.")

        error = self._compute_error(setpoint, measurement)

        # Proportional term
        p_term = self.gains.kp * error

        # Filtered derivative term (zero on first step to prevent derivative kick)
        if self._prev_error is None:
            self._filtered_derivative = 0.0
        else:
            raw_derivative = self._compute_error_delta(error, self._prev_error) / dt
            tau = self.gains.derivative_filter_tau
            if tau > 0.0:
                alpha = dt / (tau + dt)
                self._filtered_derivative = (
                    alpha * raw_derivative + (1.0 - alpha) * self._filtered_derivative
                )
            else:
                self._filtered_derivative = raw_derivative

        d_term = self.gains.kd * self._filtered_derivative

        # Candidate integral update with conditional clamping anti-windup
        candidate_integral = self._clamp_integral(self._integral + error * dt)
        unsat_output = p_term + self.gains.ki * candidate_integral + d_term
        sat_output = float(np.clip(unsat_output, self.output_min, self.output_max))

        is_saturated_high = unsat_output > self.output_max and error * self.gains.ki > 0.0
        is_saturated_low = unsat_output < self.output_min and error * self.gains.ki < 0.0

        if not (is_saturated_high or is_saturated_low):
            self._integral = candidate_integral
        else:
            # Recompute output using held integral state
            unsat_output = p_term + self.gains.ki * self._integral + d_term
            sat_output = float(np.clip(unsat_output, self.output_min, self.output_max))

        self._prev_error = error
        self._last_output = sat_output
        return sat_output


class HeadingPIDController(PIDController):
    """PID controller for yaw/heading angles with [-pi, pi] error wrapping."""

    def _compute_error(self, setpoint: float, measurement: float) -> float:
        """Compute shortest signed angular error in [-pi, pi] radians."""
        return wrap_angle(setpoint - measurement)

    def _compute_error_delta(self, error: float, prev_error: float) -> float:
        """Compute shortest signed change in angular error to avoid +-pi spikes."""
        return wrap_angle(error - prev_error)
