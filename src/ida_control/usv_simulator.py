"""3-DOF catamaran USV dynamics simulator for SUNGUR-D."""

from __future__ import annotations

from dataclasses import dataclass
import math

from ida_control.pid import wrap_angle
from ida_control.thruster_mixer import estimate_thrust_kgf

GRAVITY_MPS2 = 9.80665


@dataclass(frozen=True)
class USVState:
    """Instantaneous 3-DOF kinematic and electrical state of the USV.

    Attributes:
        x: World-frame X position (m).
        y: World-frame Y position (m).
        yaw: Heading angle in radians in [-pi, pi] (0 = +X, CCW positive).
        surge_vel: Body-frame forward velocity (m/s).
        yaw_rate: Angular velocity around vertical axis (rad/s, CCW positive).
        battery_v: Pack terminal voltage (V).
    """

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0
    surge_vel: float = 0.0
    yaw_rate: float = 0.0
    battery_v: float = 16.0


@dataclass(frozen=True)
class USVParams:
    """Physical and environmental parameters for the 3-DOF catamaran model.

    Attributes:
        mass: Effective surge mass including added mass (kg).
        yaw_inertia: Effective yaw moment of inertia including added inertia (kg*m^2).
        thruster_spacing: Lateral distance between port and starboard thrusters (m).
        linear_drag_surge: Linear hydrodynamic surge damping coefficient (N*s/m).
        quadratic_drag_surge: Quadratic hydrodynamic surge drag coefficient (N*s^2/m^2).
        linear_drag_yaw: Linear hydrodynamic yaw damping coefficient (N*m*s/rad).
        quadratic_drag_yaw: Quadratic hydrodynamic yaw drag coefficient (N*m*s^2/rad^2).
        current_vx: World-frame water current velocity along X (m/s).
        current_vy: World-frame water current velocity along Y (m/s).
        wave_force_amp: Sinusoidal surge wave disturbance amplitude (N).
        wave_torque_amp: Sinusoidal yaw wave disturbance amplitude (N*m).
        wave_freq_hz: Wave encounter frequency (Hz).
        battery_drain_rate: Voltage drop per (kgf*s) of total thruster effort.
        min_battery_v: Minimum battery voltage floor (V).
    """

    mass: float = 25.0
    yaw_inertia: float = 4.5
    thruster_spacing: float = 0.65
    linear_drag_surge: float = 6.0
    quadratic_drag_surge: float = 18.0
    linear_drag_yaw: float = 3.0
    quadratic_drag_yaw: float = 8.0
    current_vx: float = 0.0
    current_vy: float = 0.0
    wave_force_amp: float = 0.0
    wave_torque_amp: float = 0.0
    wave_freq_hz: float = 0.25
    battery_drain_rate: float = 1e-5
    min_battery_v: float = 12.0

    def __post_init__(self) -> None:
        if self.mass <= 0.0:
            raise ValueError("mass must be positive.")
        if self.yaw_inertia <= 0.0:
            raise ValueError("yaw_inertia must be positive.")
        if self.thruster_spacing <= 0.0:
            raise ValueError("thruster_spacing must be positive.")


class USVSimulator:
    """3-DOF differential-drive catamaran simulator with hydrodynamic drag and disturbances."""

    def __init__(
        self,
        initial_state: USVState | None = None,
        params: USVParams | None = None,
    ) -> None:
        self.params = params or USVParams()
        self._initial_state = initial_state or USVState()
        self._state = self._initial_state
        self._time: float = 0.0

    @property
    def state(self) -> USVState:
        """Current USV state."""
        return self._state

    @property
    def time(self) -> float:
        """Elapsed simulation time in seconds."""
        return self._time

    def reset(self, state: USVState | None = None) -> USVState:
        """Reset simulator state and clock."""
        self._state = state if state is not None else self._initial_state
        self._time = 0.0
        return self._state

    def step(self, left_pwm: float, right_pwm: float, dt: float) -> USVState:
        """Advance the USV dynamics by `dt` seconds under `(left_pwm, right_pwm)`."""
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError(f"dt must be a positive finite number, got {dt}.")

        s = self._state
        p = self.params

        # Thruster forces (kgf -> N)
        left_kgf = estimate_thrust_kgf(left_pwm, s.battery_v)
        right_kgf = estimate_thrust_kgf(right_pwm, s.battery_v)
        f_left = left_kgf * GRAVITY_MPS2
        f_right = right_kgf * GRAVITY_MPS2

        f_thrust = f_left + f_right
        tau_thrust = (f_right - f_left) * (0.5 * p.thruster_spacing)

        # Periodic wave disturbance
        omega = 2.0 * math.pi * p.wave_freq_hz
        f_wave = p.wave_force_amp * math.sin(omega * self._time)
        tau_wave = p.wave_torque_amp * math.cos(omega * self._time)

        # Hydrodynamic drag (linear + quadratic)
        u = s.surge_vel
        r = s.yaw_rate
        f_drag = p.linear_drag_surge * u + p.quadratic_drag_surge * u * abs(u)
        tau_drag = p.linear_drag_yaw * r + p.quadratic_drag_yaw * r * abs(r)

        # Accelerations
        u_dot = (f_thrust + f_wave - f_drag) / p.mass
        r_dot = (tau_thrust + tau_wave - tau_drag) / p.yaw_inertia

        # Semi-implicit Euler integration
        next_u = u + u_dot * dt
        next_r = r + r_dot * dt
        next_yaw = wrap_angle(s.yaw + next_r * dt)

        # World-frame kinematics with water current
        vx = next_u * math.cos(next_yaw) + p.current_vx
        vy = next_u * math.sin(next_yaw) + p.current_vy
        next_x = s.x + vx * dt
        next_y = s.y + vy * dt

        # Battery discharge proportional to total thruster effort
        total_effort = abs(left_kgf) + abs(right_kgf)
        next_battery_v = max(
            p.min_battery_v,
            s.battery_v - p.battery_drain_rate * total_effort * dt,
        )

        self._time += dt
        self._state = USVState(
            x=next_x,
            y=next_y,
            yaw=next_yaw,
            surge_vel=next_u,
            yaw_rate=next_r,
            battery_v=next_battery_v,
        )
        return self._state
