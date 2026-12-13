"""Comprehensive unit and closed-loop tests for ida_control."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

# Ensure `src` is importable when running `pytest tests/test_control.py` directly.
_SRC_DIR = str(Path(__file__).resolve().parents[1] / "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from ida_control import (
    HeadingPIDController,
    MixerConfig,
    PIDController,
    PIDGains,
    T200ThrusterMixer,
    USVParams,
    USVSimulator,
    USVState,
    estimate_thrust_kgf,
    wrap_angle,
)


# ---------------------------------------------------------------------------
# PIDController & HeadingPIDController tests
# ---------------------------------------------------------------------------


class TestPIDController:
    def test_converges_on_first_order_plant(self) -> None:
        gains = PIDGains(kp=2.0, ki=1.2, kd=0.1, derivative_filter_tau=0.05)
        pid = PIDController(gains, output_min=-5.0, output_max=5.0)

        dt = 0.02
        setpoint = 1.5
        plant = 0.0
        for _ in range(300):
            u = pid.update(setpoint=setpoint, measurement=plant, dt=dt)
            # First-order plant: dx/dt = -0.5 * x + u
            plant += (-0.5 * plant + u) * dt

        assert abs(plant - setpoint) < 0.02

    def test_output_saturation_limits(self) -> None:
        pid = PIDController(PIDGains(kp=10.0, ki=0.0, kd=0.0), output_min=-0.8, output_max=0.6)
        assert pid.update(setpoint=10.0, measurement=0.0, dt=0.1) == pytest.approx(0.6)
        assert pid.update(setpoint=-10.0, measurement=0.0, dt=0.1) == pytest.approx(-0.8)

    def test_anti_windup_clamping_prevents_runaway_and_recovers_fast(self) -> None:
        gains = PIDGains(kp=1.0, ki=2.0, kd=0.0, integral_limit=5.0)
        pid = PIDController(gains, output_min=-1.0, output_max=1.0)

        dt = 0.1
        # Drive heavily into positive saturation for 5 seconds
        for _ in range(50):
            out = pid.update(setpoint=10.0, measurement=0.0, dt=dt)
            assert out == pytest.approx(1.0)

        # Because conditional clamping halts integration while saturated,
        # the integral must remain tightly bounded (far below 10 * 5 = 50).
        assert abs(pid.integral) < 1.0

        # When error reverses sign, output should respond immediately
        recovery = pid.update(setpoint=-2.0, measurement=0.0, dt=dt)
        assert recovery < 0.0

    def test_derivative_filtering_attenuates_noise(self) -> None:
        raw_pid = PIDController(
            PIDGains(kp=0.0, ki=0.0, kd=1.0, derivative_filter_tau=0.0),
            output_min=-100.0,
            output_max=100.0,
        )
        filt_pid = PIDController(
            PIDGains(kp=0.0, ki=0.0, kd=1.0, derivative_filter_tau=0.2),
            output_min=-100.0,
            output_max=100.0,
        )

        dt = 0.01
        raw_pid.update(0.0, 0.0, dt)
        filt_pid.update(0.0, 0.0, dt)

        # Inject a single-step measurement spike
        raw_spike = abs(raw_pid.update(0.0, 0.5, dt))
        filt_spike = abs(filt_pid.update(0.0, 0.5, dt))

        assert filt_spike < raw_spike * 0.2

    def test_reset_clears_state(self) -> None:
        pid = PIDController(PIDGains(kp=1.0, ki=1.0, kd=0.5), output_min=-10.0, output_max=10.0)
        pid.update(1.0, 0.0, 0.1)
        pid.update(1.0, 0.2, 0.1)
        assert pid.integral != 0.0
        assert pid.last_error is not None

        pid.reset()
        assert pid.integral == 0.0
        assert pid.last_error is None
        assert pid.filtered_derivative == 0.0
        assert pid.last_output == 0.0

    def test_invalid_dt_raises(self) -> None:
        pid = PIDController(PIDGains(kp=1.0))
        with pytest.raises(ValueError):
            pid.update(1.0, 0.0, 0.0)
        with pytest.raises(ValueError):
            pid.update(1.0, 0.0, -0.05)


class TestHeadingPIDController:
    def test_angle_wrap_around_plus179_to_minus179(self) -> None:
        pid = HeadingPIDController(PIDGains(kp=1.0, ki=0.0, kd=0.0), output_min=-1.0, output_max=1.0)
        # Current heading +179 deg, target -179 deg -> shortest turn is +2 deg (CCW, positive)
        meas = math.radians(179.0)
        target = math.radians(-179.0)
        out = pid.update(setpoint=target, measurement=meas, dt=0.1)

        expected_err = math.radians(2.0)
        assert out == pytest.approx(expected_err, abs=1e-6)
        assert out > 0.0

    def test_angle_wrap_around_minus179_to_plus179(self) -> None:
        pid = HeadingPIDController(PIDGains(kp=1.0, ki=0.0, kd=0.0), output_min=-1.0, output_max=1.0)
        # Current heading -179 deg, target +179 deg -> shortest turn is -2 deg (CW, negative)
        meas = math.radians(-179.0)
        target = math.radians(179.0)
        out = pid.update(setpoint=target, measurement=meas, dt=0.1)

        expected_err = math.radians(-2.0)
        assert out == pytest.approx(expected_err, abs=1e-6)
        assert out < 0.0

    def test_no_derivative_spike_across_pi_boundary(self) -> None:
        pid = HeadingPIDController(
            PIDGains(kp=0.0, ki=0.0, kd=1.0, derivative_filter_tau=0.0),
            output_min=-100.0,
            output_max=100.0,
        )
        # Heading steadily rotates past +180 deg into -179 deg while target stays at 0
        pid.update(setpoint=0.0, measurement=math.radians(179.0), dt=0.1)
        out = pid.update(setpoint=0.0, measurement=math.radians(-179.0), dt=0.1)
        # Angular step is 2 deg in 0.1 s -> ~0.349 rad/s, NOT ~62 rad/s
        assert abs(out) < 1.0


# ---------------------------------------------------------------------------
# T200ThrusterMixer tests
# ---------------------------------------------------------------------------


class TestT200ThrusterMixer:
    def test_neutral_command(self) -> None:
        mixer = T200ThrusterMixer()
        left, right = mixer.mix(0.0, 0.0)
        assert left == pytest.approx(1500.0)
        assert right == pytest.approx(1500.0)

    def test_pure_surge_symmetry(self) -> None:
        mixer = T200ThrusterMixer()
        left_fwd, right_fwd = mixer.mix(0.6, 0.0)
        assert left_fwd == pytest.approx(right_fwd)
        assert 1525.0 < left_fwd < 1900.0

        left_rev, right_rev = mixer.mix(-0.6, 0.0)
        assert left_rev == pytest.approx(right_rev)
        assert 1100.0 < left_rev < 1475.0
        # Symmetric distance from neutral
        assert (left_fwd - 1500.0) == pytest.approx(1500.0 - left_rev)

    def test_pure_yaw_differential(self) -> None:
        mixer = T200ThrusterMixer()
        # Positive yaw = CCW turn -> starboard (right) forward, port (left) reverse
        left, right = mixer.mix(0.0, 0.5)
        assert right > 1525.0
        assert left < 1475.0
        assert (right - 1500.0) == pytest.approx(1500.0 - left)

    def test_desaturation_preserves_yaw_authority(self) -> None:
        mixer = T200ThrusterMixer(MixerConfig(pwm_deadband=0.0))
        # Surge saturated at 1.0 with yaw=0.4 -> raw (0.6, 1.4) -> desaturated (0.2, 1.0)
        left, right = mixer.mix(1.0, 0.4)
        assert right == pytest.approx(1900.0)
        # Differential should equal 2 * 0.4 * 400 = 320 us (NOT halved to 160 us)
        assert (right - left) == pytest.approx(320.0)

        # Reverse saturation: surge=-1.0, yaw=0.4 -> raw (-1.4, -0.6) -> desaturated (-1.0, -0.2)
        left_r, right_r = mixer.mix(-1.0, 0.4)
        assert left_r == pytest.approx(1100.0)
        assert (right_r - left_r) == pytest.approx(320.0)

    def test_deadband_handling(self) -> None:
        mixer = T200ThrusterMixer(MixerConfig(pwm_deadband=25.0, command_deadband=0.01))
        # Tiny command inside command_deadband snaps to exact neutral
        assert mixer.mix(0.005, 0.0) == (1500.0, 1500.0)
        # Small command outside command_deadband jumps past ESC deadband [1475, 1525]
        left, right = mixer.mix(0.05, 0.0)
        assert left > 1525.0
        assert right > 1525.0

    def test_slew_rate_limiting(self) -> None:
        cfg = MixerConfig(max_slew_rate_us_per_s=800.0)
        mixer = T200ThrusterMixer(cfg)
        # Starting at 1500 us, step to full forward (1900 us) with dt=0.1 -> max delta = 80 us
        left, right = mixer.mix(1.0, 0.0, dt=0.1)
        assert left == pytest.approx(1580.0)
        assert right == pytest.approx(1580.0)

        # After 4 more 0.1 s steps (total 0.5 s -> 400 us), should reach 1900 us
        for _ in range(4):
            left, right = mixer.mix(1.0, 0.0, dt=0.1)
        assert left == pytest.approx(1900.0)
        assert right == pytest.approx(1900.0)

    def test_battery_voltage_compensation(self) -> None:
        mixer = T200ThrusterMixer()
        l_nom, r_nom = mixer.mix(0.5, 0.0, battery_voltage=16.0)
        l_low, r_low = mixer.mix(0.5, 0.0, battery_voltage=14.0)
        # Lower battery voltage should command higher PWM to maintain thrust
        assert l_low > l_nom
        assert r_low > r_nom

    def test_estimate_thrust_kgf_curve(self) -> None:
        # Deadband returns exact zero
        for pwm in (1475.0, 1500.0, 1525.0):
            assert estimate_thrust_kgf(pwm, 16.0) == 0.0

        # Max forward at 16V is ~5.1 kgf
        t_max_fwd = T200ThrusterMixer.estimate_thrust_kgf(1900.0, 16.0)
        assert t_max_fwd == pytest.approx(5.1, abs=0.1)

        # Max reverse at 16V is negative and smaller in magnitude than forward
        t_max_rev = estimate_thrust_kgf(1100.0, 16.0)
        assert -4.2 <= t_max_rev <= -3.8
        assert abs(t_max_rev) < t_max_fwd

        # Monotonic with PWM and voltage
        assert estimate_thrust_kgf(1750.0, 16.0) > estimate_thrust_kgf(1600.0, 16.0) > 0.0
        assert estimate_thrust_kgf(1900.0, 16.0) > estimate_thrust_kgf(1900.0, 12.0) > 0.0


# ---------------------------------------------------------------------------
# USVSimulator & Closed-Loop Control tests
# ---------------------------------------------------------------------------


class TestUSVSimulatorAndClosedLoop:
    def test_open_loop_straight_line_reaches_steady_state(self) -> None:
        sim = USVSimulator()
        dt = 0.05
        for _ in range(200):
            state = sim.step(1700.0, 1700.0, dt)

        assert state.x > 5.0
        assert abs(state.y) < 1e-6
        assert abs(state.yaw) < 1e-6
        assert state.surge_vel > 0.5
        assert state.battery_v < 16.0

    def test_open_loop_differential_yaw_direction(self) -> None:
        sim = USVSimulator()
        # Starboard > port produces positive (CCW) yaw
        for _ in range(20):
            state = sim.step(1400.0, 1600.0, 0.05)
        assert state.yaw > 0.0
        assert state.yaw_rate > 0.0

    def test_current_and_wave_disturbance_affect_state(self) -> None:
        params = USVParams(
            current_vx=0.2,
            current_vy=-0.3,
            wave_force_amp=2.0,
            wave_torque_amp=0.5,
        )
        sim = USVSimulator(params=params)
        for _ in range(100):
            state = sim.step(1500.0, 1500.0, 0.05)
        # Vehicle drifts with current and oscillates under waves
        assert state.x > 0.5
        assert state.y < -1.0
        assert abs(state.yaw) > 0.0

    def test_closed_loop_heading_tracking_across_pi_boundary(self) -> None:
        sim = USVSimulator(initial_state=USVState(yaw=math.radians(170.0)))
        heading_pid = HeadingPIDController(
            PIDGains(kp=1.4, ki=0.1, kd=0.5, derivative_filter_tau=0.05),
            output_min=-1.0,
            output_max=1.0,
        )
        mixer = T200ThrusterMixer(MixerConfig(max_slew_rate_us_per_s=1200.0))

        target_yaw = math.radians(-170.0)  # +20 deg CCW across +-180 deg
        dt = 0.05
        yaws: list[float] = []
        for _ in range(200):
            yaw_cmd = heading_pid.update(target_yaw, sim.state.yaw, dt)
            l_pwm, r_pwm = mixer.mix(
                surge=0.0,
                yaw=yaw_cmd,
                dt=dt,
                battery_voltage=sim.state.battery_v,
            )
            state = sim.step(l_pwm, r_pwm, dt)
            yaws.append(state.yaw)

        final_err = abs(wrap_angle(target_yaw - sim.state.yaw))
        assert final_err < math.radians(2.0)
        # Ensure it took the short path across +-180 deg, never passing near 0 rad
        assert all(abs(y) > math.radians(120.0) for y in yaws)

    def test_closed_loop_waypoint_tracking(self) -> None:
        params = USVParams(current_vx=0.05, current_vy=-0.05)
        sim = USVSimulator(initial_state=USVState(x=0.0, y=0.0, yaw=0.0), params=params)

        surge_pid = PIDController(
            PIDGains(kp=0.5, ki=0.05, kd=0.1, derivative_filter_tau=0.05),
            output_min=0.0,
            output_max=0.7,
        )
        heading_pid = HeadingPIDController(
            PIDGains(kp=1.5, ki=0.05, kd=0.45, derivative_filter_tau=0.05),
            output_min=-0.8,
            output_max=0.8,
        )
        mixer = T200ThrusterMixer(MixerConfig(max_slew_rate_us_per_s=1000.0))

        target_x, target_y = 12.0, 8.0
        dt = 0.05
        min_dist = float("inf")

        for _ in range(600):
            dx = target_x - sim.state.x
            dy = target_y - sim.state.y
            dist = math.hypot(dx, dy)
            min_dist = min(min_dist, dist)
            if dist < 0.4:
                break

            desired_yaw = math.atan2(dy, dx)
            heading_err = wrap_angle(desired_yaw - sim.state.yaw)

            yaw_cmd = heading_pid.update(desired_yaw, sim.state.yaw, dt)
            # Slow down surge when heading error is large
            alignment = max(0.0, math.cos(heading_err))
            surge_cmd = surge_pid.update(dist, 0.0, dt) * alignment

            l_pwm, r_pwm = mixer.mix(
                surge=surge_cmd,
                yaw=yaw_cmd,
                dt=dt,
                battery_voltage=sim.state.battery_v,
            )
            sim.step(l_pwm, r_pwm, dt)

        assert min_dist < 0.5
