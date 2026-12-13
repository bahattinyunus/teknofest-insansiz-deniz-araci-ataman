"""Comprehensive unit tests for SUNGUR-D mission autonomy, watchdog, profiles, and telemetry CLI."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys

import pytest

from ida_mission import (
    AutonomousDockingMission,
    BuoyChannelMission,
    BuoyGate,
    DockingTarget,
    DynamicObstacle,
    Geofence,
    MissionState,
    MissionStateMachine,
    ObstacleAvoidanceMission,
    SafetyLimits,
    SafetyWatchdog,
    TelemetrySnapshot,
    Waypoint,
    build_autonomous_docking_mission,
    build_buoy_channel_mission,
    build_obstacle_avoidance_mission,
)


# ---------------------------------------------------------------------------
# State Machine Transitions & Guard Conditions
# ---------------------------------------------------------------------------


class TestMissionStateMachine:
    def test_all_required_states_exist(self) -> None:
        expected = {
            "STANDBY",
            "SEARCHING",
            "NAVIGATION",
            "OBSTACLE_AVOIDANCE",
            "MISSION_TASK",
            "RETURNING",
            "COMPLETED",
            "EMERGENCY_STOP",
        }
        assert {state.name for state in MissionState} == expected

    def test_full_nominal_mission_lifecycle(self) -> None:
        fsm = MissionStateMachine()
        assert fsm.state == MissionState.STANDBY

        # STANDBY -> SEARCHING
        act = fsm.step(TelemetrySnapshot(timestamp=1.0, mission_started=True))
        assert act.state == MissionState.SEARCHING
        assert act.command == "SCAN_AREA"

        # SEARCHING -> NAVIGATION
        act = fsm.step(TelemetrySnapshot(timestamp=2.0, target_acquired=True))
        assert act.state == MissionState.NAVIGATION
        assert act.command == "FOLLOW_PATH"

        # NAVIGATION -> OBSTACLE_AVOIDANCE
        act = fsm.step(
            TelemetrySnapshot(
                timestamp=3.0,
                obstacle_detected=True,
                min_obstacle_distance_m=3.0,
            )
        )
        assert act.state == MissionState.OBSTACLE_AVOIDANCE
        assert act.command == "AVOID_OBSTACLE"

        # OBSTACLE_AVOIDANCE -> NAVIGATION (resumes pre-avoidance state)
        act = fsm.step(TelemetrySnapshot(timestamp=4.0, obstacle_detected=False))
        assert act.state == MissionState.NAVIGATION

        # NAVIGATION -> MISSION_TASK
        act = fsm.step(TelemetrySnapshot(timestamp=5.0, at_task_zone=True))
        assert act.state == MissionState.MISSION_TASK
        assert act.command == "EXECUTE_TASK"

        # MISSION_TASK -> RETURNING (task done & all waypoints reached)
        act = fsm.step(
            TelemetrySnapshot(
                timestamp=6.0,
                task_completed=True,
                all_waypoints_reached=True,
            )
        )
        assert act.state == MissionState.RETURNING
        assert act.command == "RETURN_TO_HOME"

        # RETURNING -> COMPLETED
        act = fsm.step(TelemetrySnapshot(timestamp=7.0, at_home=True))
        assert act.state == MissionState.COMPLETED
        assert act.max_speed_mps == 0.0

        # Verify transition history audit log
        visited = [t.to_state for t in fsm.history]
        assert visited == [
            MissionState.SEARCHING,
            MissionState.NAVIGATION,
            MissionState.OBSTACLE_AVOIDANCE,
            MissionState.NAVIGATION,
            MissionState.MISSION_TASK,
            MissionState.RETURNING,
            MissionState.COMPLETED,
        ]

    def test_direct_standby_to_navigation_when_target_known(self) -> None:
        fsm = MissionStateMachine()
        act = fsm.step(
            TelemetrySnapshot(timestamp=0.5, mission_started=True, target_acquired=True)
        )
        assert act.state == MissionState.NAVIGATION

    def test_obstacle_avoidance_resumes_returning_state(self) -> None:
        fsm = MissionStateMachine(initial_state=MissionState.RETURNING)
        fsm.step(
            TelemetrySnapshot(
                timestamp=1.0,
                obstacle_detected=True,
                min_obstacle_distance_m=2.5,
            )
        )
        assert fsm.state == MissionState.OBSTACLE_AVOIDANCE

        fsm.step(TelemetrySnapshot(timestamp=2.0, obstacle_detected=False))
        assert fsm.state == MissionState.RETURNING

    def test_guard_rejects_illegal_transitions(self) -> None:
        fsm = MissionStateMachine()
        assert not fsm.can_transition(MissionState.COMPLETED)
        assert not fsm.transition_to(MissionState.COMPLETED, timestamp=1.0, reason="illegal")
        assert fsm.state == MissionState.STANDBY
        assert len(fsm.history) == 0

    def test_emergency_stop_latches_until_reset(self) -> None:
        fsm = MissionStateMachine(initial_state=MissionState.NAVIGATION)
        act = fsm.step(TelemetrySnapshot(timestamp=1.0, manual_e_stop=True))
        assert act.state == MissionState.EMERGENCY_STOP
        assert act.command == "CUT_THRUST"
        assert act.max_speed_mps == 0.0

        # Even after telemetry returns healthy, EMERGENCY_STOP stays latched
        act2 = fsm.step(TelemetrySnapshot(timestamp=2.0, mission_started=True))
        assert act2.state == MissionState.EMERGENCY_STOP

        # Explicit operator reset returns to STANDBY
        assert fsm.reset(timestamp=3.0, reason="Cleared by operator")
        assert fsm.state == MissionState.STANDBY


# ---------------------------------------------------------------------------
# Safety Watchdog Tests
# ---------------------------------------------------------------------------


class TestSafetyWatchdog:
    def test_healthy_telemetry_passes(self) -> None:
        watchdog = SafetyWatchdog()
        status = watchdog.evaluate(
            TelemetrySnapshot(
                timestamp=10.0,
                last_heartbeat_s=9.5,
                battery_voltage_v=15.6,
                position=(10.0, -5.0),
                min_obstacle_distance_m=8.0,
            )
        )
        assert status.healthy is True
        assert status.recommended_state is None
        assert status.violations == ()

    def test_4s_lipo_low_voltage_warning_triggers_returning(self) -> None:
        fsm = MissionStateMachine(initial_state=MissionState.NAVIGATION)
        act = fsm.step(TelemetrySnapshot(timestamp=10.0, battery_voltage_v=13.8))
        assert act.state == MissionState.RETURNING
        assert not act.watchdog.healthy
        assert any("Battery low" in v for v in act.watchdog.violations)

    def test_4s_lipo_cutoff_voltage_triggers_emergency_stop(self) -> None:
        fsm = MissionStateMachine(initial_state=MissionState.NAVIGATION)
        act = fsm.step(TelemetrySnapshot(timestamp=10.0, battery_voltage_v=13.1))
        assert act.state == MissionState.EMERGENCY_STOP
        assert not act.watchdog.healthy
        assert any("4S LiPo cutoff" in v for v in act.watchdog.violations)

    def test_heartbeat_timeout_triggers_emergency_stop(self) -> None:
        limits = SafetyLimits(heartbeat_timeout_s=2.0)
        fsm = MissionStateMachine(
            watchdog=SafetyWatchdog(limits),
            initial_state=MissionState.NAVIGATION,
        )
        act = fsm.step(
            TelemetrySnapshot(timestamp=15.0, last_heartbeat_s=12.5, battery_voltage_v=16.0)
        )
        assert act.state == MissionState.EMERGENCY_STOP
        assert any("Heartbeat timeout" in v for v in act.watchdog.violations)

    def test_geofence_soft_and_hard_breaches(self) -> None:
        limits = SafetyLimits(
            geofence=Geofence(center_x=0.0, center_y=0.0, max_radius_m=50.0),
            geofence_hard_margin_m=5.0,
        )
        watchdog = SafetyWatchdog(limits)

        # Soft breach: 52 m from origin (2 m outside) -> RETURNING
        soft_fsm = MissionStateMachine(
            watchdog=watchdog, initial_state=MissionState.NAVIGATION
        )
        soft_act = soft_fsm.step(TelemetrySnapshot(timestamp=1.0, position=(52.0, 0.0)))
        assert soft_act.state == MissionState.RETURNING
        assert any("Geofence soft breach" in v for v in soft_act.watchdog.violations)

        # Hard breach: 56 m from origin (6 m outside >= 5 m hard margin) -> EMERGENCY_STOP
        hard_fsm = MissionStateMachine(
            watchdog=watchdog, initial_state=MissionState.NAVIGATION
        )
        hard_act = hard_fsm.step(TelemetrySnapshot(timestamp=1.0, position=(56.0, 0.0)))
        assert hard_act.state == MissionState.EMERGENCY_STOP
        assert any("Geofence hard breach" in v for v in hard_act.watchdog.violations)

    def test_collision_proximity_triggers_emergency_stop(self) -> None:
        fsm = MissionStateMachine(initial_state=MissionState.OBSTACLE_AVOIDANCE)
        act = fsm.step(
            TelemetrySnapshot(
                timestamp=5.0,
                min_obstacle_distance_m=0.8,
                obstacle_detected=True,
            )
        )
        assert act.state == MissionState.EMERGENCY_STOP
        assert any("Collision proximity" in v for v in act.watchdog.violations)


# ---------------------------------------------------------------------------
# TEKNOFEST Mission Profiles Tests
# ---------------------------------------------------------------------------


class TestMissionProfiles:
    def test_buoy_channel_mission_gate_progression(self) -> None:
        gates = [
            BuoyGate(left_buoy=(0.0, 8.0), right_buoy=(0.0, 12.0), name="GATE-1"),
            BuoyGate(left_buoy=(10.0, 8.0), right_buoy=(10.0, 12.0), name="GATE-2"),
            BuoyGate(left_buoy=(20.0, 8.0), right_buoy=(20.0, 12.0), name="GATE-3"),
        ]
        mission = build_buoy_channel_mission(gates, acceptance_radius_m=1.5)
        assert isinstance(mission, BuoyChannelMission)
        assert len(mission.waypoints) == 3
        assert mission.waypoints[0].x == pytest.approx(0.0)
        assert mission.waypoints[0].y == pytest.approx(10.0)
        assert gates[0].width_m == pytest.approx(4.0)

        # Before reaching GATE-1
        p0 = mission.update((0.0, 0.0))
        assert p0.completed_waypoints == 0
        assert p0.distance_to_current_m == pytest.approx(10.0)
        assert not p0.is_complete

        # Reach GATE-1 within acceptance radius
        p1 = mission.update((0.5, 9.5))
        assert p1.completed_waypoints == 1
        assert p1.current_index == 1
        assert p1.percent_complete == pytest.approx(100.0 / 3.0)

        # Reach GATE-2 and GATE-3
        mission.update((10.0, 10.2))
        p3 = mission.update((19.8, 10.1))
        assert p3.is_complete
        assert p3.percent_complete == pytest.approx(100.0)
        assert mission.current_waypoint is None
        assert mission.remaining_distance((20.0, 10.0)) == pytest.approx(0.0)

        # Reset restarts mission cleanly
        mission.reset()
        assert mission.current_index == 0
        assert not mission.is_complete

    def test_obstacle_avoidance_mission_and_dynamic_prediction(self) -> None:
        obstacles = [
            DynamicObstacle(
                position=(10.0, 0.0),
                velocity=(0.0, 1.0),
                radius_m=1.0,
                obstacle_id="DRIFT-1",
            )
        ]
        mission = build_obstacle_avoidance_mission(
            waypoint_coords=[(5.0, 0.0), (15.0, 0.0), (25.0, 0.0)],
            obstacles=obstacles,
            acceptance_radius_m=1.0,
            safety_margin_m=2.0,
        )
        assert isinstance(mission, ObstacleAvoidanceMission)

        # At t=0 obstacle is at (10, 0) with radius 1.0 -> clearance from (8, 0) is 1.0 m <= 2.0 m
        assert mission.nearest_obstacle_distance((8.0, 0.0)) == pytest.approx(1.0)
        assert mission.has_obstacle_within((8.0, 0.0))

        # At dt=5s obstacle moves to (10, 5) -> clearance from (8, 0) is sqrt(29) - 1 > 2.0 m
        assert not mission.has_obstacle_within((8.0, 0.0), dt_s=5.0)
        assert obstacles[0].predict_position(5.0) == pytest.approx((10.0, 5.0))

        # Waypoint progression
        p1 = mission.update((5.2, 0.0))
        assert p1.completed_waypoints == 1
        assert mission.remaining_distance((5.2, 0.0)) == pytest.approx(19.8)

    def test_autonomous_docking_mission_two_stage_and_alignment(self) -> None:
        target = DockingTarget(
            position=(20.0, 10.0),
            dock_heading_rad=0.0,
            approach_distance_m=5.0,
            approach_speed_mps=0.8,
            docking_speed_mps=0.3,
            acceptance_radius_m=0.5,
            bay_id="BAY-A",
        )
        mission = build_autonomous_docking_mission(target, staging_acceptance_radius_m=1.0)
        assert isinstance(mission, AutonomousDockingMission)
        assert len(mission.waypoints) == 2

        # Staging waypoint should be 5 m behind dock along heading 0 -> (15, 10)
        assert mission.waypoints[0].x == pytest.approx(15.0)
        assert mission.waypoints[0].y == pytest.approx(10.0)
        assert mission.waypoints[1].target_speed_mps == pytest.approx(0.3)
        assert mission.waypoints[1].is_task_waypoint is True
        assert not mission.is_in_final_approach

        # Reach approach staging point
        mission.update((15.2, 10.1))
        assert mission.is_in_final_approach

        # Check heading alignment & docking completion
        assert not mission.is_docked((20.0, 10.0), heading_rad=math.pi / 2.0)
        assert mission.is_docked((20.1, 10.1), heading_rad=0.05)

        final_progress = mission.update((20.1, 10.1))
        assert final_progress.is_complete


# ---------------------------------------------------------------------------
# Telemetry Viewer Headless CLI Smoke Test
# ---------------------------------------------------------------------------


def test_telemetry_viewer_headless_cli(tmp_path: Path) -> None:
    repo_root = Path(__file__).resolve().parents[1]
    script = repo_root / "scripts" / "telemetry_viewer.py"
    csv_input = repo_root / "docs" / "reports" / "sim_telemetry_001.csv"
    png_output = tmp_path / "telemetry_out.png"

    result = subprocess.run(
        [
            sys.executable,
            str(script),
            "--input",
            str(csv_input),
            "--output",
            str(png_output),
            "--no-show",
        ],
        capture_output=True,
        text=True,
        check=False,
    )
    assert result.returncode == 0, result.stderr
    assert "Estimated Energy" in result.stdout
    assert "Min Voltage" in result.stdout
    assert png_output.exists()
    assert png_output.stat().st_size > 0
