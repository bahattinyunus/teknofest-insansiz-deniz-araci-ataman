"""End-to-End Closed-Loop TEKNOFEST 2026 V1.2 3-Course Kamikaze Mission Simulator for SUNGUR-D."""

from __future__ import annotations

from datetime import datetime, timedelta, timezone
import math
from pathlib import Path
import sys
import numpy as np

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src"))

from ida_control import (
    HeadingPIDController,
    PIDController,
    PIDGains,
    T200ThrusterMixer,
    USVSimulator,
    estimate_thrust_kgf,
)
from ida_logger import CompetitionDataLogger, TelemetryRecord, validate_telemetry_csv
from ida_mission import CoursePhase, Teknofest2026Config, Teknofest2026MissionFSM
from ida_navigation import Costmap2D, EnhancedAStarPlanner, LOSGuidance, LocalENUProjector
from ida_perception import DetectedBuoy, TargetColor


def run_full_simulation(output_csv: Path | None = None) -> dict:
    """Run closed-loop Parkur-1 -> Parkur-2 -> Parkur-3 Kamikaze simulation & export compliant CSV."""
    projector = LocalENUProjector(origin_lat=40.7225000, origin_lon=29.8142000)

    config = Teknofest2026Config(
        parkur1_waypoints=[(12.0, 2.0), (24.0, -2.0)],
        parkur2_waypoints=[(36.0, 1.5), (48.0, 0.0)],
        parkur3_search_point=(58.0, 0.0),
        use_uav_relay=False,
        assigned_target_color=TargetColor.RED,
        waypoint_acceptance_radius_m=2.0,
        kamikaze_contact_radius_m=1.2,
        ts3_confirm_frames=3,
    )

    yellow_obstacles = [(30.0, 0.5), (42.0, -0.4)]
    parkur3_buoys = [
        DetectedBuoy("target_black", x_m=60.0, y_m=-5.0, confidence=0.92, measured_diameter_m=0.64, target_color=TargetColor.BLACK),
        DetectedBuoy("target_red", x_m=61.0, y_m=0.5, confidence=0.96, measured_diameter_m=0.64, target_color=TargetColor.RED),
        DetectedBuoy("target_green", x_m=60.0, y_m=5.5, confidence=0.93, measured_diameter_m=0.64, target_color=TargetColor.GREEN),
    ]

    fsm = Teknofest2026MissionFSM(config)
    fsm.upload_mission(target_color=TargetColor.RED)
    fsm.start_mission_wireless(current_time_s=0.0)

    sim = USVSimulator()
    costmap = Costmap2D(width_m=80.0, height_m=30.0, resolution=0.5, origin_x=-5.0, origin_y=-15.0)
    planner = EnhancedAStarPlanner(costmap)
    guidance = LOSGuidance(lookahead_m=3.5, cruise_speed_mps=1.5)
    pid_speed = PIDController(PIDGains(kp=0.9, ki=0.2, kd=0.05), output_min=-1.0, output_max=1.0)
    pid_yaw = HeadingPIDController(PIDGains(kp=1.4, ki=0.05, kd=0.25), output_min=-1.0, output_max=1.0)
    mixer = T200ThrusterMixer()

    logger = CompetitionDataLogger(REPO_ROOT / "docs" / "reports", run_id="sim_001")
    if output_csv is not None:
        logger.telemetry_csv_path = output_csv

    dt = 0.1
    t0_utc = datetime(2026, 8, 21, 9, 0, 0, tzinfo=timezone.utc)
    path = [(0.0, 0.0), config.parkur1_waypoints[0]]
    visited_phases = [fsm.phase.value]

    for step_idx in range(1500):
        t = step_idx * dt
        s = sim.state
        rx, ry, ryaw, rv = s.x, s.y, s.yaw, s.surge_vel

        detections = [b for b in parkur3_buoys if math.hypot(b.x_m - rx, b.y_m - ry) <= 20.0]

        prev_phase = fsm.phase
        phase = fsm.step(t, (rx, ry), s.battery_v, detections=detections)
        if phase != prev_phase:
            visited_phases.append(phase.value)
        if phase in (CoursePhase.MANUAL_RETURN, CoursePhase.E_STOP):
            break

        if step_idx % 5 == 0 and fsm.active_target_xy is not None:
            costmap.clear_dynamic_layer()
            obs_pts = []
            for ox, oy in yellow_obstacles:
                if math.hypot(ox - rx, oy - ry) <= 22.0:
                    obs_pts.append((ox, oy))
            for b in detections:
                exempt = fsm.kamikaze_exempt_xy
                if exempt is not None and math.hypot(b.x_m - exempt[0], b.y_m - exempt[1]) <= 0.9:
                    continue
                obs_pts.append((b.x_m, b.y_m))
            if obs_pts:
                costmap.update_dynamic_obstacles(obs_pts, clear_existing=True)
            costmap.update_master_grid()
            res = planner.plan((rx, ry), fsm.active_target_xy)
            if res.success and res.path:
                path = res.path
            else:
                path = [(rx, ry), fsm.active_target_xy]

        sp = guidance.compute((rx, ry), ryaw, path)
        surge_cmd = pid_speed.update(sp.speed_setpoint_mps, rv, dt)
        yaw_cmd = pid_yaw.update(sp.heading_setpoint_rad, ryaw, dt)
        left_pwm, right_pwm = mixer.mix(surge_cmd, yaw_cmd, dt=dt, battery_voltage=s.battery_v)
        sim.step(left_pwm, right_pwm, dt)

        left_n = estimate_thrust_kgf(left_pwm, s.battery_v) * 9.80665
        right_n = estimate_thrust_kgf(right_pwm, s.battery_v) * 9.80665

        if step_idx % 5 == 0:
            lat, lon = projector.enu_to_geo(rx, ry)
            ts_iso = (t0_utc + timedelta(seconds=t)).strftime("%Y-%m-%dT%H:%M:%SZ")
            logger.log_telemetry(
                TelemetryRecord(
                    timestamp=ts_iso,
                    latitude=lat,
                    longitude=lon,
                    ground_speed=rv,
                    roll=0.0,
                    pitch=0.0,
                    heading=math.degrees(ryaw) % 360.0,
                    speed_setpoint=sp.speed_setpoint_mps,
                    heading_setpoint=math.degrees(sp.heading_setpoint_rad) % 360.0,
                    thrust_left_n=left_n,
                    thrust_right_n=right_n,
                    voltage=s.battery_v,
                    current=max(2.0, 0.35 * (abs(left_n) + abs(right_n))),
                    mission_state=phase.value,
                )
            )
            if step_idx % 20 == 0:
                logger.log_costmap(ts_iso, np.asarray(costmap.master_grid, dtype=np.uint8))

    saved_csv = logger.flush()
    validation_errors = validate_telemetry_csv(saved_csv)

    return {
        "final_phase": fsm.phase.value,
        "target_engaged": fsm.target_engaged,
        "visited_phases": visited_phases,
        "sim_time_s": round(sim.time, 2),
        "csv_path": saved_csv,
        "validation_errors": validation_errors,
    }


if __name__ == "__main__":
    result = run_full_simulation(output_csv=REPO_ROOT / "docs" / "reports" / "sim_telemetry_001.csv")
    print("=== SUNGUR-D Closed-Loop TEKNOFEST 2026 3-Course Mission Simulation ===")
    for k, v in result.items():
        print(f"  {k}: {v}")
    if result["validation_errors"] or not result["target_engaged"]:
        sys.exit(1)
