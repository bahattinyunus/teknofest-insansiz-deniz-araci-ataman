"""End-to-end closed-loop integration tests for SUNGUR-D hybrid autonomy."""

from __future__ import annotations

import math
from pathlib import Path
import subprocess
import sys

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
SCRIPTS_DIR = REPO_ROOT / "scripts"
for _p in (SRC_DIR, SCRIPTS_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from ida_control import USVParams, USVSimulator, USVState, wrap_angle
from ida_mission import (
    AutonomyMode,
    BuoyGate,
    DockingTarget,
    Geofence,
    HybridAutonomyConfig,
    HybridAutonomyController,
    SafetyLimits,
)
from ida_navigation import Costmap2D
from run_full_mission_sim import (
    run_mission_simulation,
    simulate_buoy_detections,
    simulate_lidar_scan,
)


def test_parkur1_geometric_gate_and_warm_costmap() -> None:
    """Parkur 1 clears buoy gates with noisy LiDAR while warming Costmap2D in background."""
    rng = np.random.default_rng(7)
    gates = [
        BuoyGate(left_buoy=(12.0, 3.0), right_buoy=(12.0, -3.0), name="G1"),
        BuoyGate(left_buoy=(24.0, 4.5), right_buoy=(24.0, -1.5), name="G2"),
    ]
    ahead_obstacles = [(34.0, 0.5, 1.3), (38.0, -3.0, 1.2)]
    all_circles = [
        (g.left_buoy[0], g.left_buoy[1], 0.35) for g in gates
    ] + [
        (g.right_buoy[0], g.right_buoy[1], 0.35) for g in gates
    ] + ahead_obstacles

    costmap = Costmap2D(
        width_m=60.0,
        height_m=30.0,
        resolution=0.5,
        origin_x=-5.0,
        origin_y=-15.0,
        robot_radius=0.6,
        inflation_radius=2.0,
    )
    controller = HybridAutonomyController(
        costmap=costmap,
        config=HybridAutonomyConfig(
            buoy_frame="body",
            watchdog_limits=SafetyLimits(
                collision_distance_m=0.6,
                geofence=Geofence(center_x=25.0, center_y=0.0, max_radius_m=80.0),
            ),
        ),
        initial_mode=AutonomyMode.GEOMETRIC_GATE,
    )
    controller.set_goal((30.0, 1.0))

    sim = USVSimulator(initial_state=USVState(x=2.0, y=0.0, yaw=0.0, battery_v=16.0))
    cleared = [False, False]
    max_warm_cells = 0

    for _ in range(300):
        state = sim.state
        scan = simulate_lidar_scan(state, all_circles, rng=rng, num_glint_outliers=5)
        buoys = simulate_buoy_detections(state, gates, rng=rng)
        tick = controller.step(state, scan, buoys, dt=0.1)

        assert tick.mode == AutonomyMode.GEOMETRIC_GATE
        assert tick.watchdog_ok
        max_warm_cells = max(max_warm_cells, tick.warm_costmap_cells)

        sim.step(tick.left_pwm, tick.right_pwm, dt=0.1)
        for i, g in enumerate(gates):
            if not cleared[i] and sim.state.x >= g.midpoint[0] and abs(sim.state.y - g.midpoint[1]) <= g.width_m * 0.5:
                cleared[i] = True
        if all(cleared):
            break

    assert all(cleared), f"Expected both gates cleared, got {cleared}"
    assert max_warm_cells > 0, "Costmap2D must be warmed in the background during GEOMETRIC_GATE"


def test_parkur1_to_parkur2_handoff_avoids_obstacles() -> None:
    """Seamless Parkur 1 -> Parkur 2 handoff uses warm costmap + Enhanced A* + DWA with zero collisions."""
    rng = np.random.default_rng(19)
    gates = [
        BuoyGate(left_buoy=(12.0, 3.0), right_buoy=(12.0, -3.0), name="G1"),
    ]
    obstacles = [
        (24.0, 0.0, 1.4),
        (32.0, 4.2, 1.3),
        (33.0, -4.5, 1.3),
        (41.0, 0.5, 1.4),
    ]
    all_circles = [
        (12.0, 3.0, 0.35),
        (12.0, -3.0, 0.35),
        *obstacles,
    ]
    goal = (52.0, 0.0)

    costmap = Costmap2D(
        width_m=70.0,
        height_m=30.0,
        resolution=0.5,
        origin_x=-5.0,
        origin_y=-15.0,
        robot_radius=0.85,
        inflation_radius=2.2,
    )
    controller = HybridAutonomyController(
        costmap=costmap,
        config=HybridAutonomyConfig(
            buoy_frame="body",
            watchdog_limits=SafetyLimits(
                collision_distance_m=0.65,
                geofence=Geofence(center_x=30.0, center_y=0.0, max_radius_m=80.0),
            ),
        ),
        initial_mode=AutonomyMode.GEOMETRIC_GATE,
    )
    controller.set_goal(goal)

    sim = USVSimulator(initial_state=USVState(x=2.0, y=0.0, yaw=0.0, battery_v=16.0))
    handed_off = False
    warm_at_handoff = 0
    reached_goal = False
    min_clearance = math.inf
    saw_astar_path = False

    for _ in range(550):
        state = sim.state
        if not handed_off and state.x >= 12.5:
            handed_off = True
            warm_at_handoff = controller.warm_costmap_cells
            controller.set_mode(AutonomyMode.COSTMAP_ASTAR, goal=goal)

        scan = simulate_lidar_scan(state, all_circles, rng=rng, num_glint_outliers=4)
        buoys = simulate_buoy_detections(state, gates, rng=rng)
        tick = controller.step(state, scan, buoys, dt=0.1)

        assert tick.mode != AutonomyMode.EMERGENCY_STOP
        if handed_off and tick.active_path:
            saw_astar_path = True

        next_state = sim.step(tick.left_pwm, tick.right_pwm, dt=0.1)
        clearance = min(
            math.hypot(next_state.x - ox, next_state.y - oy) - r - 0.45
            for ox, oy, r in all_circles
        )
        min_clearance = min(min_clearance, clearance)

        if math.hypot(next_state.x - goal[0], next_state.y - goal[1]) <= 2.0:
            reached_goal = True
            break

    assert handed_off, "Failed to reach Parkur 1 -> Parkur 2 handoff"
    assert warm_at_handoff > 0, "Costmap should already be warm at Parkur 1 -> Parkur 2 handoff"
    assert saw_astar_path, "Enhanced A* should produce an active path in COSTMAP_ASTAR mode"
    assert reached_goal, "USV failed to reach Parkur 2 exit goal"
    assert min_clearance > 0.0, f"Collision occurred in Parkur 2 (min clearance {min_clearance:.2f} m)"


def test_parkur3_precision_docking_convergence() -> None:
    """Parkur 3 precision docking converges to dock bay, aligns heading, and stops smoothly."""
    dock = DockingTarget(
        position=(20.0, 2.0),
        dock_heading_rad=0.0,
        approach_distance_m=5.0,
        approach_speed_mps=0.75,
        docking_speed_mps=0.35,
        acceptance_radius_m=0.6,
        bay_id="BAY-TEST",
    )
    controller = HybridAutonomyController(
        config=HybridAutonomyConfig(
            watchdog_limits=SafetyLimits(
                geofence=Geofence(center_x=10.0, center_y=0.0, max_radius_m=50.0)
            )
        ),
        initial_mode=AutonomyMode.PRECISION_DOCKING,
    )
    controller.set_dock_target(dock)

    sim = USVSimulator(
        initial_state=USVState(x=8.0, y=-1.5, yaw=0.25, surge_vel=0.6, battery_v=16.0),
        params=USVParams(current_vx=0.02, current_vy=-0.01),
    )

    docked = False
    for _ in range(450):
        tick = controller.step(sim.state, lidar_scan=None, buoy_detections=None, dt=0.1)
        assert tick.mode == AutonomyMode.PRECISION_DOCKING
        sim.step(tick.left_pwm, tick.right_pwm, dt=0.1)
        if tick.docked:
            docked = True
            break

    dist_err = math.hypot(sim.state.x - dock.position[0], sim.state.y - dock.position[1])
    heading_err = abs(wrap_angle(dock.dock_heading_rad - sim.state.yaw))

    assert docked, f"Docking did not converge (dist={dist_err:.2f}m, heading={heading_err:.2f}rad)"
    assert dist_err <= 0.65
    assert heading_err <= 0.25
    assert abs(sim.state.surge_vel) <= 0.2


def test_geometric_gate_reflex_and_watchdog_estop() -> None:
    """Close-range forward obstacle triggers reflex; critical battery triggers EMERGENCY_STOP."""
    rng = np.random.default_rng(3)
    controller = HybridAutonomyController(
        config=HybridAutonomyConfig(
            reflex_distance_m=2.5,
            persistence_min_hits=2,
            watchdog_limits=SafetyLimits(collision_distance_m=0.5),
        ),
        initial_mode=AutonomyMode.GEOMETRIC_GATE,
    )
    controller.set_goal((20.0, 0.0))

    # Place a close obstacle 1.6 m ahead on port (+y) side
    state = USVState(x=0.0, y=0.0, yaw=0.0, surge_vel=1.0, battery_v=16.0)
    obstacles = [(1.6, 0.4, 0.3)]
    tick = None
    for _ in range(3):
        scan = simulate_lidar_scan(state, obstacles, rng=rng, num_glint_outliers=0, noise_std_m=0.01)
        tick = controller.step(state, scan, buoy_detections=None, dt=0.1)

    assert tick is not None
    assert tick.reflex_active, "Expected close-range safety reflex to activate"
    # Obstacle on port (+y) -> steer starboard (left_pwm > right_pwm)
    assert tick.left_pwm > tick.right_pwm

    # Critical 4S LiPo battery voltage triggers EMERGENCY_STOP with neutral PWM
    low_batt_state = USVState(x=0.0, y=0.0, yaw=0.0, surge_vel=0.5, battery_v=12.8)
    estop_tick = controller.step(low_batt_state, lidar_scan=None, buoy_detections=None, dt=0.1)
    assert estop_tick.mode == AutonomyMode.EMERGENCY_STOP
    assert not estop_tick.watchdog_ok
    assert estop_tick.left_pwm == pytest.approx(1500.0)
    assert estop_tick.right_pwm == pytest.approx(1500.0)


def test_full_mission_sim_function_and_cli(tmp_path: Path) -> None:
    """Full 3-parkur mission simulation passes both via direct call and CLI subprocess."""
    report = run_mission_simulation(max_steps=1600, seed=42)
    assert report.mission_success is True
    assert report.collisions == 0
    assert report.gates_cleared == report.total_gates
    assert report.handoff_p1_p2_step is not None
    assert report.handoff_p2_p3_step is not None
    assert report.warm_cells_at_handoff > 0
    assert report.min_obstacle_clearance_m > 0.0

    plot_path = tmp_path / "sim_report.png"
    csv_path = tmp_path / "sim_telemetry.csv"
    cmd = [
        sys.executable,
        str(REPO_ROOT / "scripts" / "run_full_mission_sim.py"),
        "--no-show",
        "--steps",
        "1600",
        "--output-plot",
        str(plot_path),
        "--output-csv",
        str(csv_path),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    assert proc.returncode == 0, f"CLI failed:\nSTDOUT:\n{proc.stdout}\nSTDERR:\n{proc.stderr}"
    assert "Mission Success          : PASS" in proc.stdout
    assert "Collisions               : 0" in proc.stdout
    assert plot_path.exists() and plot_path.stat().st_size > 1000
    assert csv_path.exists() and csv_path.stat().st_size > 100
