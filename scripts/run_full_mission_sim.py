#!/usr/bin/env python3
"""End-to-end closed-loop 3-parkur TEKNOFEST IDA simulation for SUNGUR-D.

Simulates the full autonomous mission stack:
- Parkur 1 (GEOMETRIC_GATE): Red/green buoy channel with EMA gate tracking,
  PID control, noisy LiDAR with wave-glint outliers, and background warm
  Costmap2D population.
- Parkur 2 (COSTMAP_ASTAR): Seamless handoff to the already-warm Costmap2D +
  Enhanced A* + DWA local obstacle avoidance through static and dynamic
  obstacles.
- Parkur 3 (PRECISION_DOCKING): Low-speed precision docking approach with
  heading alignment and smooth stop.
"""

from __future__ import annotations

import argparse
import csv
from dataclasses import dataclass, field
import math
from pathlib import Path
import sys
from typing import Sequence

import numpy as np

# Allow direct execution as `python scripts/run_full_mission_sim.py`
REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from ida_control import USVParams, USVSimulator, USVState, wrap_angle
from ida_mission import (
    AutonomyMode,
    BuoyGate,
    DockingTarget,
    DynamicObstacle,
    Geofence,
    HybridAutonomyConfig,
    HybridAutonomyController,
    SafetyLimits,
)
from ida_navigation import Costmap2D
from ida_perception import BuoyDetection, LidarScan


@dataclass
class MissionScenario:
    """3-parkur TEKNOFEST IDA arena layout."""

    gates: list[BuoyGate]
    static_obstacles: list[tuple[float, float, float]]  # (x, y, radius_m)
    dynamic_obstacles: list[DynamicObstacle]
    parkur2_goal: tuple[float, float]
    dock_target: DockingTarget
    start_state: USVState = field(
        default_factory=lambda: USVState(x=2.0, y=0.0, yaw=0.0, battery_v=16.0)
    )


@dataclass
class TelemetryRecord:
    """Single simulation tick telemetry record."""

    step: int
    time_s: float
    mode: str
    x: float
    y: float
    yaw_rad: float
    surge_vel: float
    yaw_rate: float
    left_pwm: float
    right_pwm: float
    battery_v: float
    warm_costmap_cells: int
    min_clearance_m: float
    watchdog_ok: bool


@dataclass
class MissionSimReport:
    """Scorecard and telemetry output of a full 3-parkur mission simulation."""

    mission_success: bool
    gates_cleared: int
    total_gates: int
    min_obstacle_clearance_m: float
    collisions: int
    handoff_p1_p2_step: int | None
    handoff_p2_p3_step: int | None
    warm_cells_at_handoff: int
    total_steps: int
    total_duration_s: float
    final_dock_error_m: float
    final_heading_error_rad: float
    final_speed_mps: float
    telemetry: list[TelemetryRecord]
    scenario: MissionScenario
    costmap: Costmap2D
    last_astar_path: list[tuple[float, float]]


def build_default_scenario() -> MissionScenario:
    """Construct the canonical 3-parkur TEKNOFEST IDA simulation scenario."""
    gates = [
        BuoyGate(left_buoy=(12.0, 3.0), right_buoy=(12.0, -3.0), name="GATE-1"),
        BuoyGate(left_buoy=(24.0, 5.0), right_buoy=(24.0, -1.0), name="GATE-2"),
        BuoyGate(left_buoy=(36.0, 2.0), right_buoy=(36.0, -4.0), name="GATE-3"),
    ]
    static_obstacles = [
        (48.0, -0.5, 1.3),
        (55.0, 4.8, 1.3),
        (57.0, -5.2, 1.3),
        (64.0, 0.8, 1.4),
        (72.0, -3.8, 1.2),
        (73.0, 5.0, 1.2),
    ]
    dynamic_obstacles = [
        DynamicObstacle(
            position=(68.0, 7.0),
            velocity=(0.0, -0.10),
            radius_m=0.9,
            obstacle_id="DYN-1",
        )
    ]
    parkur2_goal = (82.0, 0.0)
    dock_target = DockingTarget(
        position=(94.0, 0.0),
        dock_heading_rad=0.0,
        approach_distance_m=5.0,
        approach_speed_mps=0.75,
        docking_speed_mps=0.35,
        acceptance_radius_m=0.6,
        bay_id="BAY-1",
    )
    return MissionScenario(
        gates=gates,
        static_obstacles=static_obstacles,
        dynamic_obstacles=dynamic_obstacles,
        parkur2_goal=parkur2_goal,
        dock_target=dock_target,
    )


def simulate_lidar_scan(
    state: USVState,
    circles: Sequence[tuple[float, float, float]],
    rng: np.random.Generator,
    num_rays: int = 180,
    range_max: float = 25.0,
    noise_std_m: float = 0.04,
    num_glint_outliers: int = 4,
) -> LidarScan:
    """Vectorized 2D ray-cast LiDAR scan with Gaussian noise and wave-glint outliers."""
    angle_min = -math.pi
    angle_increment = (2.0 * math.pi) / num_rays
    rel_angles = angle_min + np.arange(num_rays, dtype=np.float64) * angle_increment
    world_angles = state.yaw + rel_angles
    dx = np.cos(world_angles)  # (R,)
    dy = np.sin(world_angles)  # (R,)

    ranges = np.full(num_rays, np.inf, dtype=np.float64)

    if circles:
        obs = np.asarray(circles, dtype=np.float64)  # (M, 3)
        ox = obs[:, 0] - state.x  # (M,)
        oy = obs[:, 1] - state.y  # (M,)
        rr = obs[:, 2]  # (M,)

        # Ray-circle intersection for each ray r and circle m:
        # proj = ox*dx + oy*dy; perp2 = (ox^2 + oy^2) - proj^2
        proj = dx[:, None] * ox[None, :] + dy[:, None] * oy[None, :]  # (R, M)
        dist2 = ox[None, :] ** 2 + oy[None, :] ** 2  # (1, M)
        perp2 = dist2 - proj * proj
        r2 = rr[None, :] ** 2
        hit = (proj > 0.0) & (perp2 <= r2)

        if np.any(hit):
            delta = np.sqrt(np.maximum(r2 - perp2, 0.0))
            t_hit = proj - delta
            t_hit = np.where(hit & (t_hit > 0.1) & (t_hit <= range_max), t_hit, np.inf)
            ranges = np.min(t_hit, axis=1)

    valid = np.isfinite(ranges)
    if np.any(valid):
        ranges[valid] = np.clip(
            ranges[valid] + rng.normal(0.0, noise_std_m, size=int(np.sum(valid))),
            0.15,
            range_max,
        )

    # Inject transient wave-glint / spray outlier spikes
    if num_glint_outliers > 0:
        glint_idx = rng.choice(num_rays, size=min(num_glint_outliers, num_rays), replace=False)
        ranges[glint_idx] = rng.uniform(3.5, 16.0, size=glint_idx.size)

    return LidarScan(
        ranges=ranges,
        angle_min=angle_min,
        angle_increment=angle_increment,
        range_min=0.1,
        range_max=range_max,
    )


def simulate_buoy_detections(
    state: USVState,
    gates: Sequence[BuoyGate],
    rng: np.random.Generator,
    max_range_m: float = 22.0,
    fov_half_rad: float = math.radians(65.0),
    noise_std_m: float = 0.08,
) -> list[BuoyDetection]:
    """Generate synthetic camera buoy detections in vessel body frame."""
    cos_y = math.cos(state.yaw)
    sin_y = math.sin(state.yaw)
    detections: list[BuoyDetection] = []

    for gate in gates:
        for color, (gx, gy) in (("red", gate.left_buoy), ("green", gate.right_buoy)):
            dx = gx - state.x
            dy = gy - state.y
            bx = dx * cos_y + dy * sin_y
            by = -dx * sin_y + dy * cos_y
            dist = math.hypot(bx, by)
            if bx <= 0.2 or dist > max_range_m:
                continue
            bearing = abs(math.atan2(by, bx))
            if bearing > fov_half_rad:
                continue
            detections.append(
                BuoyDetection(
                    color=color,  # type: ignore[arg-type]
                    x=float(bx + rng.normal(0.0, noise_std_m)),
                    y=float(by + rng.normal(0.0, noise_std_m)),
                    confidence=0.92,
                    radius_m=0.35,
                )
            )
    return detections


def run_mission_simulation(
    max_steps: int = 1600,
    dt: float = 0.1,
    seed: int = 42,
    scenario: MissionScenario | None = None,
) -> MissionSimReport:
    """Execute the full closed-loop 3-parkur TEKNOFEST IDA simulation."""
    rng = np.random.default_rng(seed)
    sc = scenario or build_default_scenario()

    costmap = Costmap2D(
        width_m=115.0,
        height_m=40.0,
        resolution=0.5,
        origin_x=-5.0,
        origin_y=-20.0,
        robot_radius=0.8,
        inflation_radius=2.2,
        cost_scaling_factor=2.4,
    )

    watchdog_limits = SafetyLimits(
        collision_distance_m=0.65,
        geofence=Geofence(
            center_x=50.0,
            center_y=0.0,
            max_radius_m=120.0,
            min_x=-5.0,
            max_x=110.0,
            min_y=-20.0,
            max_y=20.0,
        ),
    )

    controller = HybridAutonomyController(
        costmap=costmap,
        config=HybridAutonomyConfig(
            buoy_frame="body",
            ema_alpha=0.45,
            gate_cruise_speed_mps=1.25,
            reflex_distance_m=2.0,
            replan_interval_steps=6,
            costmap_decay_factor=0.95,
            watchdog_limits=watchdog_limits,
        ),
        initial_mode=AutonomyMode.GEOMETRIC_GATE,
    )
    controller.set_goal(sc.parkur2_goal)

    sim = USVSimulator(
        initial_state=sc.start_state,
        params=USVParams(
            current_vx=0.04,
            current_vy=-0.02,
            wave_force_amp=1.2,
            wave_torque_amp=0.25,
        ),
    )

    hull_radius_m = 0.45
    buoy_radius_m = 0.35

    gates_cleared_flags = [False] * len(sc.gates)
    handoff_p1_p2_step: int | None = None
    handoff_p2_p3_step: int | None = None
    warm_cells_at_handoff = 0
    min_clearance_overall = math.inf
    collisions = 0
    mission_success = False
    last_astar_path: list[tuple[float, float]] = []
    telemetry: list[TelemetryRecord] = []

    for step_idx in range(1, max_steps + 1):
        state = sim.state
        sim_t = sim.time

        # Build current world obstacle circles for LiDAR ray-casting & clearance check
        all_circles: list[tuple[float, float, float]] = []
        for g in sc.gates:
            all_circles.append((g.left_buoy[0], g.left_buoy[1], buoy_radius_m))
            all_circles.append((g.right_buoy[0], g.right_buoy[1], buoy_radius_m))
        all_circles.extend(sc.static_obstacles)
        for dyn in sc.dynamic_obstacles:
            # Oscillate gently within Y in [-7, 7] so obstacle stays in arena
            px, py = dyn.predict_position(sim_t)
            if py < -7.0:
                py = -7.0 + abs(py + 7.0)
            all_circles.append((px, py, dyn.radius_m))

        # Track gate clearances (passing between port and starboard buoys)
        for gi, g in enumerate(sc.gates):
            if not gates_cleared_flags[gi]:
                mx, my = g.midpoint
                if state.x >= mx and abs(state.y - my) <= (g.width_m * 0.5):
                    gates_cleared_flags[gi] = True

        # Mode handoffs
        if controller.mode == AutonomyMode.GEOMETRIC_GATE and all(gates_cleared_flags):
            handoff_p1_p2_step = step_idx
            warm_cells_at_handoff = controller.warm_costmap_cells
            controller.set_mode(AutonomyMode.COSTMAP_ASTAR, goal=sc.parkur2_goal)
        elif controller.mode == AutonomyMode.COSTMAP_ASTAR:
            dist_to_p2_exit = math.hypot(
                state.x - sc.parkur2_goal[0], state.y - sc.parkur2_goal[1]
            )
            if dist_to_p2_exit <= 2.5:
                handoff_p2_p3_step = step_idx
                controller.set_mode(
                    AutonomyMode.PRECISION_DOCKING, dock_target=sc.dock_target
                )

        # Synthetic sensors
        lidar_scan = simulate_lidar_scan(state, all_circles, rng=rng)
        buoy_dets = simulate_buoy_detections(state, sc.gates, rng=rng)

        # Control tick
        tick = controller.step(state, lidar_scan, buoy_dets, dt=dt)
        if tick.active_path:
            last_astar_path = list(tick.active_path)

        # Advance 3-DOF catamaran dynamics
        next_state = sim.step(tick.left_pwm, tick.right_pwm, dt=dt)

        # True geometric clearance to all buoys & obstacles
        tick_clearance = min(
            math.hypot(next_state.x - cx, next_state.y - cy) - cr - hull_radius_m
            for cx, cy, cr in all_circles
        )
        if tick_clearance < min_clearance_overall:
            min_clearance_overall = tick_clearance
        if tick_clearance < 0.0:
            collisions += 1

        telemetry.append(
            TelemetryRecord(
                step=step_idx,
                time_s=sim.time,
                mode=tick.mode.value,
                x=next_state.x,
                y=next_state.y,
                yaw_rad=next_state.yaw,
                surge_vel=next_state.surge_vel,
                yaw_rate=next_state.yaw_rate,
                left_pwm=tick.left_pwm,
                right_pwm=tick.right_pwm,
                battery_v=next_state.battery_v,
                warm_costmap_cells=tick.warm_costmap_cells,
                min_clearance_m=tick_clearance,
                watchdog_ok=tick.watchdog_ok,
            )
        )

        if tick.mode == AutonomyMode.EMERGENCY_STOP:
            break

        if tick.mode == AutonomyMode.PRECISION_DOCKING and tick.docked:
            mission_success = (collisions == 0) and all(gates_cleared_flags)
            break

    final_state = sim.state
    final_dock_err = math.hypot(
        final_state.x - sc.dock_target.position[0],
        final_state.y - sc.dock_target.position[1],
    )
    final_heading_err = abs(
        wrap_angle(sc.dock_target.dock_heading_rad - final_state.yaw)
    )

    return MissionSimReport(
        mission_success=mission_success,
        gates_cleared=sum(gates_cleared_flags),
        total_gates=len(sc.gates),
        min_obstacle_clearance_m=min_clearance_overall,
        collisions=collisions,
        handoff_p1_p2_step=handoff_p1_p2_step,
        handoff_p2_p3_step=handoff_p2_p3_step,
        warm_cells_at_handoff=warm_cells_at_handoff,
        total_steps=len(telemetry),
        total_duration_s=sim.time,
        final_dock_error_m=final_dock_err,
        final_heading_error_rad=final_heading_err,
        final_speed_mps=abs(final_state.surge_vel),
        telemetry=telemetry,
        scenario=sc,
        costmap=costmap,
        last_astar_path=last_astar_path,
    )


def save_telemetry_csv(report: MissionSimReport, csv_path: Path) -> None:
    """Export simulation telemetry to CSV."""
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    fieldnames = [
        "step",
        "time_s",
        "mode",
        "x",
        "y",
        "yaw_rad",
        "surge_vel",
        "yaw_rate",
        "left_pwm",
        "right_pwm",
        "battery_v",
        "warm_costmap_cells",
        "min_clearance_m",
        "watchdog_ok",
    ]
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.DictWriter(fh, fieldnames=fieldnames)
        writer.writeheader()
        for rec in report.telemetry:
            writer.writerow(rec.__dict__)


def plot_mission_report(
    report: MissionSimReport,
    output_plot: Path | None = None,
    show: bool = False,
) -> None:
    """Render a 2-panel mission trajectory + telemetry report with Matplotlib."""
    import matplotlib

    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Rectangle

    fig, (ax_map, ax_tel) = plt.subplots(
        2, 1, figsize=(13, 9), gridspec_kw={"height_ratios": [1.35, 1.0]}
    )
    fig.suptitle(
        "SUNGUR-D — End-to-End 3-Parkur TEKNOFEST IDA Hybrid Autonomy Simulation",
        fontsize=13,
        fontweight="bold",
    )

    # --- Panel 1: 2D Arena Trajectory + Warm Costmap Heatmap ---
    cm = report.costmap
    extent = [
        cm.origin_x,
        cm.origin_x + cm.width_m,
        cm.origin_y,
        cm.origin_y + cm.height_m,
    ]
    ax_map.imshow(
        cm.master_grid,
        origin="lower",
        extent=extent,
        cmap="YlOrRd",
        alpha=0.45,
        vmin=0,
        vmax=254,
        aspect="auto",
    )

    # Parkur zone dividers
    ax_map.axvline(40.0, color="#64748b", linestyle="--", linewidth=1.0, alpha=0.7)
    ax_map.axvline(82.0, color="#64748b", linestyle="--", linewidth=1.0, alpha=0.7)
    ax_map.text(18.0, 17.0, "Parkur 1: GEOMETRIC_GATE", fontsize=9, fontweight="bold", color="#1d4ed8")
    ax_map.text(54.0, 17.0, "Parkur 2: COSTMAP_ASTAR + DWA", fontsize=9, fontweight="bold", color="#b45309")
    ax_map.text(85.0, 17.0, "Parkur 3: DOCKING", fontsize=9, fontweight="bold", color="#047857")

    # Gates
    for idx, gate in enumerate(report.scenario.gates):
        lx, ly = gate.left_buoy
        rx, ry = gate.right_buoy
        ax_map.plot([lx, rx], [ly, ry], color="#94a3b8", linestyle=":", linewidth=1.0)
        ax_map.scatter(
            [lx], [ly], c="#dc2626", s=55, zorder=5, label="Red Port Buoy" if idx == 0 else None
        )
        ax_map.scatter(
            [rx], [ry], c="#16a34a", s=55, zorder=5, label="Green Stbd Buoy" if idx == 0 else None
        )

    # Parkur 2 static & dynamic obstacles
    for idx, (ox, oy, r) in enumerate(report.scenario.static_obstacles):
        ax_map.add_patch(
            Circle(
                (ox, oy),
                r,
                facecolor="#334155",
                edgecolor="#0f172a",
                alpha=0.85,
                zorder=4,
                label="Static Obstacle" if idx == 0 else None,
            )
        )
    for idx, dyn in enumerate(report.scenario.dynamic_obstacles):
        px, py = dyn.predict_position(report.total_duration_s * 0.5)
        ax_map.add_patch(
            Circle(
                (px, py),
                dyn.radius_m,
                facecolor="#7c3aed",
                edgecolor="#4c1d95",
                alpha=0.75,
                zorder=4,
                label="Dynamic Obstacle" if idx == 0 else None,
            )
        )

    # Parkur 3 dock bay
    dx, dy = report.scenario.dock_target.position
    ax_map.add_patch(
        Rectangle(
            (dx - 1.2, dy - 1.2),
            2.4,
            2.4,
            facecolor="none",
            edgecolor="#059669",
            linewidth=2.0,
            zorder=5,
            label="Docking Bay",
        )
    )

    # Color-coded trajectory by AutonomyMode
    mode_colors = {
        AutonomyMode.GEOMETRIC_GATE.value: "#2563eb",
        AutonomyMode.COSTMAP_ASTAR.value: "#d97706",
        AutonomyMode.PRECISION_DOCKING.value: "#059669",
        AutonomyMode.EMERGENCY_STOP.value: "#dc2626",
    }
    plotted_modes: set[str] = set()
    recs = report.telemetry
    for i in range(len(recs) - 1):
        m = recs[i].mode
        lbl = f"Path: {m}" if m not in plotted_modes else None
        plotted_modes.add(m)
        ax_map.plot(
            [recs[i].x, recs[i + 1].x],
            [recs[i].y, recs[i + 1].y],
            color=mode_colors.get(m, "#0f172a"),
            linewidth=2.2,
            label=lbl,
            zorder=6,
        )

    if report.last_astar_path:
        pxs, pys = zip(*report.last_astar_path)
        ax_map.plot(
            pxs, pys, color="#0ea5e9", linestyle="--", linewidth=1.2, alpha=0.8, label="Enhanced A* Path"
        )

    ax_map.set_xlim(-2.0, 102.0)
    ax_map.set_ylim(-14.0, 19.0)
    ax_map.set_xlabel("World X [m]")
    ax_map.set_ylabel("World Y [m]")
    ax_map.set_title(
        f"2D Arena & Warm Costmap | Gates: {report.gates_cleared}/{report.total_gates} | "
        f"Min Clearance: {report.min_obstacle_clearance_m:.2f} m | Collisions: {report.collisions} | "
        f"Success: {'PASS' if report.mission_success else 'FAIL'}"
    )
    ax_map.grid(True, linestyle=":", alpha=0.4)
    ax_map.legend(loc="lower left", fontsize=7.5, ncol=4, framealpha=0.9)

    # --- Panel 2: Velocity, Heading, PWM & Battery Telemetry ---
    times = [r.time_s for r in recs]
    speeds = [r.surge_vel for r in recs]
    headings_deg = [math.degrees(r.yaw_rad) for r in recs]
    left_pwms = [r.left_pwm for r in recs]
    right_pwms = [r.right_pwm for r in recs]
    batts = [r.battery_v for r in recs]

    ax_tel.plot(times, speeds, color="#2563eb", linewidth=1.8, label="Surge Vel [m/s]")
    ax_tel.plot(
        times,
        [h / 45.0 for h in headings_deg],
        color="#16a34a",
        linewidth=1.2,
        alpha=0.8,
        label="Heading [deg / 45]",
    )
    ax_tel.set_xlabel("Simulation Time [s]")
    ax_tel.set_ylabel("Velocity [m/s] & Scaled Heading")
    ax_tel.grid(True, linestyle=":", alpha=0.4)

    ax_pwm = ax_tel.twinx()
    ax_pwm.plot(times, left_pwms, color="#ea580c", linewidth=1.1, alpha=0.8, label="Left PWM [us]")
    ax_pwm.plot(times, right_pwms, color="#9333ea", linewidth=1.1, alpha=0.8, label="Right PWM [us]")
    ax_pwm.plot(
        times,
        [b * 100.0 for b in batts],
        color="#0f766e",
        linestyle="--",
        linewidth=1.2,
        label="Battery [V x 100]",
    )
    ax_pwm.set_ylabel("T200 PWM [us] & Scaled Battery")
    ax_pwm.set_ylim(1100, 1950)

    if report.handoff_p1_p2_step is not None and report.handoff_p1_p2_step <= len(recs):
        t_h1 = recs[report.handoff_p1_p2_step - 1].time_s
        ax_tel.axvline(t_h1, color="#d97706", linestyle="--", linewidth=1.2)
        ax_tel.text(t_h1 + 0.5, 1.35, "P1->P2", fontsize=8, color="#b45309", fontweight="bold")
    if report.handoff_p2_p3_step is not None and report.handoff_p2_p3_step <= len(recs):
        t_h2 = recs[report.handoff_p2_p3_step - 1].time_s
        ax_tel.axvline(t_h2, color="#059669", linestyle="--", linewidth=1.2)
        ax_tel.text(t_h2 + 0.5, 1.35, "P2->P3", fontsize=8, color="#047857", fontweight="bold")

    lines1, labels1 = ax_tel.get_legend_handles_labels()
    lines2, labels2 = ax_pwm.get_legend_handles_labels()
    ax_tel.legend(lines1 + lines2, labels1 + labels2, loc="lower left", fontsize=8, ncol=3)
    ax_tel.set_title("Closed-Loop Telemetry: Velocity, Heading, T200 PWM & 4S LiPo Voltage")

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))

    if output_plot is not None:
        output_plot.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(output_plot, dpi=150)
    if show:
        plt.show()
    plt.close(fig)


def print_scorecard(report: MissionSimReport) -> None:
    """Print a clean human-readable mission scorecard to stdout."""
    print("=" * 64)
    print("SUNGUR-D TEKNOFEST IDA — FULL 3-PARKUR MISSION SCORECARD")
    print("=" * 64)
    print(f"  Gates Cleared (Parkur 1) : {report.gates_cleared} / {report.total_gates}")
    print(f"  Parkur 1 -> 2 Handoff    : step {report.handoff_p1_p2_step} (warm costmap cells: {report.warm_cells_at_handoff})")
    print(f"  Parkur 2 -> 3 Handoff    : step {report.handoff_p2_p3_step}")
    print(f"  Min Obstacle Clearance   : {report.min_obstacle_clearance_m:.2f} m")
    print(f"  Collisions               : {report.collisions}")
    print(f"  Final Dock Error         : {report.final_dock_error_m:.2f} m (heading err: {math.degrees(report.final_heading_error_rad):.1f} deg)")
    print(f"  Final Surge Speed        : {report.final_speed_mps:.2f} m/s")
    print(f"  Total Duration           : {report.total_duration_s:.1f} s ({report.total_steps} steps)")
    print(f"  Mission Success          : {'PASS' if report.mission_success else 'FAIL'}")
    print("=" * 64)


def parse_args(argv: Sequence[str] | None = None) -> argparse.Namespace:
    """Parse CLI arguments."""
    parser = argparse.ArgumentParser(
        description="Run SUNGUR-D end-to-end 3-parkur TEKNOFEST IDA simulation."
    )
    parser.add_argument("--steps", type=int, default=1600, help="Maximum simulation steps (dt=0.1s).")
    parser.add_argument("--seed", type=int, default=42, help="Random seed for sensor noise.")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive matplotlib window.")
    parser.add_argument("--output-plot", type=Path, default=None, help="Path to save 2-panel PNG report.")
    parser.add_argument("--output-csv", type=Path, default=None, help="Path to save telemetry CSV.")
    return parser.parse_args(argv)


def main(argv: Sequence[str] | None = None) -> int:
    """CLI entry point."""
    args = parse_args(argv)
    report = run_mission_simulation(max_steps=args.steps, seed=args.seed)
    print_scorecard(report)

    if args.output_csv is not None:
        save_telemetry_csv(report, args.output_csv)
        print(f"Saved telemetry CSV to {args.output_csv}")

    if args.output_plot is not None or not args.no_show:
        plot_mission_report(
            report,
            output_plot=args.output_plot,
            show=not args.no_show,
        )
        if args.output_plot is not None:
            print(f"Saved mission report plot to {args.output_plot}")

    return 0 if report.mission_success else 1


if __name__ == "__main__":
    raise SystemExit(main())
