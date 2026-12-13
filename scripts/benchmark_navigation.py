#!/usr/bin/env python3
"""Benchmark suite for SUNGUR-D Costmap2D, EnhancedAStarPlanner, and LocalObstacleAvoidance.

Measures costmap obstacle update + precomputed inflation latency, Enhanced A*
planning latency, expanded nodes, and DWA local-planner control cycle latency
across representative TEKNOFEST IDA marine arena scales.
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

import numpy as np

# Allow running directly as `python scripts/benchmark_navigation.py`
REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from ida_navigation import (
    Costmap2D,
    EnhancedAStarPlanner,
    LocalObstacleAvoidance,
    RobotState,
)


def _generate_buoy_field(
    width_m: float,
    height_m: float,
    num_static_buoys: int,
    num_dynamic_targets: int,
    start: tuple[float, float],
    goal: tuple[float, float],
    seed: int = 42,
) -> tuple[list[tuple[float, float, float]], list[tuple[float, float, float]]]:
    """Generate a reproducible marine buoy/obstacle field keeping start & goal clear."""
    rng = np.random.default_rng(seed)
    margin = 4.0

    def sample_obstacles(count: int, r_min: float, r_max: float) -> list[tuple[float, float, float]]:
        items: list[tuple[float, float, float]] = []
        while len(items) < count:
            x = float(rng.uniform(margin, width_m - margin))
            y = float(rng.uniform(margin, height_m - margin))
            r = float(rng.uniform(r_min, r_max))
            if math.hypot(x - start[0], y - start[1]) < r + 4.0:
                continue
            if math.hypot(x - goal[0], y - goal[1]) < r + 4.0:
                continue
            items.append((x, y, r))
        return items

    static_buoys = sample_obstacles(num_static_buoys, 0.3, 1.2)
    dynamic_targets = sample_obstacles(num_dynamic_targets, 0.3, 0.8)
    return static_buoys, dynamic_targets


def _path_length(path: list[tuple[float, float]]) -> float:
    if len(path) < 2:
        return 0.0
    total = 0.0
    for (x0, y0), (x1, y1) in zip(path[:-1], path[1:]):
        total += math.hypot(x1 - x0, y1 - y0)
    return total


def run_benchmark() -> None:
    scenarios = [
        # (label, width_m, height_m, resolution, static_buoys, dynamic_targets)
        ("50x50m @ 0.20m", 50.0, 50.0, 0.20, 35, 10),
        ("100x100m @ 0.25m", 100.0, 100.0, 0.25, 70, 20),
        ("200x200m @ 0.50m", 200.0, 200.0, 0.50, 100, 25),
        ("100x100m @ 0.20m", 100.0, 100.0, 0.20, 70, 20),
    ]

    repeats = 5
    local_planner = LocalObstacleAvoidance()

    header = (
        f"{'Scenario':<18} | {'Grid':<9} | {'Buoys':>5} | "
        f"{'Update+Infl (ms)':>16} | {'A* Plan (ms)':>12} | "
        f"{'Nodes':>7} | {'Path (m)':>8} | {'DWA (ms)':>8}"
    )
    sep = "-" * len(header)

    print("\nSUNGUR-D Navigation & Costmap Benchmark")
    print(sep)
    print(header)
    print(sep)

    for idx, (label, w_m, h_m, res, n_static, n_dyn) in enumerate(scenarios):
        start = (3.0, 3.0)
        goal = (w_m - 3.0, h_m - 3.0)
        static_buoys, dynamic_targets = _generate_buoy_field(
            w_m, h_m, n_static, n_dyn, start, goal, seed=100 + idx
        )

        update_times: list[float] = []
        plan_times: list[float] = []
        dwa_times: list[float] = []
        last_result = None

        for _ in range(repeats):
            cm = Costmap2D(
                width_m=w_m,
                height_m=h_m,
                resolution=res,
                robot_radius=0.5,
                inflation_radius=2.0,
                cost_scaling_factor=3.0,
            )

            t0 = time.perf_counter()
            cm.update_static_obstacles(static_buoys)
            cm.update_dynamic_obstacles(dynamic_targets)
            cm.update_master_grid()
            update_times.append((time.perf_counter() - t0) * 1000.0)

            planner = EnhancedAStarPlanner(cm, obstacle_weight=2.0, smooth=True)
            result = planner.plan(start, goal)
            plan_times.append(result.planning_time_ms)
            last_result = result

            if result.success and len(result.path) >= 2:
                state = RobotState(x=start[0], y=start[1], yaw=math.pi / 4.0, linear_vel=0.5)
                t_dwa = time.perf_counter()
                local_planner.compute_velocity(state, result.path, cm)
                dwa_times.append((time.perf_counter() - t_dwa) * 1000.0)

        assert last_result is not None and last_result.success, f"Planning failed for {label}"
        grid_str = f"{cm.width_cells}x{cm.height_cells}"
        avg_update = float(np.mean(update_times))
        avg_plan = float(np.mean(plan_times))
        avg_dwa = float(np.mean(dwa_times)) if dwa_times else 0.0
        plen = _path_length(last_result.path)

        print(
            f"{label:<18} | {grid_str:<9} | {n_static + n_dyn:>5d} | "
            f"{avg_update:>16.2f} | {avg_plan:>12.2f} | "
            f"{last_result.nodes_expanded:>7d} | {plen:>8.1f} | {avg_dwa:>8.2f}"
        )

    print(sep)
    print(f"Averaged over {repeats} runs per scenario (pure Python + NumPy, no ROS2).\n")


if __name__ == "__main__":
    run_benchmark()
