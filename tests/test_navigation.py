"""Comprehensive unit & integration tests for ida_navigation."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np
import pytest

REPO_ROOT = Path(__file__).resolve().parents[1]
SRC_DIR = REPO_ROOT / "src"
if str(SRC_DIR) not in sys.path:
    sys.path.insert(0, str(SRC_DIR))

from ida_navigation import (
    Costmap2D,
    EnhancedAStarPlanner,
    FREE_SPACE,
    INSCRIBED_INFLATED_OBSTACLE,
    InflationLayer,
    LETHAL_OBSTACLE,
    LocalObstacleAvoidance,
    LocalPlannerConfig,
    PlanResult,
    RobotState,
    VelocityCommand,
)


# ---------------------------------------------------------------------------
# Costmap2D & InflationLayer tests
# ---------------------------------------------------------------------------


def test_coordinate_transforms_and_bounds():
    cm = Costmap2D(width_m=20.0, height_m=10.0, resolution=0.5, origin_x=-5.0, origin_y=-2.0)
    assert cm.width_cells == 40
    assert cm.height_cells == 20

    gx, gy = cm.world_to_grid(-5.0, -2.0)
    assert (gx, gy) == (0, 0)

    wx, wy = cm.grid_to_world(0, 0)
    assert math.isclose(wx, -4.75)
    assert math.isclose(wy, -1.75)

    # Round-trip across interior cells
    for cx, cy in [(0, 0), (15, 7), (39, 19)]:
        x, y = cm.grid_to_world(cx, cy)
        assert cm.world_to_grid(x, y) == (cx, cy)
        assert cm.in_bounds(cx, cy)
        assert cm.world_in_bounds(x, y)

    assert not cm.in_bounds(-1, 0)
    assert not cm.in_bounds(40, 0)
    assert not cm.world_in_bounds(-5.1, 0.0)
    assert cm.get_cost(-1, -1) == LETHAL_OBSTACLE


@pytest.mark.parametrize("decay_mode", ["exponential", "inverse_distance"])
def test_inflation_gradients_monotonic(decay_mode: str):
    cm = Costmap2D(
        width_m=20.0,
        height_m=20.0,
        resolution=0.25,
        robot_radius=0.5,
        inflation_radius=2.5,
        cost_scaling_factor=2.5,
        decay_mode=decay_mode,
    )
    cm.update_static_obstacles([(10.125, 10.125)])
    master = cm.master_grid
    cx, cy = cm.world_to_grid(10.125, 10.125)

    # Center is lethal
    assert master[cy, cx] == LETHAL_OBSTACLE
    # Within robot_radius (0.5m = 2 cells) is inscribed
    assert master[cy, cx + 1] == INSCRIBED_INFLATED_OBSTACLE
    assert master[cy, cx + 2] == INSCRIBED_INFLATED_OBSTACLE

    # Beyond robot_radius up to inflation_radius decays monotonically to 0
    prev_cost = int(master[cy, cx + 2])
    for offset in range(3, 12):
        cur_cost = int(master[cy, cx + offset])
        assert cur_cost <= prev_cost
        prev_cost = cur_cost

    # Strictly inside decay band has positive non-inscribed cost
    mid_cost = int(master[cy, cx + 5])  # 1.25 m from center
    assert FREE_SPACE < mid_cost < INSCRIBED_INFLATED_OBSTACLE

    # Beyond inflation_radius (2.5m = 10 cells) is free space
    assert master[cy, cx + 12] == FREE_SPACE


def test_dynamic_layer_clear_and_marine_noise_decay():
    cm = Costmap2D(
        width_m=20.0,
        height_m=20.0,
        resolution=0.5,
        robot_radius=0.5,
        inflation_radius=1.5,
    )
    cm.update_static_obstacles([(4.25, 4.25)])
    cm.update_dynamic_obstacles([(14.25, 14.25)])

    assert cm.get_cost_world(4.25, 4.25) == LETHAL_OBSTACLE
    assert cm.get_cost_world(14.25, 14.25) == LETHAL_OBSTACLE

    # Decay dynamic layer repeatedly: dynamic noise fades while static stays lethal
    cm.decay_dynamic_layer(0.5)
    dyn_cost_1 = cm.get_cost_world(14.25, 14.25)
    assert 0 < dyn_cost_1 < LETHAL_OBSTACLE
    assert cm.get_cost_world(4.25, 4.25) == LETHAL_OBSTACLE

    for _ in range(10):
        cm.decay_dynamic_layer(0.5)
    assert cm.get_cost_world(14.25, 14.25) == FREE_SPACE
    assert cm.get_cost_world(4.25, 4.25) == LETHAL_OBSTACLE

    # Re-add dynamic obstacle and verify clear_dynamic_layer
    cm.update_dynamic_obstacles([(14.25, 14.25)])
    assert cm.get_cost_world(14.25, 14.25) == LETHAL_OBSTACLE
    cm.clear_dynamic_layer()
    assert cm.get_cost_world(14.25, 14.25) == FREE_SPACE
    assert cm.get_cost_world(4.25, 4.25) == LETHAL_OBSTACLE


def test_local_window_preserves_world_coordinates_and_obstacles():
    cm = Costmap2D(
        width_m=40.0,
        height_m=40.0,
        resolution=0.25,
        robot_radius=0.5,
        inflation_radius=1.5,
    )
    cm.update_static_obstacles([(22.0, 18.0, 0.4)])
    cm.update_dynamic_obstacles([(21.0, 19.0)])

    local = cm.get_local_window(center_x=20.0, center_y=20.0, window_size_m=10.0)
    assert local.width_m == pytest.approx(10.0)
    assert local.height_m == pytest.approx(10.0)

    # World-space cost lookups must match global costmap inside the window
    for wx, wy in [(22.0, 18.0), (21.0, 19.0), (20.0, 20.0), (16.5, 23.5)]:
        assert local.get_cost_world(wx, wy) == cm.get_cost_world(wx, wy)


# ---------------------------------------------------------------------------
# EnhancedAStarPlanner tests
# ---------------------------------------------------------------------------


def test_astar_avoids_barrier_and_reaches_goal():
    cm = Costmap2D(
        width_m=30.0,
        height_m=30.0,
        resolution=0.5,
        robot_radius=0.5,
        inflation_radius=1.5,
    )
    # Vertical barrier at x = 15.0 from y = 0 to y = 20
    barrier = [(15.0, y) for y in np.arange(0.5, 20.5, 0.5)]
    cm.update_static_obstacles(barrier)

    planner = EnhancedAStarPlanner(cm, obstacle_weight=2.0, smooth=True)
    result = planner.plan(start=(5.0, 10.0), goal=(25.0, 10.0))

    assert isinstance(result, PlanResult)
    assert result.success is True
    assert result.nodes_expanded > 0
    assert result.planning_time_ms >= 0.0
    assert len(result.path) >= 2

    # Every cell on the smoothed path segments must be collision-free
    for p0, p1 in zip(result.grid_path[:-1], result.grid_path[1:]):
        for cx, cy in planner._supercover_line(p0[0], p0[1], p1[0], p1[1]):
            assert cm.get_cost(cx, cy) < INSCRIBED_INFLATED_OBSTACLE

    # Path must detour above y = 20 to get around the barrier
    assert max(y for _, y in result.path) > 20.0


def test_astar_safety_margin_preference():
    """Higher obstacle_weight must prefer wider clearance over hugging an obstacle."""
    cm = Costmap2D(
        width_m=24.0,
        height_m=20.0,
        resolution=0.25,
        robot_radius=0.5,
        inflation_radius=3.5,
        cost_scaling_factor=1.2,
    )
    # Place a single buoy directly on the straight line between start and goal
    cm.update_static_obstacles([(12.0, 10.0, 0.5)])

    start = (4.0, 10.0)
    goal = (20.0, 10.0)

    planner_short = EnhancedAStarPlanner(cm, obstacle_weight=0.0, smooth=False)
    planner_safe = EnhancedAStarPlanner(cm, obstacle_weight=6.0, smooth=False)

    res_short = planner_short.plan(start, goal)
    res_safe = planner_safe.plan(start, goal)

    assert res_short.success and res_safe.success

    short_costs = [cm.get_cost(gx, gy) for gx, gy in res_short.grid_path]
    safe_costs = [cm.get_cost(gx, gy) for gx, gy in res_safe.grid_path]

    # Safety-weighted planner achieves strictly lower mean and peak proximity cost
    assert np.mean(safe_costs) < np.mean(short_costs)
    assert max(safe_costs) < max(short_costs)


def test_astar_diagonal_corner_cutting_prevention():
    """A* must not squeeze diagonally between two diagonally touching lethal obstacles."""
    cm = Costmap2D(
        width_m=5.0,
        height_m=5.0,
        resolution=0.5,
        robot_radius=0.0,
        inflation_radius=0.0,
    )
    # Build a full diagonal wall of lethal cells separating (0,0) from (9,9)
    for i in range(cm.width_cells):
        cm.static_layer[cm.height_cells - 1 - i, i] = LETHAL_OBSTACLE
    cm._static_dirty = True

    planner = EnhancedAStarPlanner(cm, obstacle_weight=0.0, allow_diagonal=True)
    res = planner.plan(start=(0.25, 0.25), goal=(4.75, 4.75))
    assert res.success is False


def test_astar_unreachable_and_invalid_goals():
    cm = Costmap2D(
        width_m=15.0,
        height_m=15.0,
        resolution=0.5,
        robot_radius=0.5,
        inflation_radius=1.0,
    )
    # Enclose the goal (10, 10) inside a closed ring of obstacles
    ring = []
    for angle in np.linspace(0.0, 2.0 * math.pi, 48, endpoint=False):
        ring.append((10.0 + 2.5 * math.cos(angle), 10.0 + 2.5 * math.sin(angle)))
    cm.update_static_obstacles(ring)

    planner = EnhancedAStarPlanner(cm)
    res = planner.plan(start=(2.0, 2.0), goal=(10.0, 10.0))
    assert res.success is False
    assert res.path == []
    assert math.isinf(res.cost)
    assert res.nodes_expanded > 0

    # Out-of-bounds goal
    res_oob = planner.plan(start=(2.0, 2.0), goal=(99.0, 99.0))
    assert res_oob.success is False
    assert res_oob.nodes_expanded == 0

    # Lethal goal
    res_lethal = planner.plan(start=(2.0, 2.0), goal=ring[0])
    assert res_lethal.success is False


def test_path_smoothing_reduces_waypoints_safely():
    cm = Costmap2D(
        width_m=30.0,
        height_m=30.0,
        resolution=0.5,
        robot_radius=0.5,
        inflation_radius=1.5,
    )
    cm.update_static_obstacles([(15.0, 15.0, 1.5)])

    planner = EnhancedAStarPlanner(cm, obstacle_weight=1.5, smooth=False)
    raw = planner.plan(start=(3.0, 3.0), goal=(27.0, 22.0), smooth=False)
    smoothed = planner.plan(start=(3.0, 3.0), goal=(27.0, 22.0), smooth=True)

    assert raw.success and smoothed.success
    assert len(smoothed.path) < len(raw.path)
    assert smoothed.grid_path[0] == raw.grid_path[0]
    assert smoothed.grid_path[-1] == raw.grid_path[-1]

    # Verify smoothed segments never cross lethal/inscribed cells
    for p0, p1 in zip(smoothed.grid_path[:-1], smoothed.grid_path[1:]):
        for cx, cy in planner._supercover_line(p0[0], p0[1], p1[0], p1[1]):
            assert cm.get_cost(cx, cy) < INSCRIBED_INFLATED_OBSTACLE


# ---------------------------------------------------------------------------
# LocalObstacleAvoidance (DWA) tests
# ---------------------------------------------------------------------------


def test_local_planner_tracks_open_path_and_stops_at_goal():
    cm = Costmap2D(width_m=30.0, height_m=30.0, resolution=0.25, robot_radius=0.5, inflation_radius=1.5)
    global_path = [(float(x), 15.0) for x in range(5, 26)]

    cfg = LocalPlannerConfig(max_linear_vel=1.5, goal_tolerance=0.5)
    controller = LocalObstacleAvoidance(cfg)

    state = RobotState(x=5.0, y=15.0, yaw=0.0, linear_vel=0.5, angular_vel=0.0)
    cmd = controller.compute_velocity(state, global_path, cm)
    assert isinstance(cmd, VelocityCommand)
    # Should move forward along +x with near-zero yaw rate
    assert 0.0 < cmd.linear_vel <= cfg.max_linear_vel
    assert abs(cmd.angular_vel) < 0.25

    # Within goal_tolerance -> stop
    near_goal = RobotState(x=24.8, y=15.1, yaw=0.0, linear_vel=0.5)
    stop_cmd = controller.compute_velocity(near_goal, global_path, cm)
    assert stop_cmd == VelocityCommand(0.0, 0.0)


def test_local_planner_avoids_sudden_dynamic_obstacle():
    """Place a sudden dynamic obstacle directly on the global path and simulate closed-loop avoidance."""
    cm = Costmap2D(
        width_m=30.0,
        height_m=30.0,
        resolution=0.2,
        robot_radius=0.5,
        inflation_radius=1.8,
        cost_scaling_factor=3.0,
    )
    global_path = [(float(x), 15.0) for x in np.linspace(4.0, 24.0, 41)]

    # Sudden dynamic obstacle directly ahead on the path at (12.0, 15.0)
    cm.update_dynamic_obstacles([(12.0, 15.0, 0.6)])

    cfg = LocalPlannerConfig(max_linear_vel=1.5, dt=0.2, goal_tolerance=0.8)
    controller = LocalObstacleAvoidance(cfg)

    state = RobotState(x=6.0, y=15.0, yaw=0.0, linear_vel=0.8, angular_vel=0.0)
    min_obs_dist = float("inf")
    reached_past_obstacle = False

    for _ in range(90):
        cmd = controller.compute_velocity(state, global_path, cm)
        assert cfg.min_linear_vel - 1e-6 <= cmd.linear_vel <= cfg.max_linear_vel + 1e-6
        assert abs(cmd.angular_vel) <= cfg.max_angular_vel + 1e-6

        # Integrate ASV kinematics
        state.yaw += cmd.angular_vel * cfg.dt
        state.x += cmd.linear_vel * math.cos(state.yaw) * cfg.dt
        state.y += cmd.linear_vel * math.sin(state.yaw) * cfg.dt
        state.linear_vel = cmd.linear_vel
        state.angular_vel = cmd.angular_vel

        # Never enter a lethal/inscribed cell
        assert cm.get_cost_world(state.x, state.y) < INSCRIBED_INFLATED_OBSTACLE

        d_obs = math.hypot(state.x - 12.0, state.y - 15.0)
        min_obs_dist = min(min_obs_dist, d_obs)
        if state.x > 16.0:
            reached_past_obstacle = True
            break

    assert reached_past_obstacle, f"ASV did not pass obstacle; final pos=({state.x:.2f}, {state.y:.2f})"
    # Maintained physical clearance beyond obstacle radius (0.6m) + robot_radius (0.5m)
    assert min_obs_dist > 1.0
