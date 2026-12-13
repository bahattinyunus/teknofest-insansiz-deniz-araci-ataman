"""Lightweight Dynamic Window Approach (DWA) local planner for SUNGUR-D ASV.

Computes ``(linear_vel, angular_vel)`` commands on a rolling local costmap window
to track a global path while reactively avoiding sudden dynamic obstacles.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import NamedTuple, Sequence

import numpy as np

from .costmap import Costmap2D, INSCRIBED_INFLATED_OBSTACLE

_MAX_TRAVERSABLE_COST: float = float(INSCRIBED_INFLATED_OBSTACLE - 1)


@dataclass
class RobotState:
    """Current 2D pose and velocity of the ASV in world coordinates."""

    x: float
    y: float
    yaw: float
    linear_vel: float = 0.0
    angular_vel: float = 0.0


class VelocityCommand(NamedTuple):
    """Commanded body-frame velocity ``(linear_vel [m/s], angular_vel [rad/s])``."""

    linear_vel: float
    angular_vel: float


@dataclass
class LocalPlannerConfig:
    """Configuration for ``LocalObstacleAvoidance`` (defaults tuned for SUNGUR-D)."""

    max_linear_vel: float = 1.5        # m/s (matches config/params.yaml)
    min_linear_vel: float = 0.0        # m/s
    max_angular_vel: float = 1.2       # rad/s
    max_linear_accel: float = 0.8      # m/s^2
    max_angular_accel: float = 1.5     # rad/s^2
    dt: float = 0.2                    # s, control step for dynamic window
    predict_time: float = 2.0          # s, trajectory rollout horizon
    sim_steps: int = 10                # number of integration steps per rollout
    v_samples: int = 7                 # linear velocity samples
    w_samples: int = 15                # angular velocity samples
    window_size_m: float = 12.0        # m, rolling local costmap size
    lookahead_dist: float = 3.0        # m, pure-pursuit lookahead along global path
    goal_tolerance: float = 0.5        # m, stop radius around final goal
    lethal_threshold: int = INSCRIBED_INFLATED_OBSTACLE
    # Objective weights
    progress_weight: float = 2.5
    heading_weight: float = 0.8
    clearance_weight: float = 2.0
    velocity_weight: float = 1.0


def _normalize_angle(angle: float) -> float:
    """Wrap angle in radians to ``[-pi, pi]``."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class LocalObstacleAvoidance:
    """Vectorized DWA / reactive lookahead controller operating on a local costmap window."""

    def __init__(self, config: LocalPlannerConfig | None = None) -> None:
        self.config = config or LocalPlannerConfig()

    def _select_lookahead_target(
        self,
        state: RobotState,
        global_path: Sequence[tuple[float, float]],
        costmap: Costmap2D,
    ) -> tuple[float, float]:
        """Find the lookahead point along ``global_path`` ahead of the closest waypoint.

        If the nominal lookahead point is blocked by a dynamic obstacle, advance
        along the global path until a traversable waypoint past the obstacle is found.
        """
        pts = np.asarray(global_path, dtype=np.float64)
        dists = np.hypot(pts[:, 0] - state.x, pts[:, 1] - state.y)
        nearest_idx = int(np.argmin(dists))

        accum = 0.0
        target_idx = nearest_idx
        lookahead = self.config.lookahead_dist

        for i in range(nearest_idx, len(pts) - 1):
            seg_len = float(np.hypot(pts[i + 1, 0] - pts[i, 0], pts[i + 1, 1] - pts[i, 1]))
            accum += seg_len
            target_idx = i + 1
            if accum >= lookahead:
                break

        # Advance past any waypoints currently covered by an obstacle
        while target_idx < len(pts) - 1:
            tx, ty = float(pts[target_idx, 0]), float(pts[target_idx, 1])
            if costmap.get_cost_world(tx, ty) < self.config.lethal_threshold:
                break
            target_idx += 1

        return float(pts[target_idx, 0]), float(pts[target_idx, 1])

    def _dynamic_window(self, state: RobotState) -> tuple[float, float, float, float]:
        """Compute reachable ``(v_min, v_max, w_min, w_max)`` within acceleration limits."""
        cfg = self.config
        v_min = max(cfg.min_linear_vel, state.linear_vel - cfg.max_linear_accel * cfg.dt)
        v_max = min(cfg.max_linear_vel, state.linear_vel + cfg.max_linear_accel * cfg.dt)
        w_min = max(-cfg.max_angular_vel, state.angular_vel - cfg.max_angular_accel * cfg.dt)
        w_max = min(cfg.max_angular_vel, state.angular_vel + cfg.max_angular_accel * cfg.dt)
        if v_min > v_max:
            v_min = v_max = float(np.clip(state.linear_vel, cfg.min_linear_vel, cfg.max_linear_vel))
        if w_min > w_max:
            w_min = w_max = float(np.clip(state.angular_vel, -cfg.max_angular_vel, cfg.max_angular_vel))
        return v_min, v_max, w_min, w_max

    def rollout_trajectory(
        self,
        state: RobotState,
        v: float,
        w: float,
    ) -> np.ndarray:
        """Roll out a single ``(v, w)`` trajectory returning shape ``(sim_steps, 3)`` ``[x, y, yaw]``."""
        cfg = self.config
        step_dt = cfg.predict_time / cfg.sim_steps
        traj = np.empty((cfg.sim_steps, 3), dtype=np.float64)
        x, y, yaw = state.x, state.y, state.yaw
        for k in range(cfg.sim_steps):
            yaw += w * step_dt
            x += v * math.cos(yaw) * step_dt
            y += v * math.sin(yaw) * step_dt
            traj[k, 0] = x
            traj[k, 1] = y
            traj[k, 2] = yaw
        return traj

    def compute_velocity(
        self,
        state: RobotState,
        global_path: Sequence[tuple[float, float]],
        costmap: Costmap2D,
    ) -> VelocityCommand:
        """Compute a safe ``VelocityCommand(linear_vel, angular_vel)`` to track ``global_path``."""
        cfg = self.config
        if not global_path:
            return VelocityCommand(0.0, 0.0)

        goal_x, goal_y = global_path[-1]
        if math.hypot(goal_x - state.x, goal_y - state.y) <= cfg.goal_tolerance:
            return VelocityCommand(0.0, 0.0)

        local_cm = costmap.get_local_window(state.x, state.y, cfg.window_size_m)
        local_grid = local_cm.master_grid
        res = local_cm.resolution
        ox = local_cm.origin_x
        oy = local_cm.origin_y
        w_cells = local_cm.width_cells
        h_cells = local_cm.height_cells

        target_x, target_y = self._select_lookahead_target(state, global_path, costmap)
        dist_to_target_now = math.hypot(target_x - state.x, target_y - state.y)

        v_min, v_max, w_min, w_max = self._dynamic_window(state)
        vs = np.linspace(v_min, v_max, cfg.v_samples)
        ws = np.linspace(w_min, w_max, cfg.w_samples)
        vv, ww = np.meshgrid(vs, ws, indexing="ij")
        cand_v = vv.ravel()
        cand_w = ww.ravel()
        n_cand = cand_v.size

        # Vectorized rollout of all (v, w) candidates: shape (n_cand, sim_steps)
        step_dt = cfg.predict_time / cfg.sim_steps
        steps = np.arange(1, cfg.sim_steps + 1, dtype=np.float64)[None, :]  # (1, S)
        yaws = state.yaw + cand_w[:, None] * (step_dt * steps)  # (N, S)

        # Cumulative displacement using midpoint heading per step
        dx = np.cumsum(cand_v[:, None] * np.cos(yaws) * step_dt, axis=1)
        dy = np.cumsum(cand_v[:, None] * np.sin(yaws) * step_dt, axis=1)
        xs = state.x + dx
        ys = state.y + dy

        # Map trajectory points into local costmap grid indices
        gxs = np.floor((xs - ox) / res).astype(np.int32)
        gys = np.floor((ys - oy) / res).astype(np.int32)
        in_bounds = (gxs >= 0) & (gxs < w_cells) & (gys >= 0) & (gys < h_cells)

        safe_gx = np.clip(gxs, 0, w_cells - 1)
        safe_gy = np.clip(gys, 0, h_cells - 1)
        traj_costs = np.where(in_bounds, local_grid[safe_gy, safe_gx], 0)

        # Reject trajectories that touch any lethal or inscribed cell
        max_cost = traj_costs.max(axis=1)
        valid = max_cost < cfg.lethal_threshold

        if not np.any(valid):
            # All forward trajectories blocked: rotate in place toward the freer side
            left_yaw = state.yaw + math.pi / 4.0
            right_yaw = state.yaw - math.pi / 4.0
            probe_d = min(1.5, cfg.window_size_m * 0.25)
            left_cost = local_cm.get_cost_world(
                state.x + probe_d * math.cos(left_yaw),
                state.y + probe_d * math.sin(left_yaw),
            )
            right_cost = local_cm.get_cost_world(
                state.x + probe_d * math.cos(right_yaw),
                state.y + probe_d * math.sin(right_yaw),
            )
            turn_dir = 1.0 if left_cost <= right_cost else -1.0
            recovery_w = float(np.clip(turn_dir * cfg.max_angular_vel * 0.5, w_min, w_max))
            return VelocityCommand(0.0, recovery_w)

        # Score valid candidates (higher is better)
        end_x = xs[:, -1]
        end_y = ys[:, -1]
        end_yaw = yaws[:, -1]

        end_dist = np.hypot(target_x - end_x, target_y - end_y)
        progress_score = (dist_to_target_now - end_dist) / max(cfg.max_linear_vel * cfg.predict_time, 1e-6)

        desired_yaw = np.arctan2(target_y - end_y, target_x - end_x)
        heading_err = np.abs((desired_yaw - end_yaw + math.pi) % (2.0 * math.pi) - math.pi)
        heading_score = 1.0 - (heading_err / math.pi)

        # Obstacle clearance score: penalize both average and peak inflation cost
        norm_costs = traj_costs.astype(np.float64) / _MAX_TRAVERSABLE_COST
        obstacle_penalty = 0.5 * norm_costs.mean(axis=1) + 0.5 * norm_costs.max(axis=1)
        clearance_score = 1.0 - obstacle_penalty

        vel_score = cand_v / max(cfg.max_linear_vel, 1e-6)

        # Discourage stalling in place when safe forward maneuvers are available
        has_moving = np.any(valid & (cand_v > 0.05))
        stall_penalty = np.where(has_moving & (cand_v <= 0.05), 1.5, 0.0)

        total_score = (
            cfg.progress_weight * progress_score
            + cfg.heading_weight * heading_score
            + cfg.clearance_weight * clearance_score
            + cfg.velocity_weight * vel_score
            - stall_penalty
        )
        total_score = np.where(valid, total_score, -np.inf)

        best_idx = int(np.argmax(total_score))
        best_v = float(cand_v[best_idx])
        best_w = float(cand_w[best_idx])

        # Slow down smoothly when approaching the final goal
        dist_to_goal = math.hypot(goal_x - state.x, goal_y - state.y)
        if dist_to_goal < cfg.lookahead_dist:
            scale = max(0.2, dist_to_goal / cfg.lookahead_dist)
            best_v = min(best_v, cfg.max_linear_vel * scale)

        return VelocityCommand(best_v, best_w)
