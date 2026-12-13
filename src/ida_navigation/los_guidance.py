"""Line-of-Sight (LOS) Guidance Controller for Smooth USV Path Tracking."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence, Tuple


@dataclass(frozen=True)
class GuidanceSetpoint:
    speed_setpoint_mps: float
    heading_setpoint_rad: float
    lookahead_xy: Tuple[float, float]
    distance_to_goal_m: float


class LOSGuidance:
    def __init__(
        self,
        lookahead_m: float = 3.0,
        cruise_speed_mps: float = 1.4,
        min_speed_mps: float = 0.45,
        slowdown_radius_m: float = 3.5,
    ) -> None:
        self.lookahead_m = float(lookahead_m)
        self.cruise_speed_mps = float(cruise_speed_mps)
        self.min_speed_mps = float(min_speed_mps)
        self.slowdown_radius_m = float(slowdown_radius_m)

    def compute(
        self,
        robot_xy: Tuple[float, float],
        robot_yaw_rad: float,
        path_xy: Sequence[Tuple[float, float]],
    ) -> GuidanceSetpoint:
        if not path_xy:
            return GuidanceSetpoint(0.0, robot_yaw_rad, robot_xy, 0.0)

        rx, ry = robot_xy
        gx, gy = path_xy[-1]
        dist_to_goal = math.hypot(gx - rx, gy - ry)

        # Find first waypoint along path at least lookahead_m ahead of closest point
        closest_idx = min(range(len(path_xy)), key=lambda i: math.hypot(path_xy[i][0] - rx, path_xy[i][1] - ry))
        lookahead_pt = path_xy[-1]
        for pt in path_xy[closest_idx:]:
            if math.hypot(pt[0] - rx, pt[1] - ry) >= self.lookahead_m:
                lookahead_pt = pt
                break

        heading_sp = math.atan2(lookahead_pt[1] - ry, lookahead_pt[0] - rx)
        heading_err = abs(math.atan2(math.sin(heading_sp - robot_yaw_rad), math.cos(heading_sp - robot_yaw_rad)))

        # Reduce speed gracefully on sharp turns or final approach
        turn_scale = max(0.35, math.cos(min(heading_err, math.pi / 2.0)))
        approach_scale = min(1.0, dist_to_goal / max(self.slowdown_radius_m, 0.5))
        speed_sp = max(self.min_speed_mps, self.cruise_speed_mps * turn_scale * max(approach_scale, 0.4))
        if dist_to_goal < 0.35:
            speed_sp = 0.0

        return GuidanceSetpoint(
            speed_setpoint_mps=speed_sp,
            heading_setpoint_rad=heading_sp,
            lookahead_xy=lookahead_pt,
            distance_to_goal_m=dist_to_goal,
        )
