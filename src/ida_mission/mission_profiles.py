"""TEKNOFEST IDA mission profile definitions and waypoint progress tracking."""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Optional, Sequence

import numpy as np


def _wrap_angle(angle_rad: float) -> float:
    """Wrap an angle in radians to ``[-pi, pi]``."""
    return float((angle_rad + math.pi) % (2.0 * math.pi) - math.pi)


@dataclass(frozen=True)
class Waypoint:
    """Single 2D navigation waypoint in local ENU coordinates (meters)."""

    x: float
    y: float
    name: str = ""
    acceptance_radius_m: float = 1.5
    target_speed_mps: float = 1.2
    heading_rad: Optional[float] = None
    is_task_waypoint: bool = False

    def distance_to(self, position: tuple[float, float]) -> float:
        """Euclidean distance in meters from ``position`` to this waypoint."""
        return float(np.hypot(self.x - position[0], self.y - position[1]))

    def is_reached(self, position: tuple[float, float]) -> bool:
        """Return True when ``position`` lies within ``acceptance_radius_m``."""
        return self.distance_to(position) <= self.acceptance_radius_m


@dataclass(frozen=True)
class MissionProgress:
    """Snapshot of waypoint progression for any ``MissionProfile``."""

    total_waypoints: int
    completed_waypoints: int
    current_index: int
    percent_complete: float
    distance_to_current_m: float
    is_complete: bool


@dataclass
class MissionProfile:
    """Base mission profile with sequential waypoint tracking."""

    name: str
    waypoints: list[Waypoint]
    home_position: tuple[float, float] = (0.0, 0.0)
    default_acceptance_radius_m: float = 1.5
    current_index: int = 0

    @property
    def is_complete(self) -> bool:
        """Return True when every waypoint has been reached."""
        return self.current_index >= len(self.waypoints)

    @property
    def current_waypoint(self) -> Optional[Waypoint]:
        """Return the active target waypoint, or ``None`` if the mission is complete."""
        if self.is_complete:
            return None
        return self.waypoints[self.current_index]

    def update(self, position: tuple[float, float]) -> MissionProgress:
        """Advance waypoint index if ``position`` enters the current acceptance radius."""
        while not self.is_complete and self.waypoints[self.current_index].is_reached(position):
            self.current_index += 1

        total = len(self.waypoints)
        completed = min(self.current_index, total)
        pct = 100.0 if total == 0 else (completed / total) * 100.0
        dist = (
            0.0
            if self.current_waypoint is None
            else self.current_waypoint.distance_to(position)
        )
        return MissionProgress(
            total_waypoints=total,
            completed_waypoints=completed,
            current_index=self.current_index,
            percent_complete=pct,
            distance_to_current_m=dist,
            is_complete=self.is_complete,
        )

    def remaining_distance(self, position: tuple[float, float]) -> float:
        """Compute remaining straight-line path distance from ``position`` through all remaining waypoints."""
        if self.is_complete:
            return 0.0
        total_dist = self.waypoints[self.current_index].distance_to(position)
        for idx in range(self.current_index, len(self.waypoints) - 1):
            wp_a = self.waypoints[idx]
            wp_b = self.waypoints[idx + 1]
            total_dist += float(np.hypot(wp_b.x - wp_a.x, wp_b.y - wp_a.y))
        return total_dist

    def reset(self) -> None:
        """Reset waypoint progression to the first waypoint."""
        self.current_index = 0


@dataclass(frozen=True)
class BuoyGate:
    """Pair of red (port/left) and green (starboard/right) channel buoys."""

    left_buoy: tuple[float, float]
    right_buoy: tuple[float, float]
    name: str = ""

    @property
    def midpoint(self) -> tuple[float, float]:
        """Center point of the gate."""
        return (
            0.5 * (self.left_buoy[0] + self.right_buoy[0]),
            0.5 * (self.left_buoy[1] + self.right_buoy[1]),
        )

    @property
    def width_m(self) -> float:
        """Distance between the left and right buoys in meters."""
        return float(
            np.hypot(
                self.right_buoy[0] - self.left_buoy[0],
                self.right_buoy[1] - self.left_buoy[1],
            )
        )

    @property
    def passage_heading_rad(self) -> float:
        """Forward heading perpendicular to the gate line (left-to-right + 90 deg)."""
        dx = self.right_buoy[0] - self.left_buoy[0]
        dy = self.right_buoy[1] - self.left_buoy[1]
        return _wrap_angle(math.atan2(dy, dx) + math.pi / 2.0)


@dataclass
class BuoyChannelMission(MissionProfile):
    """TEKNOFEST Parkur 1: Autonomous navigation through a sequence of buoy gates."""

    gates: list[BuoyGate] = field(default_factory=list)


def build_buoy_channel_mission(
    gates: Sequence[BuoyGate],
    name: str = "TEKNOFEST Buoy Channel",
    acceptance_radius_m: float = 1.5,
    cruise_speed_mps: float = 1.2,
    home_position: tuple[float, float] = (0.0, 0.0),
) -> BuoyChannelMission:
    """Build a ``BuoyChannelMission`` whose waypoints are the gate midpoints."""
    waypoints = [
        Waypoint(
            x=gate.midpoint[0],
            y=gate.midpoint[1],
            name=gate.name or f"GATE-{idx + 1}",
            acceptance_radius_m=acceptance_radius_m,
            target_speed_mps=cruise_speed_mps,
            heading_rad=gate.passage_heading_rad,
        )
        for idx, gate in enumerate(gates)
    ]
    return BuoyChannelMission(
        name=name,
        waypoints=waypoints,
        home_position=home_position,
        default_acceptance_radius_m=acceptance_radius_m,
        gates=list(gates),
    )


@dataclass(frozen=True)
class DynamicObstacle:
    """Static or moving surface obstacle for the obstacle avoidance course."""

    position: tuple[float, float]
    velocity: tuple[float, float] = (0.0, 0.0)
    radius_m: float = 1.0
    obstacle_id: str = ""

    def predict_position(self, dt_s: float) -> tuple[float, float]:
        """Linearly extrapolate obstacle position ``dt_s`` seconds ahead."""
        return (
            self.position[0] + self.velocity[0] * dt_s,
            self.position[1] + self.velocity[1] * dt_s,
        )

    def clearance_from(self, position: tuple[float, float], dt_s: float = 0.0) -> float:
        """Surface-to-center clearance in meters (clamped at 0.0 on overlap)."""
        obs_pos = self.predict_position(dt_s)
        center_dist = float(np.hypot(obs_pos[0] - position[0], obs_pos[1] - position[1]))
        return max(0.0, center_dist - self.radius_m)


@dataclass
class ObstacleAvoidanceMission(MissionProfile):
    """TEKNOFEST Parkur 2: Waypoint navigation through static and dynamic obstacles."""

    obstacles: list[DynamicObstacle] = field(default_factory=list)
    safety_margin_m: float = 1.0

    def nearest_obstacle_distance(
        self, position: tuple[float, float], dt_s: float = 0.0
    ) -> float:
        """Return minimum surface clearance to any tracked obstacle in meters."""
        if not self.obstacles:
            return math.inf
        return min(obs.clearance_from(position, dt_s=dt_s) for obs in self.obstacles)

    def has_obstacle_within(
        self,
        position: tuple[float, float],
        threshold_m: Optional[float] = None,
        dt_s: float = 0.0,
    ) -> bool:
        """Return True if any obstacle is closer than ``threshold_m`` (defaults to ``safety_margin_m``)."""
        limit = self.safety_margin_m if threshold_m is None else threshold_m
        return self.nearest_obstacle_distance(position, dt_s=dt_s) <= limit


def build_obstacle_avoidance_mission(
    waypoint_coords: Sequence[tuple[float, float]],
    obstacles: Sequence[DynamicObstacle] = (),
    name: str = "TEKNOFEST Obstacle Avoidance",
    acceptance_radius_m: float = 1.5,
    cruise_speed_mps: float = 1.0,
    safety_margin_m: float = 1.0,
    home_position: tuple[float, float] = (0.0, 0.0),
) -> ObstacleAvoidanceMission:
    """Build an ``ObstacleAvoidanceMission`` from 2D coordinates and obstacle descriptors."""
    waypoints = [
        Waypoint(
            x=float(x),
            y=float(y),
            name=f"OA-WP-{idx + 1}",
            acceptance_radius_m=acceptance_radius_m,
            target_speed_mps=cruise_speed_mps,
        )
        for idx, (x, y) in enumerate(waypoint_coords)
    ]
    return ObstacleAvoidanceMission(
        name=name,
        waypoints=waypoints,
        home_position=home_position,
        default_acceptance_radius_m=acceptance_radius_m,
        obstacles=list(obstacles),
        safety_margin_m=safety_margin_m,
    )


@dataclass(frozen=True)
class DockingTarget:
    """Target docking bay geometry and speed profile."""

    position: tuple[float, float]
    dock_heading_rad: float
    approach_distance_m: float = 5.0
    approach_speed_mps: float = 0.8
    docking_speed_mps: float = 0.3
    acceptance_radius_m: float = 0.5
    bay_id: str = "BAY-1"


@dataclass
class AutonomousDockingMission(MissionProfile):
    """TEKNOFEST Parkur 3: Two-stage approach and low-speed autonomous docking."""

    docking_target: DockingTarget = field(
        default_factory=lambda: DockingTarget(position=(10.0, 0.0), dock_heading_rad=0.0)
    )

    @property
    def is_in_final_approach(self) -> bool:
        """Return True when the vehicle has passed staging and is on the final docking leg."""
        return not self.is_complete and self.current_index == len(self.waypoints) - 1

    def heading_error_rad(self, current_heading_rad: float) -> float:
        """Signed heading error in ``[-pi, pi]`` relative to ``dock_heading_rad``."""
        return _wrap_angle(self.docking_target.dock_heading_rad - current_heading_rad)

    def is_docked(
        self,
        position: tuple[float, float],
        heading_rad: float,
        max_heading_error_rad: float = 0.25,
    ) -> bool:
        """Return True if the vehicle is inside the dock bay with acceptable heading alignment."""
        dock_wp = self.waypoints[-1]
        pos_ok = dock_wp.is_reached(position)
        heading_ok = abs(self.heading_error_rad(heading_rad)) <= max_heading_error_rad
        return pos_ok and heading_ok


def build_autonomous_docking_mission(
    target: DockingTarget,
    name: str = "TEKNOFEST Autonomous Docking",
    staging_acceptance_radius_m: float = 1.2,
    home_position: tuple[float, float] = (0.0, 0.0),
) -> AutonomousDockingMission:
    """Build a two-stage ``AutonomousDockingMission`` (staging approach -> final dock)."""
    approach_x = target.position[0] - target.approach_distance_m * math.cos(
        target.dock_heading_rad
    )
    approach_y = target.position[1] - target.approach_distance_m * math.sin(
        target.dock_heading_rad
    )
    waypoints = [
        Waypoint(
            x=approach_x,
            y=approach_y,
            name=f"{target.bay_id}-APPROACH",
            acceptance_radius_m=staging_acceptance_radius_m,
            target_speed_mps=target.approach_speed_mps,
            heading_rad=target.dock_heading_rad,
            is_task_waypoint=False,
        ),
        Waypoint(
            x=target.position[0],
            y=target.position[1],
            name=f"{target.bay_id}-DOCK",
            acceptance_radius_m=target.acceptance_radius_m,
            target_speed_mps=target.docking_speed_mps,
            heading_rad=target.dock_heading_rad,
            is_task_waypoint=True,
        ),
    ]
    return AutonomousDockingMission(
        name=name,
        waypoints=waypoints,
        home_position=home_position,
        default_acceptance_radius_m=target.acceptance_radius_m,
        docking_target=target,
    )
