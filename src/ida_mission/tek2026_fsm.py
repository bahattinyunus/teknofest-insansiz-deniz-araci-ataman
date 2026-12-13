"""TEKNOFEST 2026 Deterministic 3-Course Mission Manager (Parkur-1 -> Parkur-2 -> Parkur-3 Kamikaze)."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import List, Optional, Tuple
from ida_perception.buoy_specs import DetectedBuoy, TargetColor, verify_target_buoy


class CoursePhase(str, Enum):
    STANDBY = "STANDBY"
    MISSION_UPLOAD = "MISSION_UPLOAD"
    PARKUR_1 = "PARKUR_1"
    PARKUR_2 = "PARKUR_2"
    PARKUR_3_KAMIKAZE = "PARKUR_3_KAMIKAZE"
    MANUAL_RETURN = "MANUAL_RETURN"
    E_STOP = "E_STOP"


@dataclass
class Teknofest2026Config:
    parkur1_waypoints: List[Tuple[float, float]] = field(default_factory=list)
    parkur2_waypoints: List[Tuple[float, float]] = field(default_factory=list)
    parkur3_search_point: Tuple[float, float] = (0.0, 0.0)
    use_uav_relay: bool = False
    assigned_target_color: Optional[TargetColor] = None
    waypoint_acceptance_radius_m: float = 1.8
    kamikaze_contact_radius_m: float = 1.0
    ts3_confirm_frames: int = 3
    mission_timeout_s: float = 1200.0  # 20 minutes
    critical_voltage_v: float = 13.6


class Teknofest2026MissionFSM:
    """Enforces TEKNOFEST 2026 §5.5.3.1: wireless-only start, post-start command lock, auto transitions."""

    def __init__(self, config: Teknofest2026Config) -> None:
        self.config = config
        self.phase = CoursePhase.STANDBY
        self._p1_idx = 0
        self._p2_idx = 0
        self._mission_started = False
        self._start_time_s: Optional[float] = None
        self._target_confirm_count = 0
        self._locked_target_xy: Optional[Tuple[float, float]] = None
        self.target_engaged = False

    @property
    def active_target_xy(self) -> Optional[Tuple[float, float]]:
        if self.phase == CoursePhase.PARKUR_1 and self._p1_idx < len(self.config.parkur1_waypoints):
            return self.config.parkur1_waypoints[self._p1_idx]
        if self.phase == CoursePhase.PARKUR_2 and self._p2_idx < len(self.config.parkur2_waypoints):
            return self.config.parkur2_waypoints[self._p2_idx]
        if self.phase == CoursePhase.PARKUR_3_KAMIKAZE:
            return self._locked_target_xy or self.config.parkur3_search_point
        return None

    @property
    def kamikaze_exempt_xy(self) -> Optional[Tuple[float, float]]:
        if self.phase == CoursePhase.PARKUR_3_KAMIKAZE and self._locked_target_xy is not None:
            return self._locked_target_xy
        return None

    def upload_mission(self, target_color: Optional[TargetColor] = None) -> None:
        if self._mission_started:
            raise RuntimeError("TEKNOFEST §5.5.3.1 violation: cannot upload mission or color after start.")
        if target_color is not None:
            self.config.assigned_target_color = target_color
        self.phase = CoursePhase.MISSION_UPLOAD

    def start_mission_wireless(self, current_time_s: float) -> None:
        if self.phase != CoursePhase.MISSION_UPLOAD:
            raise RuntimeError("Mission must be uploaded via YKİ before wireless start.")
        if not self.config.use_uav_relay and self.config.assigned_target_color is None:
            raise RuntimeError("Non-UAV runs require target color upload BEFORE mission start.")
        self._mission_started = True
        self._start_time_s = current_time_s
        self.phase = CoursePhase.PARKUR_1 if self.config.parkur1_waypoints else CoursePhase.PARKUR_2

    def receive_uav_color_relay(self, color: TargetColor) -> None:
        if not self.config.use_uav_relay:
            raise RuntimeError("Post-start target color update forbidden in non-UAV mode.")
        self.config.assigned_target_color = color

    def trigger_estop(self) -> None:
        self.phase = CoursePhase.E_STOP

    def step(
        self,
        current_time_s: float,
        robot_xy: Tuple[float, float],
        voltage_v: float,
        detections: Optional[List[DetectedBuoy]] = None,
    ) -> CoursePhase:
        if self.phase in (CoursePhase.STANDBY, CoursePhase.MISSION_UPLOAD, CoursePhase.MANUAL_RETURN, CoursePhase.E_STOP):
            return self.phase

        if voltage_v < self.config.critical_voltage_v:
            self.phase = CoursePhase.E_STOP
            return self.phase

        if self._start_time_s is not None and (current_time_s - self._start_time_s) > self.config.mission_timeout_s:
            self.phase = CoursePhase.MANUAL_RETURN
            return self.phase

        rx, ry = robot_xy

        if self.phase == CoursePhase.PARKUR_1:
            wx, wy = self.config.parkur1_waypoints[self._p1_idx]
            if math.hypot(wx - rx, wy - ry) <= self.config.waypoint_acceptance_radius_m:
                self._p1_idx += 1
                if self._p1_idx >= len(self.config.parkur1_waypoints):
                    self.phase = CoursePhase.PARKUR_2 if self.config.parkur2_waypoints else CoursePhase.PARKUR_3_KAMIKAZE
            return self.phase

        if self.phase == CoursePhase.PARKUR_2:
            wx, wy = self.config.parkur2_waypoints[self._p2_idx]
            if math.hypot(wx - rx, wy - ry) <= self.config.waypoint_acceptance_radius_m:
                self._p2_idx += 1
                if self._p2_idx >= len(self.config.parkur2_waypoints):
                    self.phase = CoursePhase.PARKUR_3_KAMIKAZE
            return self.phase

        if self.phase == CoursePhase.PARKUR_3_KAMIKAZE:
            assigned = self.config.assigned_target_color
            if assigned is not None and detections:
                verified = [d for d in detections if verify_target_buoy(d, assigned)]
                if verified:
                    best = max(verified, key=lambda d: d.confidence)
                    self._target_confirm_count += 1
                    if self._target_confirm_count >= self.config.ts3_confirm_frames:
                        self._locked_target_xy = (best.x_m, best.y_m)

            if self._locked_target_xy is not None:
                tx, ty = self._locked_target_xy
                if math.hypot(tx - rx, ty - ry) <= self.config.kamikaze_contact_radius_m:
                    self.target_engaged = True
                    self.phase = CoursePhase.MANUAL_RETURN
            return self.phase

        return self.phase
