"""Deterministic mission state machine and safety watchdog for SUNGUR-D USV."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Optional

import numpy as np


class MissionState(Enum):
    """High-level autonomy states for the SUNGUR-D Unmanned Surface Vehicle."""

    STANDBY = "STANDBY"
    SEARCHING = "SEARCHING"
    NAVIGATION = "NAVIGATION"
    OBSTACLE_AVOIDANCE = "OBSTACLE_AVOIDANCE"
    MISSION_TASK = "MISSION_TASK"
    RETURNING = "RETURNING"
    COMPLETED = "COMPLETED"
    EMERGENCY_STOP = "EMERGENCY_STOP"


@dataclass(frozen=True)
class Geofence:
    """Operational boundary defined by a circular radius and optional bounding box.

    Attributes:
        center_x: Center X coordinate in local ENU meters.
        center_y: Center Y coordinate in local ENU meters.
        max_radius_m: Maximum allowable radial distance from center in meters.
        min_x: Optional minimum X bound in meters.
        max_x: Optional maximum X bound in meters.
        min_y: Optional minimum Y bound in meters.
        max_y: Optional maximum Y bound in meters.
    """

    center_x: float = 0.0
    center_y: float = 0.0
    max_radius_m: float = 150.0
    min_x: Optional[float] = None
    max_x: Optional[float] = None
    min_y: Optional[float] = None
    max_y: Optional[float] = None

    def breach_distance(self, x: float, y: float) -> float:
        """Return how far outside the geofence ``(x, y)`` is in meters (0.0 if inside)."""
        radial_excess = max(
            0.0,
            float(np.hypot(x - self.center_x, y - self.center_y)) - self.max_radius_m,
        )
        box_excess = 0.0
        if self.min_x is not None and x < self.min_x:
            box_excess = max(box_excess, self.min_x - x)
        if self.max_x is not None and x > self.max_x:
            box_excess = max(box_excess, x - self.max_x)
        if self.min_y is not None and y < self.min_y:
            box_excess = max(box_excess, self.min_y - y)
        if self.max_y is not None and y > self.max_y:
            box_excess = max(box_excess, y - self.max_y)
        return max(radial_excess, box_excess)

    def contains(self, x: float, y: float) -> bool:
        """Return True if ``(x, y)`` lies within the geofence."""
        return self.breach_distance(x, y) == 0.0


@dataclass(frozen=True)
class SafetyLimits:
    """Safety thresholds for the SUNGUR-D 4S LiPo USV.

    Default battery thresholds follow 4S LiPo chemistry:
    - Nominal: 14.8 V (3.7 V/cell)
    - Warning (Return-to-Home): 14.0 V (3.5 V/cell)
    - Cutoff (Emergency Stop): 13.2 V (3.3 V/cell)
    """

    lipo_cells: int = 4
    warn_voltage_v: float = 14.0
    cutoff_voltage_v: float = 13.2
    heartbeat_timeout_s: float = 2.0
    collision_distance_m: float = 1.0
    geofence: Geofence = field(default_factory=Geofence)
    geofence_hard_margin_m: float = 5.0


@dataclass(frozen=True)
class TelemetrySnapshot:
    """Point-in-time vehicle telemetry consumed by the watchdog and state machine."""

    timestamp: float
    position: tuple[float, float] = (0.0, 0.0)
    heading_rad: float = 0.0
    velocity_mps: float = 0.0
    battery_voltage_v: float = 16.0
    last_heartbeat_s: Optional[float] = None
    min_obstacle_distance_m: float = math.inf
    obstacle_detected: bool = False
    target_acquired: bool = False
    mission_started: bool = False
    at_task_zone: bool = False
    task_completed: bool = False
    all_waypoints_reached: bool = False
    at_home: bool = False
    manual_e_stop: bool = False


@dataclass(frozen=True)
class WatchdogStatus:
    """Result of a single ``SafetyWatchdog.evaluate`` pass."""

    healthy: bool
    recommended_state: Optional[MissionState]
    violations: tuple[str, ...] = ()


@dataclass(frozen=True)
class StateTransition:
    """Immutable audit record of a state machine transition."""

    timestamp: float
    from_state: MissionState
    to_state: MissionState
    reason: str


@dataclass(frozen=True)
class MissionAction:
    """High-level directive emitted by ``MissionStateMachine.step``."""

    state: MissionState
    command: str
    max_speed_mps: float
    reason: str
    watchdog: WatchdogStatus


class SafetyWatchdog:
    """Monitors safety invariants and escalates to ``RETURNING`` or ``EMERGENCY_STOP``."""

    def __init__(self, limits: Optional[SafetyLimits] = None) -> None:
        self.limits = limits or SafetyLimits()

    def evaluate(self, snapshot: TelemetrySnapshot) -> WatchdogStatus:
        """Evaluate all safety checks against ``snapshot``."""
        violations: list[str] = []
        emergency = False
        return_home = False

        # 1. Manual E-Stop
        if snapshot.manual_e_stop:
            violations.append("Manual emergency stop engaged")
            emergency = True

        # 2. 4S LiPo battery voltage monitoring
        if snapshot.battery_voltage_v <= self.limits.cutoff_voltage_v:
            violations.append(
                f"Battery critical ({snapshot.battery_voltage_v:.2f}V <= "
                f"{self.limits.cutoff_voltage_v:.2f}V 4S LiPo cutoff)"
            )
            emergency = True
        elif snapshot.battery_voltage_v <= self.limits.warn_voltage_v:
            violations.append(
                f"Battery low ({snapshot.battery_voltage_v:.2f}V <= "
                f"{self.limits.warn_voltage_v:.2f}V RTH threshold)"
            )
            return_home = True

        # 3. Ground-station / onboard heartbeat timeout
        last_hb = (
            snapshot.timestamp
            if snapshot.last_heartbeat_s is None
            else snapshot.last_heartbeat_s
        )
        hb_age = snapshot.timestamp - last_hb
        if hb_age > self.limits.heartbeat_timeout_s:
            violations.append(
                f"Heartbeat timeout ({hb_age:.2f}s > {self.limits.heartbeat_timeout_s:.2f}s)"
            )
            emergency = True

        # 4. Imminent collision proximity
        if snapshot.min_obstacle_distance_m <= self.limits.collision_distance_m:
            violations.append(
                f"Collision proximity breach ({snapshot.min_obstacle_distance_m:.2f}m <= "
                f"{self.limits.collision_distance_m:.2f}m)"
            )
            emergency = True

        # 5. Geofence boundary check
        x, y = snapshot.position
        breach_m = self.limits.geofence.breach_distance(x, y)
        if breach_m > 0.0:
            if breach_m >= self.limits.geofence_hard_margin_m:
                violations.append(
                    f"Geofence hard breach ({breach_m:.2f}m outside boundary)"
                )
                emergency = True
            else:
                violations.append(
                    f"Geofence soft breach ({breach_m:.2f}m outside boundary)"
                )
                return_home = True

        if emergency:
            return WatchdogStatus(
                healthy=False,
                recommended_state=MissionState.EMERGENCY_STOP,
                violations=tuple(violations),
            )
        if return_home:
            return WatchdogStatus(
                healthy=False,
                recommended_state=MissionState.RETURNING,
                violations=tuple(violations),
            )
        return WatchdogStatus(healthy=True, recommended_state=None, violations=())


class MissionStateMachine:
    """Deterministic finite state machine governing SUNGUR-D mission execution."""

    ALLOWED_TRANSITIONS: dict[MissionState, frozenset[MissionState]] = {
        MissionState.STANDBY: frozenset(
            {
                MissionState.SEARCHING,
                MissionState.NAVIGATION,
                MissionState.RETURNING,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.SEARCHING: frozenset(
            {
                MissionState.NAVIGATION,
                MissionState.OBSTACLE_AVOIDANCE,
                MissionState.RETURNING,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.NAVIGATION: frozenset(
            {
                MissionState.SEARCHING,
                MissionState.OBSTACLE_AVOIDANCE,
                MissionState.MISSION_TASK,
                MissionState.RETURNING,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.OBSTACLE_AVOIDANCE: frozenset(
            {
                MissionState.SEARCHING,
                MissionState.NAVIGATION,
                MissionState.MISSION_TASK,
                MissionState.RETURNING,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.MISSION_TASK: frozenset(
            {
                MissionState.NAVIGATION,
                MissionState.OBSTACLE_AVOIDANCE,
                MissionState.RETURNING,
                MissionState.COMPLETED,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.RETURNING: frozenset(
            {
                MissionState.OBSTACLE_AVOIDANCE,
                MissionState.COMPLETED,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.COMPLETED: frozenset(
            {
                MissionState.STANDBY,
                MissionState.EMERGENCY_STOP,
            }
        ),
        MissionState.EMERGENCY_STOP: frozenset(
            {
                MissionState.STANDBY,
            }
        ),
    }

    _STATE_COMMANDS: dict[MissionState, tuple[str, float]] = {
        MissionState.STANDBY: ("HOLD_POSITION", 0.0),
        MissionState.SEARCHING: ("SCAN_AREA", 0.8),
        MissionState.NAVIGATION: ("FOLLOW_PATH", 1.5),
        MissionState.OBSTACLE_AVOIDANCE: ("AVOID_OBSTACLE", 0.9),
        MissionState.MISSION_TASK: ("EXECUTE_TASK", 0.4),
        MissionState.RETURNING: ("RETURN_TO_HOME", 1.2),
        MissionState.COMPLETED: ("HOLD_POSITION", 0.0),
        MissionState.EMERGENCY_STOP: ("CUT_THRUST", 0.0),
    }

    def __init__(
        self,
        watchdog: Optional[SafetyWatchdog] = None,
        initial_state: MissionState = MissionState.STANDBY,
    ) -> None:
        self.watchdog = watchdog or SafetyWatchdog()
        self._state: MissionState = initial_state
        self._pre_avoidance_state: MissionState = MissionState.NAVIGATION
        self._history: list[StateTransition] = []

    @property
    def state(self) -> MissionState:
        """Current mission state."""
        return self._state

    @property
    def history(self) -> tuple[StateTransition, ...]:
        """Immutable snapshot of all recorded state transitions."""
        return tuple(self._history)

    def can_transition(self, target: MissionState) -> bool:
        """Return True if transitioning from the current state to ``target`` is allowed."""
        return target in self.ALLOWED_TRANSITIONS[self._state]

    def transition_to(
        self, target: MissionState, timestamp: float, reason: str
    ) -> bool:
        """Attempt a guarded transition to ``target``, logging it if valid."""
        if target == self._state:
            return False
        if not self.can_transition(target):
            return False

        if target == MissionState.OBSTACLE_AVOIDANCE and self._state in (
            MissionState.SEARCHING,
            MissionState.NAVIGATION,
            MissionState.MISSION_TASK,
            MissionState.RETURNING,
        ):
            self._pre_avoidance_state = self._state

        self._history.append(
            StateTransition(
                timestamp=timestamp,
                from_state=self._state,
                to_state=target,
                reason=reason,
            )
        )
        self._state = target
        return True

    def reset(self, timestamp: float = 0.0, reason: str = "Operator reset") -> bool:
        """Reset from ``EMERGENCY_STOP`` or ``COMPLETED`` back to ``STANDBY``."""
        if self._state == MissionState.STANDBY:
            return False
        return self.transition_to(MissionState.STANDBY, timestamp, reason)

    def step(self, snapshot: TelemetrySnapshot) -> MissionAction:
        """Evaluate telemetry, apply safety & mission transitions, and return an action."""
        watchdog_status = self.watchdog.evaluate(snapshot)
        reason = "Nominal operation"

        # Priority 1: Watchdog emergency stop overrides every active state
        if watchdog_status.recommended_state == MissionState.EMERGENCY_STOP:
            reason = "; ".join(watchdog_status.violations)
            self.transition_to(MissionState.EMERGENCY_STOP, snapshot.timestamp, reason)
            return self._build_action(reason, watchdog_status)

        # Terminal / latched states remain latched until explicit reset()
        if self._state == MissionState.EMERGENCY_STOP:
            return self._build_action("Latched in EMERGENCY_STOP awaiting reset", watchdog_status)
        if self._state == MissionState.COMPLETED:
            return self._build_action("Mission completed", watchdog_status)

        # Priority 2: Watchdog Return-to-Home escalation
        if watchdog_status.recommended_state == MissionState.RETURNING:
            reason = "; ".join(watchdog_status.violations)
            if self._state != MissionState.RETURNING:
                self.transition_to(MissionState.RETURNING, snapshot.timestamp, reason)
            elif snapshot.at_home:
                reason = "Reached home during safety RTH"
                self.transition_to(MissionState.COMPLETED, snapshot.timestamp, reason)
            return self._build_action(reason, watchdog_status)

        # Priority 3: Deterministic mission state transitions
        if self._state == MissionState.STANDBY:
            if snapshot.mission_started:
                if snapshot.target_acquired:
                    reason = "Mission started with target acquired"
                    self.transition_to(MissionState.NAVIGATION, snapshot.timestamp, reason)
                else:
                    reason = "Mission started; searching for target"
                    self.transition_to(MissionState.SEARCHING, snapshot.timestamp, reason)

        elif self._state == MissionState.SEARCHING:
            if snapshot.obstacle_detected:
                reason = "Obstacle detected during search"
                self.transition_to(MissionState.OBSTACLE_AVOIDANCE, snapshot.timestamp, reason)
            elif snapshot.target_acquired:
                reason = "Target acquired; engaging navigation"
                self.transition_to(MissionState.NAVIGATION, snapshot.timestamp, reason)

        elif self._state == MissionState.NAVIGATION:
            if snapshot.obstacle_detected:
                reason = "Obstacle detected on navigation path"
                self.transition_to(MissionState.OBSTACLE_AVOIDANCE, snapshot.timestamp, reason)
            elif snapshot.at_task_zone:
                reason = "Entered mission task zone"
                self.transition_to(MissionState.MISSION_TASK, snapshot.timestamp, reason)
            elif snapshot.all_waypoints_reached:
                reason = "All mission waypoints reached; returning to home"
                self.transition_to(MissionState.RETURNING, snapshot.timestamp, reason)

        elif self._state == MissionState.OBSTACLE_AVOIDANCE:
            if not snapshot.obstacle_detected:
                resume_state = self._pre_avoidance_state
                reason = f"Obstacle cleared; resuming {resume_state.value}"
                self.transition_to(resume_state, snapshot.timestamp, reason)

        elif self._state == MissionState.MISSION_TASK:
            if snapshot.obstacle_detected:
                reason = "Obstacle detected during mission task"
                self.transition_to(MissionState.OBSTACLE_AVOIDANCE, snapshot.timestamp, reason)
            elif snapshot.task_completed:
                if snapshot.all_waypoints_reached:
                    reason = "Mission task completed; returning to home"
                    self.transition_to(MissionState.RETURNING, snapshot.timestamp, reason)
                else:
                    reason = "Mission task completed; resuming navigation"
                    self.transition_to(MissionState.NAVIGATION, snapshot.timestamp, reason)

        elif self._state == MissionState.RETURNING:
            if snapshot.obstacle_detected:
                reason = "Obstacle detected while returning home"
                self.transition_to(MissionState.OBSTACLE_AVOIDANCE, snapshot.timestamp, reason)
            elif snapshot.at_home:
                reason = "Arrived at home dock"
                self.transition_to(MissionState.COMPLETED, snapshot.timestamp, reason)

        return self._build_action(reason, watchdog_status)

    def _build_action(self, reason: str, watchdog_status: WatchdogStatus) -> MissionAction:
        command, max_speed = self._STATE_COMMANDS[self._state]
        return MissionAction(
            state=self._state,
            command=command,
            max_speed_mps=max_speed,
            reason=reason,
            watchdog=watchdog_status,
        )
