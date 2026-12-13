"""KORFEZ mission autonomy package: state machine, safety watchdog, and TEKNOFEST profiles."""

from .hybrid_autonomy import (
    AutonomyMode,
    ControlTickResult,
    HybridAutonomyConfig,
    HybridAutonomyController,
)
from .mission_profiles import (
    AutonomousDockingMission,
    BuoyChannelMission,
    BuoyGate,
    DockingTarget,
    DynamicObstacle,
    MissionProfile,
    MissionProgress,
    ObstacleAvoidanceMission,
    Waypoint,
    build_autonomous_docking_mission,
    build_buoy_channel_mission,
    build_obstacle_avoidance_mission,
)
from .state_machine import (
    Geofence,
    MissionAction,
    MissionState,
    MissionStateMachine,
    SafetyLimits,
    SafetyWatchdog,
    StateTransition,
    TelemetrySnapshot,
    WatchdogStatus,
)
from .tek2026_fsm import (
    CoursePhase,
    Teknofest2026Config,
    Teknofest2026MissionFSM,
)

__all__ = [
    "AutonomyMode",
    "AutonomousDockingMission",
    "BuoyChannelMission",
    "BuoyGate",
    "ControlTickResult",
    "DockingTarget",
    "DynamicObstacle",
    "Geofence",
    "HybridAutonomyConfig",
    "HybridAutonomyController",
    "MissionAction",
    "MissionProfile",
    "MissionProgress",
    "MissionState",
    "MissionStateMachine",
    "ObstacleAvoidanceMission",
    "SafetyLimits",
    "SafetyWatchdog",
    "StateTransition",
    "Teknofest2026Config",
    "Teknofest2026MissionFSM",
    "CoursePhase",
    "TelemetrySnapshot",
    "WatchdogStatus",
    "Waypoint",
    "build_autonomous_docking_mission",
    "build_buoy_channel_mission",
    "build_obstacle_avoidance_mission",
]
