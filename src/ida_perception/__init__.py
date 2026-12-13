"""Perception and sensor fusion package for the ATAMAN Autonomous USV."""

from .buoy_detector import (
    BuoyColor,
    BuoyDetection,
    GateDetector,
    NavigationGate,
)
from .buoy_specs import (
    BuoyRole,
    BuoySpec,
    DetectedBuoy,
    TargetColor,
    V1_2_BUOY_SPECS,
    verify_target_buoy,
)
from .ekf_fusion import (
    FusedObstacle,
    MarineEKF,
    SensorFusionTracker,
    normalize_angle,
)
from .lidar_filter import (
    LidarScan,
    StatisticalOutlierRemoval,
    TemporalPersistenceFilter,
    polar_to_cartesian,
)

__all__ = [
    "BuoyColor",
    "BuoyDetection",
    "BuoyRole",
    "BuoySpec",
    "DetectedBuoy",
    "FusedObstacle",
    "GateDetector",
    "LidarScan",
    "MarineEKF",
    "NavigationGate",
    "SensorFusionTracker",
    "StatisticalOutlierRemoval",
    "TargetColor",
    "TemporalPersistenceFilter",
    "V1_2_BUOY_SPECS",
    "normalize_angle",
    "polar_to_cartesian",
    "verify_target_buoy",
]
