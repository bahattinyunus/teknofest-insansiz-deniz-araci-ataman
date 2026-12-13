"""Perception and sensor fusion package for the SUNGUR-D Autonomous USV."""

from .buoy_detector import (
    BuoyColor,
    BuoyDetection,
    GateDetector,
    NavigationGate,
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
    "FusedObstacle",
    "GateDetector",
    "LidarScan",
    "MarineEKF",
    "NavigationGate",
    "SensorFusionTracker",
    "StatisticalOutlierRemoval",
    "TemporalPersistenceFilter",
    "normalize_angle",
    "polar_to_cartesian",
]
