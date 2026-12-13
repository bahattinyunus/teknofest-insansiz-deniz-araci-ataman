"""TEKNOFEST 2026 İDA V1.2 Buoy Specifications & Target Verification."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum
from typing import Optional


class BuoyRole(str, Enum):
    EDGE = "edge"
    OBSTACLE = "obstacle"
    TARGET = "target"
    PERIMETER_EXCLUDE = "perimeter_exclude"


class TargetColor(str, Enum):
    BLACK = "black"   # RAL 9005
    RED = "red"       # RAL 3026
    GREEN = "green"   # RAL 6037


@dataclass(frozen=True)
class BuoySpec:
    role: BuoyRole
    shape: str
    ral_code: str
    color_name: str
    diameter_m: float
    height_m: float
    ignore_in_course: bool = False


# Official TEKNOFEST 2026 İDA V1.2 §5.5.2.1 buoy definitions
V1_2_BUOY_SPECS = {
    "edge_orange": BuoySpec(
        role=BuoyRole.EDGE,
        shape="pear",
        ral_code="RAL 2003",
        color_name="orange",
        diameter_m=0.30,
        height_m=0.50,
    ),
    "obstacle_yellow": BuoySpec(
        role=BuoyRole.OBSTACLE,
        shape="pear",
        ral_code="RAL 1026",
        color_name="yellow",
        diameter_m=0.30,
        height_m=0.50,
    ),
    "target_black": BuoySpec(
        role=BuoyRole.TARGET,
        shape="large_cylinder",
        ral_code="RAL 9005",
        color_name="black",
        diameter_m=0.64,
        height_m=0.95,
    ),
    "target_red": BuoySpec(
        role=BuoyRole.TARGET,
        shape="large_cylinder",
        ral_code="RAL 3026",
        color_name="red",
        diameter_m=0.64,
        height_m=0.95,
    ),
    "target_green": BuoySpec(
        role=BuoyRole.TARGET,
        shape="large_cylinder",
        ral_code="RAL 6037",
        color_name="green",
        diameter_m=0.64,
        height_m=0.95,
    ),
    "perimeter_white": BuoySpec(
        role=BuoyRole.PERIMETER_EXCLUDE,
        shape="sausage",
        ral_code="RAL 9003",
        color_name="white",
        diameter_m=0.30,
        height_m=1.20,
        ignore_in_course=True,
    ),
}


@dataclass(frozen=True)
class DetectedBuoy:
    buoy_key: str
    x_m: float
    y_m: float
    confidence: float
    measured_diameter_m: Optional[float] = None
    target_color: Optional[TargetColor] = None

    @property
    def spec(self) -> BuoySpec:
        return V1_2_BUOY_SPECS[self.buoy_key]

    @property
    def is_ignored_perimeter(self) -> bool:
        return self.spec.ignore_in_course


def verify_target_buoy(
    detection: DetectedBuoy,
    assigned_color: TargetColor,
    min_confidence: float = 0.65,
    diameter_tolerance_m: float = 0.25,
) -> bool:
    """Verify a Parkur-3 Kamikaze target detection to prevent TS3 wrong-target penalties."""
    if detection.is_ignored_perimeter or detection.spec.role != BuoyRole.TARGET:
        return False
    if detection.confidence < min_confidence:
        return False
    if detection.target_color != assigned_color:
        return False
    if detection.measured_diameter_m is not None:
        expected = detection.spec.diameter_m
        if abs(detection.measured_diameter_m - expected) > diameter_tolerance_m:
            return False
    return True
