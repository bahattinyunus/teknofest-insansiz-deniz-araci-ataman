"""Buoy detection data structures and red-green navigation gate detector.

Identifies valid marine navigation gates (default: red buoy on port/left,
green buoy on starboard/right in vessel body frame where +x is forward and
+y is left), computes gate geometry (midpoint, width, passage heading), and
prioritizes the nearest valid gate ahead of the vessel.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal, Sequence

import numpy as np

BuoyColor = Literal["red", "green", "yellow", "black"]
VALID_BUOY_COLORS: frozenset[str] = frozenset({"red", "green", "yellow", "black"})


@dataclass
class BuoyDetection:
    """Single detected marine buoy in 2D Cartesian coordinates.

    Attributes:
        color: Semantic buoy color (``'red'``, ``'green'``, ``'yellow'``, or ``'black'``).
        x: Longitudinal coordinate in meters (+x forward in vessel frame).
        y: Lateral coordinate in meters (+y port/left in vessel frame).
        confidence: Detection confidence in ``[0.0, 1.0]``.
        radius_m: Estimated buoy radius in meters.
    """

    color: BuoyColor
    x: float
    y: float
    confidence: float = 1.0
    radius_m: float = 0.25

    def __post_init__(self) -> None:
        if self.color not in VALID_BUOY_COLORS:
            raise ValueError(
                f"Invalid buoy color {self.color!r}; expected one of {sorted(VALID_BUOY_COLORS)}"
            )
        if not (0.0 <= self.confidence <= 1.0):
            raise ValueError(
                f"confidence must be in [0.0, 1.0], got {self.confidence}"
            )
        if self.radius_m <= 0.0:
            raise ValueError(f"radius_m must be > 0, got {self.radius_m}")


@dataclass(frozen=True)
class NavigationGate:
    """Validated buoy navigation gate with passage geometry.

    Attributes:
        left_buoy: Port-side buoy (red under default convention).
        right_buoy: Starboard-side buoy (green under default convention).
        midpoint: ``(mx, my)`` coordinates of the gate center in meters.
        width_m: Euclidean distance between the two buoys in meters.
        heading_rad: Passage heading angle in radians in ``[-pi, pi]``.
        heading_vector: Unit vector ``(ux, uy)`` pointing through the gate.
        distance_m: Euclidean distance from the vessel position to the midpoint.
    """

    left_buoy: BuoyDetection
    right_buoy: BuoyDetection
    midpoint: tuple[float, float]
    width_m: float
    heading_rad: float
    heading_vector: tuple[float, float]
    distance_m: float


class GateDetector:
    """Detects and prioritizes valid red-green buoy navigation gates.

    Convention (vessel body frame, ROS REP-103 / ENU):
        - ``+x`` points forward (bow), ``+y`` points left (port), ``-y`` points right (starboard).
        - By default, ``left_color='red'`` and ``right_color='green'``.
        - For a pair ``(left_buoy, right_buoy)``, the vector from left to right is
          ``(dx, dy) = (right.x - left.x, right.y - left.y)``. Rotating this
          vector by +90 degrees counter-clockwise gives ``(-dy, dx)``, which
          points forward through the gate with ``left_buoy`` on the port side
          and ``right_buoy`` on the starboard side.
    """

    def __init__(
        self,
        left_color: BuoyColor = "red",
        right_color: BuoyColor = "green",
        min_gate_width_m: float = 1.5,
        max_gate_width_m: float = 15.0,
        min_confidence: float = 0.3,
        min_forward_x: float = 0.0,
    ) -> None:
        if left_color not in VALID_BUOY_COLORS or right_color not in VALID_BUOY_COLORS:
            raise ValueError("left_color and right_color must be valid buoy colors")
        if left_color == right_color:
            raise ValueError("left_color and right_color must be distinct")
        if min_gate_width_m <= 0.0:
            raise ValueError(f"min_gate_width_m must be > 0, got {min_gate_width_m}")
        if max_gate_width_m <= min_gate_width_m:
            raise ValueError(
                f"max_gate_width_m ({max_gate_width_m}) must be > min_gate_width_m ({min_gate_width_m})"
            )
        if not (0.0 <= min_confidence <= 1.0):
            raise ValueError(
                f"min_confidence must be in [0.0, 1.0], got {min_confidence}"
            )

        self.left_color: BuoyColor = left_color
        self.right_color: BuoyColor = right_color
        self.min_gate_width_m = min_gate_width_m
        self.max_gate_width_m = max_gate_width_m
        self.min_confidence = min_confidence
        self.min_forward_x = min_forward_x

    def detect_gates(
        self,
        detections: Sequence[BuoyDetection],
        vessel_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> list[NavigationGate]:
        """Identify all valid navigation gates ahead of the vessel, nearest first.

        Args:
            detections: Sequence of ``BuoyDetection`` objects in either vessel
                frame (use default ``vessel_pose=(0.0, 0.0, 0.0)``) or world
                frame (pass ``vessel_pose=(vx, vy, vyaw)``).
            vessel_pose: ``(x, y, yaw_rad)`` of the USV in the same frame as
                ``detections``.

        Returns:
            List of ``NavigationGate`` objects sorted by ``distance_m`` ascending.
        """
        vx, vy, vyaw = vessel_pose
        fwd_x = math.cos(vyaw)
        fwd_y = math.sin(vyaw)

        left_buoys = [
            b
            for b in detections
            if b.color == self.left_color and b.confidence >= self.min_confidence
        ]
        right_buoys = [
            b
            for b in detections
            if b.color == self.right_color and b.confidence >= self.min_confidence
        ]

        valid_gates: list[NavigationGate] = []

        for lb in left_buoys:
            for rb in right_buoys:
                dx = rb.x - lb.x
                dy = rb.y - lb.y
                width = float(np.hypot(dx, dy))
                if width < self.min_gate_width_m or width > self.max_gate_width_m:
                    continue

                # Passage direction: +90 deg CCW rotation of (left -> right) vector
                ux = -dy / width
                uy = dx / width

                # Gate orientation must face forward relative to vessel heading
                # (enforces left_color on port side and right_color on starboard side)
                if (ux * fwd_x + uy * fwd_y) <= 0.0:
                    continue

                mx = 0.5 * (lb.x + rb.x)
                my = 0.5 * (lb.y + rb.y)

                rel_x = mx - vx
                rel_y = my - vy
                forward_proj = rel_x * fwd_x + rel_y * fwd_y
                if forward_proj <= self.min_forward_x:
                    continue

                distance = float(np.hypot(rel_x, rel_y))
                heading_rad = float(math.atan2(uy, ux))

                valid_gates.append(
                    NavigationGate(
                        left_buoy=lb,
                        right_buoy=rb,
                        midpoint=(mx, my),
                        width_m=width,
                        heading_rad=heading_rad,
                        heading_vector=(ux, uy),
                        distance_m=distance,
                    )
                )

        valid_gates.sort(key=lambda g: g.distance_m)
        return valid_gates

    def select_target_gate(
        self,
        detections: Sequence[BuoyDetection],
        vessel_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> NavigationGate | None:
        """Return the nearest valid navigation gate ahead of the vessel, or ``None``."""
        gates = self.detect_gates(detections, vessel_pose=vessel_pose)
        return gates[0] if gates else None
