"""WGS84 dd.ddddddd USB Waypoint Loader & Local ENU Coordinate Projection."""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
from typing import List, Tuple

EARTH_RADIUS_M = 6378137.0


@dataclass(frozen=True)
class GeoPoint:
    lat: float
    lon: float
    label: str = ""


class LocalENUProjector:
    """Projects decimal-degree (dd.ddddddd) GPS coordinates to local ENU meters."""

    def __init__(self, origin_lat: float, origin_lon: float) -> None:
        self.origin_lat = float(origin_lat)
        self.origin_lon = float(origin_lon)
        self._cos_lat0 = math.cos(math.radians(self.origin_lat))

    def geo_to_enu(self, lat: float, lon: float) -> Tuple[float, float]:
        d_lat = math.radians(lat - self.origin_lat)
        d_lon = math.radians(lon - self.origin_lon)
        east_m = d_lon * EARTH_RADIUS_M * self._cos_lat0
        north_m = d_lat * EARTH_RADIUS_M
        return (east_m, north_m)

    def enu_to_geo(self, east_m: float, north_m: float) -> Tuple[float, float]:
        lat = self.origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
        lon = self.origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * max(self._cos_lat0, 1e-6)))
        return (round(lat, 7), round(lon, 7))


def load_usb_waypoints(file_path: str | Path) -> List[GeoPoint]:
    """Parse TEKNOFEST USB waypoint file in dd.ddddddd decimal-degree format."""
    points: List[GeoPoint] = []
    for raw_line in Path(file_path).read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line or line.startswith("#"):
            continue
        parts = [p.strip() for p in line.replace(";", ",").split(",")]
        # Skip optional CSV header line
        try:
            lat = float(parts[0])
            lon = float(parts[1])
        except (ValueError, IndexError):
            continue
        label = parts[2] if len(parts) > 2 else f"GN{len(points) + 1}"
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
            raise ValueError(f"Invalid coordinate out of range: ({lat}, {lon})")
        points.append(GeoPoint(lat=lat, lon=lon, label=label))
    return points
