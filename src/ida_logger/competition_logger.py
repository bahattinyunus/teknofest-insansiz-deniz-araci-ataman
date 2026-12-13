"""TEKNOFEST 2026 §4.2 Mandatory 3-File Post-Run USB Delivery Logger & Schema Validator."""

from __future__ import annotations

import csv
from dataclasses import dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, List, Optional
import numpy as np


MANDATORY_TELEMETRY_HEADERS = [
    "timestamp",
    "latitude",
    "longitude",
    "ground_speed",
    "roll",
    "pitch",
    "heading",
    "speed_setpoint",
    "heading_setpoint",
    "thrust_left_n",
    "thrust_right_n",
    "voltage",
    "current",
    "mission_state",
]


@dataclass(frozen=True)
class TelemetryRecord:
    timestamp: str
    latitude: float
    longitude: float
    ground_speed: float
    roll: float
    pitch: float
    heading: float
    speed_setpoint: float
    heading_setpoint: float
    thrust_left_n: float
    thrust_right_n: float
    voltage: float
    current: float
    mission_state: str


class CompetitionDataLogger:
    """Records >=1 Hz telemetry CSV (File 2) & local costmap snapshots (File 3) for 20-min USB delivery."""

    def __init__(self, output_dir: str | Path, run_id: Optional[str] = None) -> None:
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)
        stamp = run_id or datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
        self.telemetry_csv_path = self.output_dir / f"sungur_telemetry_{stamp}.csv"
        self.costmap_npz_path = self.output_dir / f"sungur_costmap_{stamp}.npz"
        self._records: List[TelemetryRecord] = []
        self._costmap_frames: List[np.ndarray] = []
        self._costmap_timestamps: List[str] = []

    def log_telemetry(self, rec: TelemetryRecord) -> None:
        self._records.append(rec)

    def log_costmap(self, timestamp_iso: str, costmap_uint8: np.ndarray) -> None:
        self._costmap_timestamps.append(timestamp_iso)
        self._costmap_frames.append(np.asarray(costmap_uint8, dtype=np.uint8))

    def flush(self) -> Path:
        with self.telemetry_csv_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(MANDATORY_TELEMETRY_HEADERS)
            for r in self._records:
                writer.writerow([
                    r.timestamp,
                    f"{r.latitude:.7f}",
                    f"{r.longitude:.7f}",
                    f"{r.ground_speed:.3f}",
                    f"{r.roll:.3f}",
                    f"{r.pitch:.3f}",
                    f"{r.heading:.2f}",
                    f"{r.speed_setpoint:.3f}",
                    f"{r.heading_setpoint:.2f}",
                    f"{r.thrust_left_n:.2f}",
                    f"{r.thrust_right_n:.2f}",
                    f"{r.voltage:.2f}",
                    f"{r.current:.2f}",
                    r.mission_state,
                ])
        if self._costmap_frames:
            np.savez_compressed(
                self.costmap_npz_path,
                timestamps=np.array(self._costmap_timestamps),
                frames=np.stack(self._costmap_frames, axis=0),
            )
        return self.telemetry_csv_path


def validate_telemetry_csv(csv_path: str | Path) -> List[str]:
    """Validate a CSV file against TEKNOFEST 2026 §4.2 File 2 mandatory column requirements."""
    errors: List[str] = []
    path = Path(csv_path)
    if not path.exists():
        return [f"File not found: {path}"]

    with path.open("r", encoding="utf-8") as f:
        reader = csv.reader(f)
        header = next(reader, None)
        if not header:
            return ["CSV file is empty (missing header row)."]
        required_subset = {
            "timestamp",
            "latitude",
            "longitude",
            "ground_speed",
            "roll",
            "pitch",
            "heading",
            "speed_setpoint",
            "heading_setpoint",
        }
        missing = sorted(required_subset - set(header))
        if missing:
            errors.append(f"Missing mandatory TEKNOFEST §4.2 columns: {', '.join(missing)}")
        row_count = sum(1 for _ in reader)
        if row_count == 0:
            errors.append("CSV contains header only and zero telemetry rows.")
    return errors
