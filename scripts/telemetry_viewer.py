"""SUNGUR-D USV telemetry analysis and high-DPI visualization CLI."""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
from typing import Optional

import numpy as np
import pandas as pd

DEFAULT_INPUT = os.path.join("docs", "reports", "sim_telemetry_001.csv")


def _extract_elapsed_seconds(df: pd.DataFrame) -> np.ndarray:
    """Convert the ``timestamp`` column to elapsed seconds starting at 0.0."""
    if "timestamp" not in df.columns or len(df) == 0:
        return np.array([], dtype=float)

    ts = df["timestamp"]
    if pd.api.types.is_numeric_dtype(ts):
        values = ts.to_numpy(dtype=float)
        return values - values[0]

    parsed = pd.to_datetime(ts, utc=True, errors="coerce")
    if parsed.isna().any():
        numeric = pd.to_numeric(ts, errors="coerce")
        if numeric.isna().any():
            return np.arange(len(df), dtype=float)
        values = numeric.to_numpy(dtype=float)
        return values - values[0]

    deltas = (parsed - parsed.iloc[0]).dt.total_seconds().to_numpy(dtype=float)
    return deltas


def compute_telemetry_stats(df: pd.DataFrame) -> dict[str, float]:
    """Compute summary statistics from a SUNGUR-D telemetry DataFrame."""
    if df.empty:
        return {
            "samples": 0.0,
            "duration_s": 0.0,
            "max_velocity_mps": 0.0,
            "avg_velocity_mps": 0.0,
            "min_voltage_v": 0.0,
            "max_voltage_v": 0.0,
            "peak_current_a": 0.0,
            "avg_current_a": 0.0,
            "estimated_energy_wh": 0.0,
        }

    elapsed_s = _extract_elapsed_seconds(df)
    duration_s = float(elapsed_s[-1] - elapsed_s[0]) if len(elapsed_s) > 1 else 0.0

    velocity = df["velocity"].to_numpy(dtype=float)
    voltage = df["voltage"].to_numpy(dtype=float)
    current = df["current"].to_numpy(dtype=float)
    power_w = voltage * current

    if len(elapsed_s) > 1 and duration_s > 0.0:
        trapz_fn = getattr(np, "trapezoid", getattr(np, "trapz", None))
        energy_ws = float(trapz_fn(power_w, elapsed_s))
        estimated_energy_wh = energy_ws / 3600.0
    else:
        estimated_energy_wh = 0.0

    return {
        "samples": float(len(df)),
        "duration_s": duration_s,
        "max_velocity_mps": float(np.max(velocity)),
        "avg_velocity_mps": float(np.mean(velocity)),
        "min_voltage_v": float(np.min(voltage)),
        "max_voltage_v": float(np.max(voltage)),
        "peak_current_a": float(np.max(current)),
        "avg_current_a": float(np.mean(current)),
        "estimated_energy_wh": estimated_energy_wh,
    }


def format_telemetry_summary(stats: dict[str, float], source: str = "") -> str:
    """Format telemetry summary statistics into a readable multi-line report."""
    header = f"--- Telemetry Summary: {source} ---" if source else "--- Telemetry Summary ---"
    lines = [
        header,
        f"Samples          : {int(stats['samples'])}",
        f"Duration         : {stats['duration_s']:.2f} s",
        f"Max Velocity     : {stats['max_velocity_mps']:.2f} m/s",
        f"Avg Velocity     : {stats['avg_velocity_mps']:.2f} m/s",
        f"Min Voltage      : {stats['min_voltage_v']:.2f} V",
        f"Peak Current     : {stats['peak_current_a']:.2f} A",
        f"Estimated Energy : {stats['estimated_energy_wh']:.4f} Wh",
    ]
    return "\n".join(lines)


def visualize_telemetry(
    file_path: str | os.PathLike[str],
    output_path: Optional[str | os.PathLike[str]] = None,
    show: bool = True,
    summary_only: bool = False,
    dpi: int = 300,
) -> dict[str, float]:
    """Load telemetry CSV, print summary statistics, and optionally save/show plots."""
    input_path = Path(file_path)
    if not input_path.exists():
        raise FileNotFoundError(f"Telemetry file not found: {input_path}")

    df = pd.read_csv(input_path)
    stats = compute_telemetry_stats(df)
    print(format_telemetry_summary(stats, source=str(input_path)))

    if summary_only:
        return stats

    import matplotlib

    if not show or (sys.platform.startswith("linux") and not os.environ.get("DISPLAY")):
        matplotlib.use("Agg", force=True)

    import matplotlib.pyplot as plt

    elapsed_s = _extract_elapsed_seconds(df)
    x_axis = elapsed_s if len(elapsed_s) == len(df) else np.arange(len(df), dtype=float)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(11, 8), sharex=True)

    # Panel 1: Velocity and Heading
    ax1.plot(x_axis, df["velocity"], label="Velocity (m/s)", color="#1f77b4", linewidth=2.0)
    ax1.set_ylabel("Velocity (m/s)", color="#1f77b4")
    ax1.tick_params(axis="y", labelcolor="#1f77b4")
    ax1.grid(True, linestyle=":", alpha=0.6)
    ax1.set_title("SUNGUR-D USV Telemetry Analysis")

    ax1_2 = ax1.twinx()
    ax1_2.plot(
        x_axis,
        df["heading"],
        label="Heading (deg)",
        color="#d62728",
        linestyle="--",
        linewidth=1.8,
    )
    ax1_2.set_ylabel("Heading (deg)", color="#d62728")
    ax1_2.tick_params(axis="y", labelcolor="#d62728")

    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax1_2.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="upper left")

    # Panel 2: Battery Voltage and Current
    ax2.plot(x_axis, df["voltage"], label="Voltage (V)", color="#2ca02c", linewidth=2.0)
    ax2.set_ylabel("Voltage (V)", color="#2ca02c")
    ax2.set_xlabel("Elapsed Time (s)")
    ax2.tick_params(axis="y", labelcolor="#2ca02c")
    ax2.grid(True, linestyle=":", alpha=0.6)

    ax2_2 = ax2.twinx()
    ax2_2.plot(x_axis, df["current"], label="Current (A)", color="#ff7f0e", linewidth=1.8)
    ax2_2.set_ylabel("Current (A)", color="#ff7f0e")
    ax2_2.tick_params(axis="y", labelcolor="#ff7f0e")

    lines3, labels3 = ax2.get_legend_handles_labels()
    lines4, labels4 = ax2_2.get_legend_handles_labels()
    ax2.legend(lines3 + lines4, labels3 + labels4, loc="upper left")

    summary_box = (
        f"Duration: {stats['duration_s']:.1f}s | "
        f"Max/Avg Vel: {stats['max_velocity_mps']:.2f}/{stats['avg_velocity_mps']:.2f} m/s | "
        f"Min V: {stats['min_voltage_v']:.2f}V | "
        f"Peak I: {stats['peak_current_a']:.2f}A | "
        f"Energy: {stats['estimated_energy_wh']:.4f} Wh"
    )
    fig.suptitle(summary_box, fontsize=9, y=0.02)
    fig.tight_layout(rect=(0.0, 0.04, 1.0, 1.0))

    target_output = (
        Path(output_path) if output_path is not None else input_path.with_suffix(".png")
    )
    target_output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(target_output, dpi=dpi)
    print(f"Visualization saved to: {target_output}")

    if show:
        plt.show()
    plt.close(fig)
    return stats


def build_arg_parser() -> argparse.ArgumentParser:
    """Create the CLI argument parser for the telemetry viewer."""
    parser = argparse.ArgumentParser(
        description="Analyze and visualize SUNGUR-D USV telemetry CSV logs."
    )
    parser.add_argument(
        "-i",
        "--input",
        default=DEFAULT_INPUT,
        help=f"Path to telemetry CSV file (default: {DEFAULT_INPUT})",
    )
    parser.add_argument(
        "-o",
        "--output",
        default=None,
        help="Output PNG path (defaults to <input_stem>.png)",
    )
    parser.add_argument(
        "--no-show",
        action="store_true",
        help="Render and save figure headlessly without opening a GUI window",
    )
    parser.add_argument(
        "--summary-only",
        action="store_true",
        help="Print telemetry statistics only without generating a plot",
    )
    parser.add_argument(
        "--dpi",
        type=int,
        default=300,
        help="Output PNG resolution in DPI (default: 300)",
    )
    return parser


def main(argv: Optional[list[str]] = None) -> int:
    """CLI entry point."""
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    try:
        visualize_telemetry(
            file_path=args.input,
            output_path=args.output,
            show=not args.no_show,
            summary_only=args.summary_only,
            dpi=args.dpi,
        )
    except FileNotFoundError as exc:
        print(f"Error: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
