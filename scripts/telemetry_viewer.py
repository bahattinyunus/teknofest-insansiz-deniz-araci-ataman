"""SUNGUR-D Telemetry Analyzer & TEKNOFEST §3.3 Autonomy Video Pane-2 Graph Generator."""

from __future__ import annotations

import argparse
from pathlib import Path
import matplotlib
import pandas as pd


REPO_ROOT = Path(__file__).resolve().parent.parent
DEFAULT_CSV = REPO_ROOT / "docs" / "reports" / "sim_telemetry_001.csv"


def visualize_telemetry(
    file_path: str | Path,
    output_path: str | Path | None = None,
    show: bool = False,
) -> Path:
    if not show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    csv_path = Path(file_path)
    if not csv_path.exists():
        raise FileNotFoundError(f"Telemetry file not found: {csv_path}")

    df = pd.read_csv(csv_path)
    time_axis = pd.to_datetime(df["timestamp"], errors="coerce")
    if time_axis.isna().all():
        x_vals = df.index
        x_label = "Sample Index"
    else:
        x_vals = (time_axis - time_axis.iloc[0]).dt.total_seconds()
        x_label = "Elapsed Time (s)"

    speed_col = "ground_speed" if "ground_speed" in df.columns else "velocity"

    fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
    fig.suptitle(f"SUNGUR-D Telemetry & TEKNOFEST §3.3 Pane-2 Analysis — {csv_path.name}", fontsize=13, fontweight="bold")

    # Panel 1: Ground Speed vs Speed Setpoint
    axes[0].plot(x_vals, df[speed_col], label="Actual Speed (m/s)", color="#0077b6", linewidth=2.0)
    if "speed_setpoint" in df.columns:
        axes[0].plot(x_vals, df["speed_setpoint"], label="Speed Setpoint (m/s)", color="#00b4d8", linestyle="--", linewidth=1.6)
    axes[0].set_ylabel("Speed (m/s)")
    axes[0].grid(True, alpha=0.3)
    axes[0].legend(loc="upper right")

    # Panel 2: Heading/Yaw vs Heading Setpoint
    axes[1].plot(x_vals, df["heading"], label="Actual Heading (deg)", color="#d62828", linewidth=2.0)
    if "heading_setpoint" in df.columns:
        axes[1].plot(x_vals, df["heading_setpoint"], label="Heading Setpoint (deg)", color="#f77f00", linestyle="--", linewidth=1.6)
    axes[1].set_ylabel("Heading (deg)")
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right")

    # Panel 3: Thruster Force Requests (or Battery fallback)
    if "thrust_left_n" in df.columns and "thrust_right_n" in df.columns:
        axes[2].plot(x_vals, df["thrust_left_n"], label="Port T200 Force (N)", color="#2a9d8f", linewidth=1.8)
        axes[2].plot(x_vals, df["thrust_right_n"], label="Starboard T200 Force (N)", color="#264653", linewidth=1.8)
        axes[2].set_ylabel("Thruster Force (N)")
    else:
        axes[2].plot(x_vals, df["voltage"], label="Voltage (V)", color="#2a9d8f", linewidth=1.8)
        axes[2].set_ylabel("Voltage (V)")
    axes[2].set_xlabel(x_label)
    axes[2].grid(True, alpha=0.3)
    axes[2].legend(loc="upper right")

    fig.tight_layout(rect=[0, 0.02, 1, 0.96])

    out = Path(output_path) if output_path else csv_path.with_suffix(".png")
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, dpi=150)

    print(f"=== SUNGUR-D Telemetry Summary ({csv_path.name}) ===")
    print(f"Samples        : {len(df)}")
    print(f"Max/Avg Speed  : {df[speed_col].max():.2f} / {df[speed_col].mean():.2f} m/s")
    if "voltage" in df.columns and "current" in df.columns:
        dt_hours = (float(x_vals.iloc[-1] - x_vals.iloc[0]) / 3600.0) if len(df) > 1 else 0.0
        est_wh = float((df["voltage"] * df["current"]).mean() * dt_hours)
        print(f"Min Voltage      : {df['voltage'].min():.2f} V (Max: {df['voltage'].max():.2f} V)")
        print(f"Current Peak     : {df['current'].max():.2f} A")
        print(f"Estimated Energy : {est_wh:.3f} Wh")
    print(f"Plot saved to  : {out}")

    if show:
        plt.show()
    plt.close(fig)
    return out


def main() -> None:
    parser = argparse.ArgumentParser(description="SUNGUR-D Telemetry Viewer & TEKNOFEST §3.3 Graph Tool")
    parser.add_argument("--input", "-i", type=Path, default=DEFAULT_CSV, help="Input telemetry CSV path")
    parser.add_argument("--output", "-o", type=Path, default=None, help="Output PNG path")
    parser.add_argument("--no-show", action="store_true", help="Headless mode (save PNG without GUI window)")
    args = parser.parse_args()
    visualize_telemetry(args.input, args.output, show=not args.no_show)


if __name__ == "__main__":
    main()
