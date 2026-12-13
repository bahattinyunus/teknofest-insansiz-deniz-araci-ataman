"""Pytest suite for SUNGUR-D TEKNOFEST 2026 V1.2 Compliance Modules & 3-Course Simulation."""

from __future__ import annotations

import math
from pathlib import Path
import sys
import pytest

REPO_ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO_ROOT / "src"))
sys.path.insert(0, str(REPO_ROOT / "scripts"))

from ida_logger import validate_telemetry_csv
from ida_mission import CoursePhase, Teknofest2026Config, Teknofest2026MissionFSM
from ida_navigation import LOSGuidance, LocalENUProjector, load_usb_waypoints
from ida_perception import DetectedBuoy, TargetColor, V1_2_BUOY_SPECS, verify_target_buoy
from run_mission_sim import run_full_simulation


def test_v1_2_buoy_specs_and_ts3_verification():
    assert V1_2_BUOY_SPECS["edge_orange"].ral_code == "RAL 2003"
    assert V1_2_BUOY_SPECS["obstacle_yellow"].ral_code == "RAL 1026"
    assert V1_2_BUOY_SPECS["target_black"].ral_code == "RAL 9005"
    assert V1_2_BUOY_SPECS["target_red"].ral_code == "RAL 3026"
    assert V1_2_BUOY_SPECS["target_green"].ral_code == "RAL 6037"
    assert V1_2_BUOY_SPECS["perimeter_white"].ignore_in_course is True

    good_red = DetectedBuoy("target_red", 10.0, 0.0, 0.92, measured_diameter_m=0.64, target_color=TargetColor.RED)
    wrong_black = DetectedBuoy("target_black", 10.0, 3.0, 0.95, measured_diameter_m=0.64, target_color=TargetColor.BLACK)
    too_small = DetectedBuoy("target_red", 10.0, 0.0, 0.92, measured_diameter_m=0.25, target_color=TargetColor.RED)

    assert verify_target_buoy(good_red, TargetColor.RED) is True
    assert verify_target_buoy(wrong_black, TargetColor.RED) is False
    assert verify_target_buoy(too_small, TargetColor.RED) is False


def test_usb_waypoints_and_enu_projection(tmp_path: Path):
    wp_file = tmp_path / "waypoints.csv"
    wp_file.write_text("lat,lon,label\n40.7225000,29.8142000,GN1\n40.7226800,29.8144000,GN2\n", encoding="utf-8")
    pts = load_usb_waypoints(wp_file)
    assert len(pts) == 2
    proj = LocalENUProjector(pts[0].lat, pts[0].lon)
    e, n = proj.geo_to_enu(pts[1].lat, pts[1].lon)
    assert e > 10.0 and n > 15.0
    lat_back, lon_back = proj.enu_to_geo(e, n)
    assert abs(lat_back - pts[1].lat) < 1e-6
    assert abs(lon_back - pts[1].lon) < 1e-6


def test_los_guidance_setpoint():
    sp = LOSGuidance(lookahead_m=3.0, cruise_speed_mps=1.5).compute(
        (0.0, 0.0), 0.0, [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]
    )
    assert sp.speed_setpoint_mps > 1.0
    assert abs(sp.heading_setpoint_rad) < 1e-6


def test_tek2026_fsm_post_start_command_lockout_and_uav_mode():
    cfg = Teknofest2026Config(
        parkur1_waypoints=[(5.0, 0.0)],
        parkur2_waypoints=[(10.0, 0.0)],
        parkur3_search_point=(15.0, 0.0),
        use_uav_relay=False,
    )
    fsm = Teknofest2026MissionFSM(cfg)
    fsm.upload_mission(target_color=TargetColor.GREEN)
    fsm.start_mission_wireless(0.0)
    assert fsm.phase == CoursePhase.PARKUR_1

    with pytest.raises(RuntimeError):
        fsm.upload_mission(target_color=TargetColor.RED)
    with pytest.raises(RuntimeError):
        fsm.receive_uav_color_relay(TargetColor.RED)


def test_end_to_end_closed_loop_3_course_kamikaze_simulation(tmp_path: Path):
    out_csv = tmp_path / "sim_test.csv"
    res = run_full_simulation(output_csv=out_csv)
    assert res["target_engaged"] is True
    assert res["final_phase"] == "MANUAL_RETURN"
    assert res["visited_phases"] == ["PARKUR_1", "PARKUR_2", "PARKUR_3_KAMIKAZE", "MANUAL_RETURN"]
    assert res["validation_errors"] == []
    assert validate_telemetry_csv(out_csv) == []
