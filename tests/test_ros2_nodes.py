"""Unit tests for ROS2 Humble node wrappers, bringup launch file, and package.xml.

All tests execute cleanly in pure Python environments without ROS2 installed by
exercising the decoupled ``process_*`` / ``update_*`` / ``plan_*`` / ``compute_*``
adapter methods on each node class.
"""

from __future__ import annotations

import ast
import math
import py_compile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import pytest

from ida_control import MixerConfig
from ida_navigation import RobotState, VelocityCommand
from ida_perception import BuoyDetection
from ida_ros2 import (
    ROS2_AVAILABLE,
    SungurControlNode,
    SungurNavigationNode,
    SungurPerceptionNode,
)

REPO_ROOT = Path(__file__).resolve().parent.parent


# ----------------------------------------------------------------------
# 1. Perception node tests
# ----------------------------------------------------------------------


class TestSungurPerceptionNode:
    def test_instantiation_in_fallback_mode(self) -> None:
        assert isinstance(ROS2_AVAILABLE, bool)
        node = SungurPerceptionNode(enable_ros=False)
        assert node.get_name() == "sungur_perception_node"

    def test_process_scan_sor_and_temporal_persistence(self) -> None:
        node = SungurPerceptionNode(
            sor_k_neighbors=4,
            sor_std_ratio=1.5,
            persistence_cell_size=0.5,
            persistence_min_hits=3,
            enable_ros=False,
        )

        # Build a dense obstacle cluster around 5.0 m plus a single far outlier
        n_rays = 25
        angle_min = -0.25
        angle_inc = 0.02
        ranges = np.full(n_rays, 5.0, dtype=np.float64)
        ranges[0] = 22.0  # isolated spray/glint outlier

        # First 2 frames should not yet satisfy min_hits=3
        pts1 = node.process_scan(ranges, angle_min=angle_min, angle_increment=angle_inc)
        pts2 = node.process_scan(ranges, angle_min=angle_min, angle_increment=angle_inc)
        assert pts1.shape == (0, 2)
        assert pts2.shape == (0, 2)

        # Third consecutive frame passes persistent cluster points through
        pts3 = node.process_scan(ranges, angle_min=angle_min, angle_increment=angle_inc)
        assert pts3.ndim == 2 and pts3.shape[1] == 2
        assert pts3.shape[0] > 0

        # Outlier at 22 m must have been rejected by SOR
        dists = np.hypot(pts3[:, 0], pts3[:, 1])
        assert np.all(dists < 10.0)
        assert np.allclose(dists, 5.0, atol=0.1)

    def test_process_buoys_detects_valid_gate(self) -> None:
        node = SungurPerceptionNode(
            min_gate_width_m=2.0,
            max_gate_width_m=10.0,
            min_buoy_confidence=0.45,
            enable_ros=False,
        )

        # Red on port (+y), green on starboard (-y), 4 m apart, 8 m ahead
        detections = [
            BuoyDetection(color="red", x=8.0, y=2.0, confidence=0.92),
            {"color": "green", "x": 8.0, "y": -2.0, "confidence": 0.88},
        ]
        gate = node.process_buoys(detections)
        assert gate is not None
        assert gate.midpoint == pytest.approx((8.0, 0.0))
        assert gate.width_m == pytest.approx(4.0)
        assert gate.heading_rad == pytest.approx(0.0, abs=1e-6)

        # Empty detections return None
        assert node.process_buoys([]) is None

    def test_process_imu_updates_ekf(self) -> None:
        node = SungurPerceptionNode(enable_ros=False)
        state = node.process_imu(yaw=0.5, yaw_rate=0.1, dt=0.05)
        assert state.shape == (5,)
        assert -math.pi <= state[2] <= math.pi
        assert state[2] > 0.0


# ----------------------------------------------------------------------
# 2. Navigation node tests
# ----------------------------------------------------------------------


class TestSungurNavigationNode:
    def test_update_obstacles_and_plan_global(self) -> None:
        node = SungurNavigationNode(
            width_m=20.0,
            height_m=20.0,
            resolution=0.25,
            robot_radius=0.5,
            inflation_radius=1.25,
            enable_ros=False,
        )

        # Place a vertical barrier in the middle of the arena
        barrier = [(10.0, y) for y in np.linspace(6.0, 14.0, 33)]
        grid = node.update_obstacles(barrier)
        assert grid.shape == (80, 80)
        assert node.costmap.get_cost_world(10.0, 10.0) >= 253

        result = node.plan_global(start=(2.0, 10.0), goal=(18.0, 10.0))
        assert result.success
        assert len(result.path) >= 2
        assert node.current_path == result.path

        # Ensure planned path stays clear of lethal cells
        for wx, wy in result.path:
            assert node.costmap.get_cost_world(wx, wy) < 253

    def test_compute_local_cmd_tracks_path_and_stops_at_goal(self) -> None:
        node = SungurNavigationNode(
            width_m=20.0,
            height_m=20.0,
            resolution=0.25,
            enable_ros=False,
        )
        plan = node.plan_global(start=(2.0, 10.0), goal=(16.0, 10.0))
        assert plan.success

        cmd = node.compute_local_cmd(RobotState(x=2.0, y=10.0, yaw=0.0, linear_vel=0.5))
        assert isinstance(cmd, VelocityCommand)
        assert 0.0 < cmd.linear_vel <= node.local_planner.config.max_linear_vel
        assert abs(cmd.angular_vel) <= node.local_planner.config.max_angular_vel

        # Tuple state shorthand also works; at goal should command zero velocity
        stop_cmd = node.compute_local_cmd((16.0, 10.0, 0.0))
        assert stop_cmd.linear_vel == pytest.approx(0.0)
        assert stop_cmd.angular_vel == pytest.approx(0.0)


# ----------------------------------------------------------------------
# 3. Control node tests
# ----------------------------------------------------------------------


class TestSungurControlNode:
    def test_compute_thruster_pwm_forward_and_turn(self) -> None:
        node = SungurControlNode(
            mixer_config=MixerConfig(max_slew_rate_us_per_s=0.0),
            enable_ros=False,
        )

        # Pure forward demand -> symmetric PWM > neutral
        left_fwd, right_fwd = node.compute_thruster_pwm(
            target_vel=1.0,
            current_vel=0.0,
            target_yaw=0.0,
            current_yaw=0.0,
            dt=0.05,
            battery_v=16.0,
        )
        assert 1500.0 < left_fwd <= 1900.0
        assert left_fwd == pytest.approx(right_fwd, abs=1e-6)

        # Positive yaw error (CCW/left turn) -> starboard (right) > port (left)
        node.reset()
        left_turn, right_turn = node.compute_thruster_pwm(
            target_vel=0.5,
            current_vel=0.5,
            target_yaw=0.5,
            current_yaw=0.0,
            dt=0.05,
            battery_v=16.0,
        )
        assert right_turn > left_turn
        assert 1100.0 <= left_turn <= 1900.0
        assert 1100.0 <= right_turn <= 1900.0

    def test_battery_voltage_sag_compensation(self) -> None:
        cfg = MixerConfig(max_slew_rate_us_per_s=0.0)
        node_nominal = SungurControlNode(mixer_config=cfg, enable_ros=False)
        node_sag = SungurControlNode(mixer_config=cfg, enable_ros=False)

        l_nom, r_nom = node_nominal.compute_thruster_pwm(
            target_vel=0.5,
            current_vel=0.0,
            target_yaw=0.0,
            current_yaw=0.0,
            dt=0.05,
            battery_v=16.0,
        )
        l_sag, r_sag = node_sag.compute_thruster_pwm(
            target_vel=0.5,
            current_vel=0.0,
            target_yaw=0.0,
            current_yaw=0.0,
            dt=0.05,
            battery_v=14.0,
        )
        assert l_sag > l_nom
        assert r_sag > r_nom


# ----------------------------------------------------------------------
# 4. ROS2 package metadata & launch file checks
# ----------------------------------------------------------------------


class TestRos2PackagingAndLaunch:
    def test_package_xml_is_valid_ament_python_format3(self) -> None:
        pkg_xml = REPO_ROOT / "package.xml"
        assert pkg_xml.is_file(), "package.xml must exist at repository root"

        tree = ET.parse(pkg_xml)
        root = tree.getroot()
        assert root.tag == "package"
        assert root.attrib.get("format") == "3"

        name_el = root.find("name")
        assert name_el is not None and name_el.text == "sungur_d_autonomy"

        build_type_el = root.find("./export/build_type")
        assert build_type_el is not None and build_type_el.text == "ament_python"

        exec_deps = {el.text for el in root.findall("exec_depend")}
        for required_dep in ("rclpy", "sensor_msgs", "nav_msgs", "geometry_msgs", "std_msgs"):
            assert required_dep in exec_deps

    def test_launch_file_syntax_and_structure(self) -> None:
        launch_file = REPO_ROOT / "launch" / "sungur_d_bringup.launch.py"
        assert launch_file.is_file(), "launch/sungur_d_bringup.launch.py must exist"

        # Syntax compilation check
        py_compile.compile(str(launch_file), doraise=True)

        source = launch_file.read_text(encoding="utf-8")
        tree = ast.parse(source, filename=str(launch_file))
        func_names = {
            node.name for node in ast.walk(tree) if isinstance(node, ast.FunctionDef)
        }
        assert "generate_launch_description" in func_names

        for expected_token in (
            "params.yaml",
            "nav2_costmap.yaml",
            "use_sim_time",
            "sungur_perception_node",
            "sungur_navigation_node",
            "sungur_control_node",
        ):
            assert expected_token in source
