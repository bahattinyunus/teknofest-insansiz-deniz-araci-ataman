"""Comprehensive unit tests for the ida_perception package."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

# Ensure src/ is importable when running `pytest tests/test_perception.py` directly
_SRC_DIR = str(Path(__file__).resolve().parents[1] / "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from ida_perception import (
    BuoyDetection,
    FusedObstacle,
    GateDetector,
    LidarScan,
    MarineEKF,
    NavigationGate,
    SensorFusionTracker,
    StatisticalOutlierRemoval,
    TemporalPersistenceFilter,
    normalize_angle,
    polar_to_cartesian,
)


# ---------------------------------------------------------------------------
# 1. LiDAR Polar-to-Cartesian Conversion Tests
# ---------------------------------------------------------------------------


class TestPolarToCartesian:
    def test_known_angles_and_ranges(self) -> None:
        scan = LidarScan(
            ranges=np.array([2.0, 3.0, 4.0]),
            angle_min=0.0,
            angle_increment=math.pi / 2.0,
            range_min=0.5,
            range_max=10.0,
        )
        pts = polar_to_cartesian(scan)
        expected = np.array(
            [
                [2.0, 0.0],
                [0.0, 3.0],
                [-4.0, 0.0],
            ]
        )
        assert pts.shape == (3, 2)
        np.testing.assert_allclose(pts, expected, atol=1e-12)

    def test_filters_invalid_and_out_of_range_measurements(self) -> None:
        scan = LidarScan(
            ranges=np.array([0.05, 1.0, np.nan, np.inf, -np.inf, -2.0, 15.0, 5.0]),
            angle_min=0.0,
            angle_increment=0.1,
            range_min=0.2,
            range_max=10.0,
        )
        pts = polar_to_cartesian(scan)
        # Only index 1 (r=1.0, angle=0.1) and index 7 (r=5.0, angle=0.7) are valid
        assert pts.shape == (2, 2)
        expected = np.array(
            [
                [1.0 * math.cos(0.1), 1.0 * math.sin(0.1)],
                [5.0 * math.cos(0.7), 5.0 * math.sin(0.7)],
            ]
        )
        np.testing.assert_allclose(pts, expected, atol=1e-12)

    def test_empty_or_all_invalid_scan_returns_empty_2d_array(self) -> None:
        empty_scan = LidarScan(ranges=np.array([]), angle_min=0.0, angle_increment=0.1)
        assert polar_to_cartesian(empty_scan).shape == (0, 2)

        invalid_scan = LidarScan(
            ranges=np.array([np.nan, np.inf, 0.0, 100.0]),
            angle_min=0.0,
            angle_increment=0.1,
            range_min=0.2,
            range_max=20.0,
        )
        assert polar_to_cartesian(invalid_scan).shape == (0, 2)


# ---------------------------------------------------------------------------
# 2. Statistical Outlier Removal (SOR) Tests
# ---------------------------------------------------------------------------


class TestStatisticalOutlierRemoval:
    def test_removes_water_spray_outliers_and_preserves_cluster(self) -> None:
        rng = np.random.default_rng(42)
        # Dense buoy / dock wall cluster around (10, 0)
        cluster = rng.normal(loc=[10.0, 0.0], scale=0.08, size=(40, 2))
        # Sparse water-spray / sun-glint outliers far from the cluster
        outliers = np.array(
            [
                [2.0, 4.5],
                [18.0, -6.0],
                [5.5, -5.0],
            ]
        )
        cloud = np.vstack([cluster, outliers])

        sor = StatisticalOutlierRemoval(k_neighbors=8, std_ratio=1.5)
        filtered, mask = sor.filter_with_mask(cloud)

        # All 3 spray outliers must be rejected
        assert not np.any(mask[40:])
        # Almost all cluster points should be preserved
        assert np.sum(mask[:40]) >= 36
        assert filtered.shape[1] == 2

    def test_edge_cases_empty_and_single_point(self) -> None:
        sor = StatisticalOutlierRemoval(k_neighbors=5, std_ratio=1.0)
        empty = np.empty((0, 2), dtype=np.float64)
        assert sor.filter(empty).shape == (0, 2)

        single = np.array([[3.0, 4.0]])
        out = sor.filter(single)
        assert out.shape == (1, 2)
        np.testing.assert_allclose(out, single)


# ---------------------------------------------------------------------------
# 3. Temporal Persistence Filter Tests
# ---------------------------------------------------------------------------


class TestTemporalPersistenceFilter:
    def test_suppresses_transient_wave_ghosts_and_keeps_persistent_obstacles(self) -> None:
        tpf = TemporalPersistenceFilter(cell_size=0.5, min_hits=3, max_hits=6, decay=1)
        persistent_buoy = np.array([[6.1, 1.2], [6.2, 1.1]])

        # Scan 1: buoy + wave ghost A
        out1 = tpf.update(np.vstack([persistent_buoy, [[3.0, -2.0]]]))
        assert out1.shape == (0, 2)

        # Scan 2: buoy + wave ghost B (ghost A gone)
        out2 = tpf.update(np.vstack([persistent_buoy, [[4.5, 3.5]]]))
        assert out2.shape == (0, 2)

        # Scan 3: buoy reaches 3 hits -> passes through; ghost C (1 hit) suppressed
        out3 = tpf.update(np.vstack([persistent_buoy, [[8.0, -4.0]]]))
        assert out3.shape == (2, 2)
        np.testing.assert_allclose(out3, persistent_buoy)

    def test_stale_obstacle_decays_after_disappearing(self) -> None:
        tpf = TemporalPersistenceFilter(cell_size=0.5, min_hits=2, max_hits=3, decay=1)
        obstacle = np.array([[5.0, 0.0]])

        tpf.update(obstacle)
        assert tpf.update(obstacle).shape == (1, 2)  # hits = 2 -> persistent
        assert len(tpf.get_persistent_cells()) == 1

        # Empty scan decays hits from 2 -> 1 (below min_hits=2)
        tpf.update(np.empty((0, 2)))
        assert len(tpf.get_persistent_cells()) == 0

        # Another empty scan decays hits from 1 -> 0 (removed)
        tpf.update(np.empty((0, 2)))
        # Re-appearing once should NOT immediately be persistent (hits=1 < 2)
        assert tpf.update(obstacle).shape == (0, 2)

        tpf.reset()
        assert len(tpf.get_persistent_cells()) == 0


# ---------------------------------------------------------------------------
# 4. MarineEKF Prediction, Updates, Convergence & Covariance Stability Tests
# ---------------------------------------------------------------------------


class TestMarineEKF:
    def test_predict_straight_and_turning_motion(self) -> None:
        ekf = MarineEKF(initial_state=[0.0, 0.0, 0.0, 2.0, 0.0])
        state = ekf.predict(dt=1.0, accel=1.0, yaw_accel=0.0)
        # x = 0 + 2*1 + 0.5*1*1^2 = 2.5, v = 3.0
        np.testing.assert_allclose(state, [2.5, 0.0, 0.0, 3.0, 0.0], atol=1e-12)

        # Turn with yaw_accel
        state2 = ekf.predict(dt=0.5, accel=0.0, yaw_accel=0.4)
        assert math.isclose(state2[2], 0.5 * 0.4 * 0.25, abs_tol=1e-12)
        assert math.isclose(state2[4], 0.2, abs_tol=1e-12)

    def test_angle_wrap_around_in_predict_and_imu_update(self) -> None:
        ekf = MarineEKF(initial_state=[0.0, 0.0, math.pi - 0.05, 1.0, 0.2])
        state = ekf.predict(dt=1.0)
        assert -math.pi <= state[2] <= math.pi
        expected_yaw = normalize_angle(math.pi - 0.05 + 0.2)
        assert math.isclose(state[2], expected_yaw, abs_tol=1e-12)

        # IMU measurement just across the -pi/+pi boundary
        ekf2 = MarineEKF(initial_state=[0.0, 0.0, 3.10, 0.0, 0.0])
        updated = ekf2.update_imu(yaw=-3.12, yaw_rate=0.01)
        # Shortest angular distance between 3.10 and -3.12 is ~+0.063 rad, so result stays near +-pi
        assert abs(abs(updated[2]) - math.pi) < 0.1

    def test_convergence_on_noisy_trajectory(self) -> None:
        rng = np.random.default_rng(123)
        dt = 0.1
        steps = 150

        # True state: constant speed 2.0 m/s, gentle turn 0.05 rad/s
        true_state = np.array([0.0, 0.0, 0.2, 2.0, 0.05], dtype=np.float64)
        ekf = MarineEKF(
            initial_state=[1.5, -1.5, 0.0, 0.5, 0.0],
            initial_covariance=np.diag([4.0, 4.0, 0.5, 2.0, 0.5]),
            process_noise=np.diag([0.02, 0.02, 0.005, 0.05, 0.01]),
            R_gps=np.diag([0.5, 0.5]),
            R_imu=np.diag([0.02, 0.02]),
            R_vo=np.diag([0.2, 0.2, 0.04]),
        )

        ekf_pos_errors: list[float] = []
        raw_gps_errors: list[float] = []

        for step in range(steps):
            # Propagate ground truth
            x, y, yaw, v, yr = true_state
            true_state[0] = x + v * math.cos(yaw) * dt
            true_state[1] = y + v * math.sin(yaw) * dt
            true_state[2] = normalize_angle(yaw + yr * dt)

            ekf.predict(dt=dt, accel=0.0, yaw_accel=0.0)

            # IMU at every step
            imu_yaw = normalize_angle(true_state[2] + float(rng.normal(0.0, 0.05)))
            imu_yr = true_state[4] + float(rng.normal(0.0, 0.03))
            ekf.update_imu(imu_yaw, imu_yr)

            # GPS every 2 steps
            if step % 2 == 0:
                gps_x = true_state[0] + float(rng.normal(0.0, 0.7))
                gps_y = true_state[1] + float(rng.normal(0.0, 0.7))
                ekf.update_gps(gps_x, gps_y)
                if step >= 50:
                    raw_gps_errors.append(
                        math.hypot(gps_x - true_state[0], gps_y - true_state[1])
                    )

            # Visual odometry every 3 steps
            if step % 3 == 0:
                vo_x = true_state[0] + float(rng.normal(0.0, 0.35))
                vo_y = true_state[1] + float(rng.normal(0.0, 0.35))
                vo_yaw = normalize_angle(true_state[2] + float(rng.normal(0.0, 0.06)))
                ekf.update_visual_odometry(vo_x, vo_y, vo_yaw)

            if step >= 50:
                ekf_pos_errors.append(
                    math.hypot(ekf.state[0] - true_state[0], ekf.state[1] - true_state[1])
                )

        ekf_rmse = float(np.sqrt(np.mean(np.square(ekf_pos_errors))))
        gps_rmse = float(np.sqrt(np.mean(np.square(raw_gps_errors))))

        assert ekf_rmse < 0.35
        assert ekf_rmse < gps_rmse * 0.6

    def test_joseph_form_covariance_symmetry_and_positive_definiteness(self) -> None:
        ekf = MarineEKF(
            initial_covariance=np.diag([10.0, 10.0, 1.0, 2.0, 1.0]),
            R_gps=np.diag([1e-6, 1e-6]),  # Very small R stresses naive (I - KH)P
            R_imu=np.diag([1e-6, 1e-6]),
            R_vo=np.diag([1e-6, 1e-6, 1e-6]),
        )
        for i in range(50):
            ekf.predict(dt=0.1, accel=0.2, yaw_accel=0.05)
            ekf.update_gps(0.1 * i, 0.05 * i)
            ekf.update_imu(0.01 * i, 0.05)
            ekf.update_visual_odometry(0.1 * i, 0.05 * i, 0.01 * i)

            np.testing.assert_allclose(ekf.P, ekf.P.T, atol=1e-12)
            eigvals = np.linalg.eigvalsh(ekf.P)
            assert np.all(eigvals > 0.0)


# ---------------------------------------------------------------------------
# 5. SensorFusionTracker Association Tests
# ---------------------------------------------------------------------------


class TestSensorFusionTracker:
    def test_mahalanobis_association_and_covariance_fusion(self) -> None:
        tracker = SensorFusionTracker(
            gate_threshold=3.0,
            gating_mode="mahalanobis",
            lidar_covariance=np.diag([0.04, 0.04]),
            camera_covariance=np.diag([0.36, 0.16]),
        )
        lidar_clusters = np.array(
            [
                [10.0, 2.0],   # Matches red buoy
                [10.1, -2.0],  # Matches green buoy
                [15.0, 0.0],   # Unmatched rock / pier
            ]
        )
        camera_dets = [
            BuoyDetection(color="red", x=10.3, y=2.1, confidence=0.9),
            BuoyDetection(color="green", x=9.9, y=-2.2, confidence=0.85),
            BuoyDetection(color="yellow", x=25.0, y=5.0, confidence=0.8),  # Unmatched
        ]

        fused = tracker.associate_and_fuse(lidar_clusters, camera_dets)
        by_source = {
            "fused": [o for o in fused if o.source == "fused"],
            "lidar": [o for o in fused if o.source == "lidar"],
            "camera": [o for o in fused if o.source == "camera"],
        }

        assert len(by_source["fused"]) == 2
        assert len(by_source["lidar"]) == 1
        assert len(by_source["camera"]) == 1

        red_obs = next(o for o in by_source["fused"] if o.color == "red")
        # Fused position should be closer to more accurate LiDAR (10.0) than camera (10.3)
        assert 10.0 < red_obs.x < 10.1
        # Fused covariance trace must be strictly smaller than either individual sensor
        assert np.trace(red_obs.covariance) < np.trace(tracker.lidar_covariance)
        assert red_obs.confidence > 0.9

        assert by_source["lidar"][0].color is None
        assert by_source["camera"][0].color == "yellow"

    def test_euclidean_gating_rejects_distant_pair(self) -> None:
        tracker = SensorFusionTracker(
            gate_threshold=0.5,
            gating_mode="euclidean",
            include_unmatched_camera=False,
        )
        lidar_clusters = np.array([[5.0, 0.0]])
        camera_dets = [BuoyDetection(color="red", x=6.0, y=0.0, confidence=0.9)]

        fused = tracker.associate_and_fuse(lidar_clusters, camera_dets)
        assert len(fused) == 1
        assert fused[0].source == "lidar"
        assert fused[0].color is None


# ---------------------------------------------------------------------------
# 6. Buoy & Navigation Gate Detector Tests
# ---------------------------------------------------------------------------


class TestGateDetector:
    def test_straight_ahead_red_left_green_right_gate(self) -> None:
        detector = GateDetector()
        buoys = [
            BuoyDetection(color="red", x=10.0, y=2.5, confidence=0.95),
            BuoyDetection(color="green", x=10.0, y=-2.5, confidence=0.92),
        ]
        gate = detector.select_target_gate(buoys)
        assert gate is not None
        assert isinstance(gate, NavigationGate)
        np.testing.assert_allclose(gate.midpoint, (10.0, 0.0), atol=1e-12)
        assert math.isclose(gate.width_m, 5.0, abs_tol=1e-12)
        assert math.isclose(gate.heading_rad, 0.0, abs_tol=1e-12)
        np.testing.assert_allclose(gate.heading_vector, (1.0, 0.0), atol=1e-12)
        assert math.isclose(gate.distance_m, 10.0, abs_tol=1e-12)

    def test_angled_gate_heading_vector(self) -> None:
        detector = GateDetector()
        # Gate angled +45 deg (CCW): left=(8, 4), right=(12, 0) -> midpoint=(10, 2)
        buoys = [
            BuoyDetection(color="red", x=8.0, y=4.0, confidence=0.9),
            BuoyDetection(color="green", x=12.0, y=0.0, confidence=0.9),
        ]
        gate = detector.select_target_gate(buoys)
        assert gate is not None
        np.testing.assert_allclose(gate.midpoint, (10.0, 2.0), atol=1e-12)
        assert math.isclose(gate.heading_rad, math.pi / 4.0, abs_tol=1e-12)
        np.testing.assert_allclose(
            gate.heading_vector,
            (math.sqrt(0.5), math.sqrt(0.5)),
            atol=1e-12,
        )

    def test_rejects_swapped_behind_low_conf_and_invalid_width_gates(self) -> None:
        detector = GateDetector(
            min_gate_width_m=2.0, max_gate_width_m=10.0, min_confidence=0.5
        )
        # Swapped: red on right (-y), green on left (+y)
        swapped = [
            BuoyDetection(color="red", x=10.0, y=-2.0, confidence=0.9),
            BuoyDetection(color="green", x=10.0, y=2.0, confidence=0.9),
        ]
        assert detector.select_target_gate(swapped) is None

        # Behind vessel (x < 0)
        behind = [
            BuoyDetection(color="red", x=-5.0, y=2.0, confidence=0.9),
            BuoyDetection(color="green", x=-5.0, y=-2.0, confidence=0.9),
        ]
        assert detector.select_target_gate(behind) is None

        # Too narrow (< 2.0m)
        narrow = [
            BuoyDetection(color="red", x=8.0, y=0.5, confidence=0.9),
            BuoyDetection(color="green", x=8.0, y=-0.5, confidence=0.9),
        ]
        assert detector.select_target_gate(narrow) is None

        # Low confidence
        low_conf = [
            BuoyDetection(color="red", x=8.0, y=2.0, confidence=0.2),
            BuoyDetection(color="green", x=8.0, y=-2.0, confidence=0.9),
        ]
        assert detector.select_target_gate(low_conf) is None

    def test_prioritizes_nearest_valid_gate_and_ignores_other_colors(self) -> None:
        detector = GateDetector()
        buoys = [
            # Farther gate at x=20
            BuoyDetection(color="red", x=20.0, y=3.0, confidence=0.95),
            BuoyDetection(color="green", x=20.0, y=-3.0, confidence=0.95),
            # Closer gate at x=8
            BuoyDetection(color="red", x=8.0, y=2.0, confidence=0.9),
            BuoyDetection(color="green", x=8.0, y=-2.0, confidence=0.9),
            # Distractor buoys (yellow & black)
            BuoyDetection(color="yellow", x=4.0, y=0.0, confidence=0.99),
            BuoyDetection(color="black", x=6.0, y=1.0, confidence=0.99),
        ]
        gates = detector.detect_gates(buoys)
        assert len(gates) >= 2
        target = detector.select_target_gate(buoys)
        assert target is not None
        np.testing.assert_allclose(target.midpoint, (8.0, 0.0), atol=1e-12)
        assert target.distance_m <= gates[1].distance_m

    def test_configurable_color_convention_and_world_frame_pose(self) -> None:
        # Custom convention: green on left, red on right; vessel at (10, 10) facing +y (pi/2)
        detector = GateDetector(left_color="green", right_color="red")
        buoys = [
            BuoyDetection(color="green", x=8.0, y=18.0, confidence=0.9),   # left of +y
            BuoyDetection(color="red", x=12.0, y=18.0, confidence=0.9),    # right of +y
        ]
        gate = detector.select_target_gate(
            buoys, vessel_pose=(10.0, 10.0, math.pi / 2.0)
        )
        assert gate is not None
        np.testing.assert_allclose(gate.midpoint, (10.0, 18.0), atol=1e-12)
        assert math.isclose(gate.heading_rad, math.pi / 2.0, abs_tol=1e-12)
        assert math.isclose(gate.distance_m, 8.0, abs_tol=1e-12)
