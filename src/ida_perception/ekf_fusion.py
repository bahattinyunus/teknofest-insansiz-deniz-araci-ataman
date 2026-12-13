"""5-state Marine Extended Kalman Filter and LiDAR-Camera sensor fusion tracker.

Provides:
- ``MarineEKF``: 5-state ``[x, y, yaw, v, yaw_rate]`` EKF with analytical
  Jacobian prediction, angle normalization to ``[-pi, pi]``, and Joseph-form
  covariance updates for GPS, IMU, and visual odometry measurements.
- ``SensorFusionTracker``: Associates 2D LiDAR obstacle clusters with camera
  buoy detections via Mahalanobis or Euclidean gating and produces
  covariance-weighted fused obstacle estimates.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Literal, Sequence

import numpy as np

from .buoy_detector import BuoyColor, BuoyDetection


def normalize_angle(angle: float) -> float:
    """Wrap an angle in radians into ``[-pi, pi]``."""
    return float((angle + math.pi) % (2.0 * math.pi) - math.pi)


class MarineEKF:
    """5-state Extended Kalman Filter for Unmanned Surface Vehicle (USV) localization.

    State vector:
        ``x = [x, y, yaw, v, yaw_rate]^T``
        - ``x``, ``y``: Position in meters (world/ENU frame).
        - ``yaw``: Heading angle in radians, normalized to ``[-pi, pi]``.
        - ``v``: Forward surge speed in m/s.
        - ``yaw_rate``: Heading angular velocity in rad/s.
    """

    STATE_DIM: int = 5

    def __init__(
        self,
        initial_state: np.ndarray | Sequence[float] | None = None,
        initial_covariance: np.ndarray | None = None,
        process_noise: np.ndarray | None = None,
        R_gps: np.ndarray | None = None,
        R_imu: np.ndarray | None = None,
        R_vo: np.ndarray | None = None,
    ) -> None:
        if initial_state is None:
            self.state = np.zeros(self.STATE_DIM, dtype=np.float64)
        else:
            self.state = np.asarray(initial_state, dtype=np.float64).reshape(-1).copy()
            if self.state.shape != (self.STATE_DIM,):
                raise ValueError(
                    f"initial_state must have length {self.STATE_DIM}, got {self.state.shape}"
                )
            self.state[2] = normalize_angle(float(self.state[2]))

        if initial_covariance is None:
            self.P = np.diag([1.0, 1.0, 0.2, 0.5, 0.2]).astype(np.float64)
        else:
            self.P = np.asarray(initial_covariance, dtype=np.float64).copy()
            if self.P.shape != (self.STATE_DIM, self.STATE_DIM):
                raise ValueError(
                    f"initial_covariance must have shape (5, 5), got {self.P.shape}"
                )

        if process_noise is None:
            self.Q = np.diag([0.05, 0.05, 0.02, 0.2, 0.05]).astype(np.float64)
        else:
            self.Q = np.asarray(process_noise, dtype=np.float64).copy()
            if self.Q.shape != (self.STATE_DIM, self.STATE_DIM):
                raise ValueError(
                    f"process_noise must have shape (5, 5), got {self.Q.shape}"
                )

        self.R_gps = (
            np.diag([0.8, 0.8]).astype(np.float64)
            if R_gps is None
            else np.asarray(R_gps, dtype=np.float64).copy()
        )
        self.R_imu = (
            np.diag([0.03, 0.05]).astype(np.float64)
            if R_imu is None
            else np.asarray(R_imu, dtype=np.float64).copy()
        )
        self.R_vo = (
            np.diag([0.25, 0.25, 0.05]).astype(np.float64)
            if R_vo is None
            else np.asarray(R_vo, dtype=np.float64).copy()
        )

        self._H_gps = np.array(
            [
                [1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0],
            ],
            dtype=np.float64,
        )
        self._H_imu = np.array(
            [
                [0.0, 0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 1.0],
            ],
            dtype=np.float64,
        )
        self._H_vo = np.array(
            [
                [1.0, 0.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0, 0.0],
            ],
            dtype=np.float64,
        )

    def predict(
        self,
        dt: float,
        accel: float = 0.0,
        yaw_accel: float = 0.0,
    ) -> np.ndarray:
        """Propagate state and covariance forward by ``dt`` seconds.

        Args:
            dt: Time step in seconds (must be >= 0).
            accel: Longitudinal surge acceleration input in m/s^2.
            yaw_accel: Angular yaw acceleration input in rad/s^2.

        Returns:
            Copy of the predicted 5-element state vector.
        """
        if dt < 0.0:
            raise ValueError(f"dt must be non-negative, got {dt}")
        if dt == 0.0:
            return self.state.copy()

        x, y, yaw, v, yaw_rate = self.state
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        ds = v * dt + 0.5 * accel * dt * dt

        x_new = x + ds * cos_y
        y_new = y + ds * sin_y
        yaw_new = normalize_angle(yaw + yaw_rate * dt + 0.5 * yaw_accel * dt * dt)
        v_new = v + accel * dt
        yaw_rate_new = yaw_rate + yaw_accel * dt

        self.state = np.array(
            [x_new, y_new, yaw_new, v_new, yaw_rate_new], dtype=np.float64
        )

        # Analytical Jacobian of the motion model w.r.t. state [x, y, yaw, v, yaw_rate]
        F = np.eye(self.STATE_DIM, dtype=np.float64)
        F[0, 2] = -ds * sin_y
        F[0, 3] = cos_y * dt
        F[1, 2] = ds * cos_y
        F[1, 3] = sin_y * dt
        F[2, 4] = dt

        self.P = F @ self.P @ F.T + self.Q * dt
        self.P = 0.5 * (self.P + self.P.T)
        return self.state.copy()

    def _joseph_update(
        self,
        z: np.ndarray,
        H: np.ndarray,
        R: np.ndarray,
        angle_indices: tuple[int, ...] = (),
    ) -> np.ndarray:
        """Apply a linear measurement update using the Joseph-form covariance equation."""
        y_innov = z - H @ self.state
        for idx in angle_indices:
            y_innov[idx] = normalize_angle(float(y_innov[idx]))

        S = H @ self.P @ H.T + R
        # Solve K = P H^T S^-1 via linear solve for numerical stability
        K = np.linalg.solve(S.T, (self.P @ H.T).T).T

        self.state = self.state + K @ y_innov
        self.state[2] = normalize_angle(float(self.state[2]))

        I_KH = np.eye(self.STATE_DIM, dtype=np.float64) - K @ H
        self.P = I_KH @ self.P @ I_KH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        return self.state.copy()

    def update_gps(
        self,
        x: float,
        y: float,
        R: np.ndarray | None = None,
    ) -> np.ndarray:
        """Incorporate a 2D GPS position measurement ``[x, y]``."""
        z = np.array([x, y], dtype=np.float64)
        R_mat = self.R_gps if R is None else np.asarray(R, dtype=np.float64)
        return self._joseph_update(z, self._H_gps, R_mat)

    def update_imu(
        self,
        yaw: float,
        yaw_rate: float,
        R: np.ndarray | None = None,
    ) -> np.ndarray:
        """Incorporate an IMU heading and yaw-rate measurement ``[yaw, yaw_rate]``."""
        z = np.array([normalize_angle(yaw), yaw_rate], dtype=np.float64)
        R_mat = self.R_imu if R is None else np.asarray(R, dtype=np.float64)
        return self._joseph_update(z, self._H_imu, R_mat, angle_indices=(0,))

    def update_visual_odometry(
        self,
        x: float,
        y: float,
        yaw: float,
        R: np.ndarray | None = None,
    ) -> np.ndarray:
        """Incorporate a visual odometry pose measurement ``[x, y, yaw]``."""
        z = np.array([x, y, normalize_angle(yaw)], dtype=np.float64)
        R_mat = self.R_vo if R is None else np.asarray(R, dtype=np.float64)
        return self._joseph_update(z, self._H_vo, R_mat, angle_indices=(2,))


@dataclass
class FusedObstacle:
    """Output obstacle or buoy from LiDAR-Camera sensor fusion.

    Attributes:
        x: Fused longitudinal coordinate in meters.
        y: Fused lateral coordinate in meters.
        color: Semantic buoy color if associated with a camera detection, else ``None``.
        confidence: Confidence score in ``[0.0, 1.0]``.
        source: Provenance of the obstacle (``'fused'``, ``'lidar'``, or ``'camera'``).
        covariance: ``(2, 2)`` position error covariance matrix in m^2.
    """

    x: float
    y: float
    color: BuoyColor | None
    confidence: float
    source: Literal["fused", "lidar", "camera"]
    covariance: np.ndarray


class SensorFusionTracker:
    """Associates 2D LiDAR obstacle clusters with camera buoy detections.

    Supports both Mahalanobis gating (accounting for sensor position
    covariances) and Euclidean distance gating. Matched pairs are combined via
    covariance-weighted (information-form) fusion so the more accurate sensor
    dominates the fused position while inheriting the camera's semantic color.
    """

    def __init__(
        self,
        gate_threshold: float = 2.5,
        gating_mode: Literal["mahalanobis", "euclidean"] = "mahalanobis",
        lidar_covariance: np.ndarray | None = None,
        camera_covariance: np.ndarray | None = None,
        include_unmatched_camera: bool = True,
        lidar_default_confidence: float = 0.7,
    ) -> None:
        if gate_threshold <= 0.0:
            raise ValueError(f"gate_threshold must be > 0, got {gate_threshold}")
        if gating_mode not in ("mahalanobis", "euclidean"):
            raise ValueError(
                f"gating_mode must be 'mahalanobis' or 'euclidean', got {gating_mode!r}"
            )

        self.gate_threshold = gate_threshold
        self.gating_mode: Literal["mahalanobis", "euclidean"] = gating_mode
        self.lidar_covariance = (
            np.diag([0.04, 0.04]).astype(np.float64)
            if lidar_covariance is None
            else np.asarray(lidar_covariance, dtype=np.float64).copy()
        )
        self.camera_covariance = (
            np.diag([0.36, 0.16]).astype(np.float64)
            if camera_covariance is None
            else np.asarray(camera_covariance, dtype=np.float64).copy()
        )
        self.include_unmatched_camera = include_unmatched_camera
        self.lidar_default_confidence = lidar_default_confidence

    def _compute_distance(
        self,
        lidar_pos: np.ndarray,
        cam_pos: np.ndarray,
        P_lidar: np.ndarray,
        P_cam: np.ndarray,
    ) -> float:
        diff = lidar_pos - cam_pos
        if self.gating_mode == "euclidean":
            return float(np.hypot(diff[0], diff[1]))
        S = P_lidar + P_cam
        d2 = float(diff.T @ np.linalg.solve(S, diff))
        return math.sqrt(max(d2, 0.0))

    def associate_and_fuse(
        self,
        lidar_clusters: np.ndarray | Sequence[Sequence[float]],
        camera_detections: Sequence[BuoyDetection],
    ) -> list[FusedObstacle]:
        """Associate LiDAR cluster centroids with camera buoy detections.

        Args:
            lidar_clusters: ``(N, 2)`` array or sequence of ``(x, y)`` LiDAR
                cluster centroids in meters.
            camera_detections: Sequence of ``BuoyDetection`` objects in the
                same coordinate frame.

        Returns:
            List of ``FusedObstacle`` objects containing fused pairs, unmatched
            LiDAR clusters, and (if enabled) unmatched camera detections.
        """
        clusters = np.asarray(lidar_clusters, dtype=np.float64)
        if clusters.size == 0:
            clusters = np.empty((0, 2), dtype=np.float64)
        elif clusters.ndim != 2 or clusters.shape[1] != 2:
            raise ValueError(
                f"lidar_clusters must have shape (N, 2), got {clusters.shape}"
            )

        n_lidar = clusters.shape[0]
        n_cam = len(camera_detections)

        P_l = self.lidar_covariance
        P_c = self.camera_covariance

        # Collect all candidate pairs within the association gate
        candidates: list[tuple[float, int, int]] = []
        for li in range(n_lidar):
            l_pos = clusters[li]
            for ci, det in enumerate(camera_detections):
                c_pos = np.array([det.x, det.y], dtype=np.float64)
                dist = self._compute_distance(l_pos, c_pos, P_l, P_c)
                if dist <= self.gate_threshold:
                    candidates.append((dist, li, ci))

        # Greedy 1-to-1 nearest-neighbor assignment
        candidates.sort(key=lambda item: item[0])
        matched_lidar: set[int] = set()
        matched_cam: set[int] = set()
        results: list[FusedObstacle] = []

        P_l_inv = np.linalg.inv(P_l)
        P_c_inv = np.linalg.inv(P_c)
        P_fused = np.linalg.inv(P_l_inv + P_c_inv)
        P_fused = 0.5 * (P_fused + P_fused.T)

        for _dist, li, ci in candidates:
            if li in matched_lidar or ci in matched_cam:
                continue
            matched_lidar.add(li)
            matched_cam.add(ci)

            l_pos = clusters[li]
            det = camera_detections[ci]
            c_pos = np.array([det.x, det.y], dtype=np.float64)

            fused_pos = P_fused @ (P_l_inv @ l_pos + P_c_inv @ c_pos)
            # Combine confidences probabilistically (Noisy-OR)
            fused_conf = 1.0 - (1.0 - det.confidence) * (
                1.0 - self.lidar_default_confidence
            )

            results.append(
                FusedObstacle(
                    x=float(fused_pos[0]),
                    y=float(fused_pos[1]),
                    color=det.color,
                    confidence=float(min(max(fused_conf, 0.0), 1.0)),
                    source="fused",
                    covariance=P_fused.copy(),
                )
            )

        # Add unmatched LiDAR clusters
        for li in range(n_lidar):
            if li not in matched_lidar:
                results.append(
                    FusedObstacle(
                        x=float(clusters[li, 0]),
                        y=float(clusters[li, 1]),
                        color=None,
                        confidence=self.lidar_default_confidence,
                        source="lidar",
                        covariance=P_l.copy(),
                    )
                )

        # Add unmatched camera detections if configured
        if self.include_unmatched_camera:
            for ci, det in enumerate(camera_detections):
                if ci not in matched_cam:
                    results.append(
                        FusedObstacle(
                            x=float(det.x),
                            y=float(det.y),
                            color=det.color,
                            confidence=float(det.confidence),
                            source="camera",
                            covariance=P_c.copy(),
                        )
                    )

        return results
