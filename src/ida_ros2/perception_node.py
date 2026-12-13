"""ROS2 Humble perception & sensor-fusion node for SUNGUR-D USV.

Wraps the pure-Python perception algorithms from ``ida_perception``:
- ``polar_to_cartesian`` + ``StatisticalOutlierRemoval`` + ``TemporalPersistenceFilter``
- ``MarineEKF`` (5-state localization)
- ``GateDetector`` (red-green buoy navigation gate detection)

ROS2 Interfaces (when ``ROS2_AVAILABLE`` is True):
- Subscriptions:
    - ``/scan`` (``sensor_msgs/msg/LaserScan``)
    - ``/imu/data`` (``sensor_msgs/msg/Imu``)
    - ``/zed2i/buoys`` (``std_msgs/msg/String`` JSON array of buoy detections)
- Publishers:
    - ``/sungur/filtered_obstacles`` (``sensor_msgs/msg/PointCloud2``)
    - ``/sungur/odometry`` (``nav_msgs/msg/Odometry``)
    - ``/sungur/active_gate`` (``geometry_msgs/msg/PoseStamped``)
"""

from __future__ import annotations

import json
import math
import struct
from typing import Any, Sequence

import numpy as np

from ida_perception import (
    BuoyDetection,
    GateDetector,
    LidarScan,
    MarineEKF,
    NavigationGate,
    StatisticalOutlierRemoval,
    TemporalPersistenceFilter,
    polar_to_cartesian,
)

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.node import Node as _RosNode
    from sensor_msgs.msg import Imu, LaserScan, PointCloud2, PointField
    from std_msgs.msg import Header, String

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - exercised in non-ROS2 test environments
    rclpy = None  # type: ignore[assignment]
    PoseStamped = Any  # type: ignore[assignment,misc]
    Odometry = Any  # type: ignore[assignment,misc]
    Imu = Any  # type: ignore[assignment,misc]
    LaserScan = Any  # type: ignore[assignment,misc]
    PointCloud2 = Any  # type: ignore[assignment,misc]
    PointField = Any  # type: ignore[assignment,misc]
    Header = Any  # type: ignore[assignment,misc]
    String = Any  # type: ignore[assignment,misc]
    ROS2_AVAILABLE = False

    class _RosNode:  # type: ignore[no-redef]
        """Lightweight fallback base class when ROS2 (``rclpy``) is unavailable."""

        def __init__(self, node_name: str, **kwargs: Any) -> None:
            self._node_name = node_name

        def get_name(self) -> str:
            return self._node_name


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    """Extract yaw angle (radians) from a unit quaternion ``(x, y, z, w)``."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return float(math.atan2(siny_cosp, cosy_cosp))


def _yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    """Convert a planar yaw angle (radians) to quaternion ``(x, y, z, w)``."""
    half = 0.5 * yaw
    return (0.0, 0.0, float(math.sin(half)), float(math.cos(half)))


class SungurPerceptionNode(_RosNode):
    """ROS2 perception node with decoupled pure-Python processing methods."""

    def __init__(
        self,
        node_name: str = "sungur_perception_node",
        *,
        range_min: float = 0.20,
        range_max: float = 25.0,
        sor_k_neighbors: int = 6,
        sor_std_ratio: float = 1.5,
        persistence_cell_size: float = 0.25,
        persistence_min_hits: int = 3,
        persistence_max_hits: int = 10,
        persistence_decay: int = 1,
        min_gate_width_m: float = 2.0,
        max_gate_width_m: float = 10.0,
        min_buoy_confidence: float = 0.45,
        frame_id: str = "base_link",
        odom_frame_id: str = "odom",
        enable_ros: bool = True,
    ) -> None:
        self._ros_enabled = bool(ROS2_AVAILABLE and enable_ros)
        if self._ros_enabled:
            super().__init__(node_name)
        else:
            _RosNode.__init__(self, node_name)

        self.range_min = float(range_min)
        self.range_max = float(range_max)
        self.frame_id = frame_id
        self.odom_frame_id = odom_frame_id

        self.sor_filter = StatisticalOutlierRemoval(
            k_neighbors=sor_k_neighbors,
            std_ratio=sor_std_ratio,
        )
        self.persistence_filter = TemporalPersistenceFilter(
            cell_size=persistence_cell_size,
            min_hits=persistence_min_hits,
            max_hits=persistence_max_hits,
            decay=persistence_decay,
        )
        self.ekf = MarineEKF()
        self.gate_detector = GateDetector(
            min_gate_width_m=min_gate_width_m,
            max_gate_width_m=max_gate_width_m,
            min_confidence=min_buoy_confidence,
        )

        self._last_imu_stamp_sec: float | None = None
        self.last_filtered_obstacles: np.ndarray = np.empty((0, 2), dtype=np.float64)
        self.last_active_gate: NavigationGate | None = None

        if self._ros_enabled:
            self._init_ros_interfaces()

    def _init_ros_interfaces(self) -> None:  # pragma: no cover - requires ROS2 runtime
        """Create ROS2 subscriptions and publishers."""
        self.scan_sub = self.create_subscription(
            LaserScan, "/scan", self._scan_callback, 10
        )
        self.imu_sub = self.create_subscription(
            Imu, "/imu/data", self._imu_callback, 20
        )
        self.buoy_sub = self.create_subscription(
            String, "/zed2i/buoys", self._buoys_callback, 10
        )

        self.obstacles_pub = self.create_publisher(
            PointCloud2, "/sungur/filtered_obstacles", 10
        )
        self.odom_pub = self.create_publisher(
            Odometry, "/sungur/odometry", 20
        )
        self.gate_pub = self.create_publisher(
            PoseStamped, "/sungur/active_gate", 10
        )

    # ------------------------------------------------------------------
    # Pure-Python adapter methods (usable with or without ROS2)
    # ------------------------------------------------------------------

    def process_scan(
        self,
        ranges: Sequence[float] | np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float | None = None,
        range_max: float | None = None,
    ) -> np.ndarray:
        """Convert a polar LiDAR scan to Cartesian and apply SOR + temporal filtering.

        Args:
            ranges: 1D sequence or array of LiDAR range readings in meters.
            angle_min: Start angle of the scan in radians.
            angle_increment: Angular step between consecutive rays in radians.
            range_min: Optional override for minimum valid range in meters.
            range_max: Optional override for maximum valid range in meters.

        Returns:
            ``(M, 2)`` float64 NumPy array of persistent, outlier-free ``[x, y]``
            obstacle points in meters.
        """
        scan = LidarScan(
            ranges=np.asarray(ranges, dtype=np.float64),
            angle_min=float(angle_min),
            angle_increment=float(angle_increment),
            range_min=self.range_min if range_min is None else float(range_min),
            range_max=self.range_max if range_max is None else float(range_max),
        )
        cartesian = polar_to_cartesian(scan)
        sor_inliers = self.sor_filter.filter(cartesian)
        persistent = self.persistence_filter.update(sor_inliers)
        self.last_filtered_obstacles = persistent
        return persistent

    def process_imu(
        self,
        yaw: float,
        yaw_rate: float,
        dt: float = 0.05,
        accel: float = 0.0,
    ) -> np.ndarray:
        """Predict and update the 5-state ``MarineEKF`` with an IMU reading.

        Args:
            yaw: Measured heading angle in radians.
            yaw_rate: Measured yaw angular velocity in rad/s.
            dt: Elapsed time since previous update in seconds.
            accel: Optional longitudinal acceleration in m/s^2.

        Returns:
            Updated 5-element state vector ``[x, y, yaw, v, yaw_rate]``.
        """
        if dt > 0.0:
            self.ekf.predict(dt, accel=accel)
        return self.ekf.update_imu(yaw=yaw, yaw_rate=yaw_rate)

    def process_buoys(
        self,
        detections: Sequence[BuoyDetection | dict[str, Any]],
        vessel_pose: tuple[float, float, float] = (0.0, 0.0, 0.0),
    ) -> NavigationGate | None:
        """Detect the nearest valid red-green navigation gate from buoy detections.

        Args:
            detections: Sequence of ``BuoyDetection`` objects or dictionaries
                containing ``color``, ``x``, ``y`` (and optional ``confidence``,
                ``radius_m``).
            vessel_pose: ``(x, y, yaw_rad)`` of the vessel in the detection frame.

        Returns:
            The nearest valid ``NavigationGate`` ahead of the vessel, or ``None``.
        """
        parsed: list[BuoyDetection] = []
        for det in detections:
            if isinstance(det, BuoyDetection):
                parsed.append(det)
            elif isinstance(det, dict):
                parsed.append(
                    BuoyDetection(
                        color=det["color"],
                        x=float(det["x"]),
                        y=float(det["y"]),
                        confidence=float(det.get("confidence", 1.0)),
                        radius_m=float(det.get("radius_m", 0.25)),
                    )
                )
            else:
                raise TypeError(
                    f"Expected BuoyDetection or dict, got {type(det).__name__}"
                )

        gate = self.gate_detector.select_target_gate(parsed, vessel_pose=vessel_pose)
        self.last_active_gate = gate
        return gate

    # ------------------------------------------------------------------
    # ROS2 callbacks and message builders
    # ------------------------------------------------------------------

    def _scan_callback(self, msg: LaserScan) -> None:  # pragma: no cover
        filtered = self.process_scan(
            ranges=msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min if msg.range_min > 0.0 else self.range_min,
            range_max=msg.range_max if msg.range_max > 0.0 else self.range_max,
        )
        cloud_msg = self._points_to_pointcloud2(filtered, msg.header)
        self.obstacles_pub.publish(cloud_msg)

    def _imu_callback(self, msg: Imu) -> None:  # pragma: no cover
        stamp_sec = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
        if self._last_imu_stamp_sec is None:
            dt = 0.0
        else:
            dt = max(0.0, stamp_sec - self._last_imu_stamp_sec)
        self._last_imu_stamp_sec = stamp_sec

        q = msg.orientation
        yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        yaw_rate = float(msg.angular_velocity.z)
        accel = float(msg.linear_acceleration.x)

        state = self.process_imu(yaw=yaw, yaw_rate=yaw_rate, dt=dt, accel=accel)
        odom_msg = self._state_to_odometry(state, msg.header.stamp)
        self.odom_pub.publish(odom_msg)

    def _buoys_callback(self, msg: String) -> None:  # pragma: no cover
        try:
            raw = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warning("Malformed JSON payload on /zed2i/buoys")
            return
        if not isinstance(raw, list):
            return

        gate = self.process_buoys(raw)
        if gate is not None:
            pose_msg = self._gate_to_pose_stamped(gate)
            self.gate_pub.publish(pose_msg)

    def _points_to_pointcloud2(
        self, points: np.ndarray, header: Header
    ) -> PointCloud2:  # pragma: no cover
        cloud = PointCloud2()
        cloud.header = header
        if not cloud.header.frame_id:
            cloud.header.frame_id = self.frame_id
        cloud.height = 1
        cloud.width = int(points.shape[0])
        cloud.is_dense = True
        cloud.is_bigendian = False
        cloud.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.point_step = 12
        cloud.row_step = cloud.point_step * cloud.width
        buf = bytearray(cloud.row_step)
        for idx, (px, py) in enumerate(points):
            struct.pack_into("<fff", buf, idx * 12, float(px), float(py), 0.0)
        cloud.data = bytes(buf)
        return cloud

    def _state_to_odometry(
        self, state: np.ndarray, stamp: Any
    ) -> Odometry:  # pragma: no cover
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame_id
        odom.child_frame_id = self.frame_id
        odom.pose.pose.position.x = float(state[0])
        odom.pose.pose.position.y = float(state[1])
        odom.pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quat(float(state[2]))
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(state[3])
        odom.twist.twist.angular.z = float(state[4])
        return odom

    def _gate_to_pose_stamped(
        self, gate: NavigationGate
    ) -> PoseStamped:  # pragma: no cover
        pose = PoseStamped()
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.header.frame_id = self.frame_id
        pose.pose.position.x = float(gate.midpoint[0])
        pose.pose.position.y = float(gate.midpoint[1])
        pose.pose.position.z = 0.0
        qx, qy, qz, qw = _yaw_to_quat(gate.heading_rad)
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        return pose


def main(args: list[str] | None = None) -> None:  # pragma: no cover
    """ROS2 entry point for ``SungurPerceptionNode``."""
    if not ROS2_AVAILABLE:
        raise RuntimeError(
            "ROS2 (rclpy) is not installed in this Python environment."
        )
    rclpy.init(args=args)
    node = SungurPerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()
