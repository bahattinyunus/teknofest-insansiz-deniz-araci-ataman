"""ROS2 Humble navigation & path-planning node for SUNGUR-D USV.

Wraps the pure-Python navigation algorithms from ``ida_navigation``:
- ``Costmap2D`` (layered static/dynamic costmap with precomputed inflation)
- ``EnhancedAStarPlanner`` (risk-aware 8-connected global A* planner)
- ``LocalObstacleAvoidance`` (DWA reactive local velocity controller)

ROS2 Interfaces (when ``ROS2_AVAILABLE`` is True):
- Subscriptions:
    - ``/sungur/filtered_obstacles`` (``sensor_msgs/msg/PointCloud2``)
    - ``/sungur/odometry`` (``nav_msgs/msg/Odometry``)
    - ``/goal_pose`` (``geometry_msgs/msg/PoseStamped``)
- Publishers:
    - ``/sungur/global_path`` (``nav_msgs/msg/Path``)
    - ``/cmd_vel`` (``geometry_msgs/msg/Twist``)
"""

from __future__ import annotations

import math
import struct
from typing import Any, Iterable, Sequence

import numpy as np

from ida_navigation import (
    Costmap2D,
    EnhancedAStarPlanner,
    LocalObstacleAvoidance,
    LocalPlannerConfig,
    PlanResult,
    RobotState,
    VelocityCommand,
)

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped, Twist
    from nav_msgs.msg import Odometry, Path
    from rclpy.node import Node as _RosNode
    from sensor_msgs.msg import PointCloud2

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - exercised in non-ROS2 test environments
    rclpy = None  # type: ignore[assignment]
    PoseStamped = Any  # type: ignore[assignment,misc]
    Twist = Any  # type: ignore[assignment,misc]
    Odometry = Any  # type: ignore[assignment,misc]
    Path = Any  # type: ignore[assignment,misc]
    PointCloud2 = Any  # type: ignore[assignment,misc]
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


def _pointcloud2_to_xy(msg: PointCloud2) -> np.ndarray:  # pragma: no cover
    """Unpack ``(x, y)`` float32 pairs from a ROS2 ``PointCloud2`` message."""
    field_offsets = {f.name: f.offset for f in msg.fields}
    if "x" not in field_offsets or "y" not in field_offsets:
        return np.empty((0, 2), dtype=np.float64)

    x_off = field_offsets["x"]
    y_off = field_offsets["y"]
    step = msg.point_step
    n_points = msg.width * msg.height
    if n_points == 0 or step <= 0:
        return np.empty((0, 2), dtype=np.float64)

    fmt_prefix = ">" if msg.is_bigendian else "<"
    pts: list[tuple[float, float]] = []
    data = msg.data
    for i in range(n_points):
        base = i * step
        x_val = struct.unpack_from(f"{fmt_prefix}f", data, base + x_off)[0]
        y_val = struct.unpack_from(f"{fmt_prefix}f", data, base + y_off)[0]
        if math.isfinite(x_val) and math.isfinite(y_val):
            pts.append((float(x_val), float(y_val)))
    if not pts:
        return np.empty((0, 2), dtype=np.float64)
    return np.asarray(pts, dtype=np.float64)


class SungurNavigationNode(_RosNode):
    """ROS2 navigation node with decoupled pure-Python planning adapters."""

    def __init__(
        self,
        node_name: str = "sungur_navigation_node",
        *,
        width_m: float = 40.0,
        height_m: float = 40.0,
        resolution: float = 0.25,
        origin_x: float = 0.0,
        origin_y: float = 0.0,
        robot_radius: float = 0.55,
        inflation_radius: float = 1.50,
        cost_scaling_factor: float = 2.5,
        obstacle_weight: float = 2.0,
        allow_diagonal: bool = True,
        heuristic: str = "euclidean",
        local_config: LocalPlannerConfig | None = None,
        control_frequency_hz: float = 15.0,
        map_frame_id: str = "map",
        enable_ros: bool = True,
    ) -> None:
        self._ros_enabled = bool(ROS2_AVAILABLE and enable_ros)
        if self._ros_enabled:
            super().__init__(node_name)
        else:
            _RosNode.__init__(self, node_name)

        self.map_frame_id = map_frame_id
        self.control_frequency_hz = float(control_frequency_hz)

        self.costmap = Costmap2D(
            width_m=width_m,
            height_m=height_m,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            robot_radius=robot_radius,
            inflation_radius=inflation_radius,
            cost_scaling_factor=cost_scaling_factor,
        )
        self.global_planner = EnhancedAStarPlanner(
            costmap=self.costmap,
            obstacle_weight=obstacle_weight,
            allow_diagonal=allow_diagonal,
            heuristic=heuristic,
        )
        self.local_planner = LocalObstacleAvoidance(
            config=local_config or LocalPlannerConfig()
        )

        self.current_state = RobotState(x=0.0, y=0.0, yaw=0.0)
        self.current_path: list[tuple[float, float]] = []
        self.current_goal: tuple[float, float] | None = None
        self.last_cmd = VelocityCommand(0.0, 0.0)

        if self._ros_enabled:
            self._init_ros_interfaces()

    def _init_ros_interfaces(self) -> None:  # pragma: no cover - requires ROS2 runtime
        """Create ROS2 subscriptions, publishers, and local-control timer."""
        self.obstacles_sub = self.create_subscription(
            PointCloud2, "/sungur/filtered_obstacles", self._obstacles_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/sungur/odometry", self._odom_callback, 20
        )
        self.goal_sub = self.create_subscription(
            PoseStamped, "/goal_pose", self._goal_callback, 10
        )

        self.path_pub = self.create_publisher(Path, "/sungur/global_path", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        period = 1.0 / max(self.control_frequency_hz, 1e-3)
        self.control_timer = self.create_timer(period, self._control_timer_callback)

    # ------------------------------------------------------------------
    # Pure-Python adapter methods (usable with or without ROS2)
    # ------------------------------------------------------------------

    def update_obstacles(
        self,
        points: Iterable[Sequence[float]] | np.ndarray,
        *,
        clear_existing: bool = True,
        decay_factor: float | None = None,
    ) -> np.ndarray:
        """Stamp filtered obstacle points into the dynamic costmap layer.

        Args:
            points: Iterable or ``(N, 2)``/``(N, 3)`` array of ``(x, y)`` or
                ``(x, y, radius)`` obstacles in world coordinates [m].
            clear_existing: If True, clear previous dynamic obstacles before
                stamping ``points``.
            decay_factor: Optional decay factor in ``[0.0, 1.0]`` applied to
                existing dynamic obstacles before stamping new ones.

        Returns:
            Updated uint8 master costmap grid.
        """
        if decay_factor is not None:
            self.costmap.decay_dynamic_layer(decay_factor)
            clear_existing = False
        self.costmap.update_dynamic_obstacles(points, clear_existing=clear_existing)
        return self.costmap.update_master_grid()

    def plan_global(
        self,
        start: tuple[float, float],
        goal: tuple[float, float],
        *,
        smooth: bool | None = None,
    ) -> PlanResult:
        """Compute a collision-free global path using ``EnhancedAStarPlanner``.

        Args:
            start: ``(x, y)`` start position in world meters.
            goal: ``(x, y)`` goal position in world meters.
            smooth: Optional override for line-of-sight path smoothing.

        Returns:
            ``PlanResult`` containing path waypoints, cost, and success flag.
        """
        result = self.global_planner.plan(start, goal, smooth=smooth)
        if result.success:
            self.current_path = list(result.path)
            self.current_goal = (float(goal[0]), float(goal[1]))
        return result

    def compute_local_cmd(
        self,
        robot_state: RobotState | Sequence[float],
        global_path: Sequence[tuple[float, float]] | None = None,
    ) -> VelocityCommand:
        """Compute a reactive ``VelocityCommand(linear_vel, angular_vel)``.

        Args:
            robot_state: ``RobotState`` instance or sequence ``(x, y, yaw)`` /
                ``(x, y, yaw, linear_vel, angular_vel)``.
            global_path: Optional path override; defaults to ``self.current_path``.

        Returns:
            ``VelocityCommand`` with safe ``(linear_vel, angular_vel)``.
        """
        if isinstance(robot_state, RobotState):
            state = robot_state
        else:
            vals = list(robot_state)
            if len(vals) == 3:
                state = RobotState(
                    x=float(vals[0]), y=float(vals[1]), yaw=float(vals[2])
                )
            elif len(vals) >= 5:
                state = RobotState(
                    x=float(vals[0]),
                    y=float(vals[1]),
                    yaw=float(vals[2]),
                    linear_vel=float(vals[3]),
                    angular_vel=float(vals[4]),
                )
            else:
                raise ValueError(
                    "robot_state must be RobotState or sequence of length 3 or 5"
                )

        self.current_state = state
        path = self.current_path if global_path is None else global_path
        cmd = self.local_planner.compute_velocity(state, path, self.costmap)
        self.last_cmd = cmd
        return cmd

    # ------------------------------------------------------------------
    # ROS2 callbacks and message builders
    # ------------------------------------------------------------------

    def _obstacles_callback(self, msg: PointCloud2) -> None:  # pragma: no cover
        pts = _pointcloud2_to_xy(msg)
        self.update_obstacles(pts, clear_existing=True)

    def _odom_callback(self, msg: Odometry) -> None:  # pragma: no cover
        q = msg.pose.pose.orientation
        self.current_state = RobotState(
            x=float(msg.pose.pose.position.x),
            y=float(msg.pose.pose.position.y),
            yaw=_quat_to_yaw(q.x, q.y, q.z, q.w),
            linear_vel=float(msg.twist.twist.linear.x),
            angular_vel=float(msg.twist.twist.angular.z),
        )

    def _goal_callback(self, msg: PoseStamped) -> None:  # pragma: no cover
        start = (self.current_state.x, self.current_state.y)
        goal = (float(msg.pose.position.x), float(msg.pose.position.y))
        result = self.plan_global(start, goal)
        if result.success:
            self.path_pub.publish(self._path_to_ros_msg(result.path))

    def _control_timer_callback(self) -> None:  # pragma: no cover
        if not self.current_path:
            return
        cmd = self.compute_local_cmd(self.current_state)
        twist = Twist()
        twist.linear.x = float(cmd.linear_vel)
        twist.angular.z = float(cmd.angular_vel)
        self.cmd_vel_pub.publish(twist)

    def _path_to_ros_msg(
        self, waypoints: Sequence[tuple[float, float]]
    ) -> Path:  # pragma: no cover
        path_msg = Path()
        now = self.get_clock().now().to_msg()
        path_msg.header.stamp = now
        path_msg.header.frame_id = self.map_frame_id
        for wx, wy in waypoints:
            pose = PoseStamped()
            pose.header.stamp = now
            pose.header.frame_id = self.map_frame_id
            pose.pose.position.x = float(wx)
            pose.pose.position.y = float(wy)
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        return path_msg


def main(args: list[str] | None = None) -> None:  # pragma: no cover
    """ROS2 entry point for ``SungurNavigationNode``."""
    if not ROS2_AVAILABLE:
        raise RuntimeError(
            "ROS2 (rclpy) is not installed in this Python environment."
        )
    rclpy.init(args=args)
    node = SungurNavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()
