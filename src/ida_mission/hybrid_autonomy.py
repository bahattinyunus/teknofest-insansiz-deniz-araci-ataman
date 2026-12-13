"""Hybrid autonomy controller integrating Parkur 1/2/3 navigation for SUNGUR-D.

Combines:
- **Parkur 1 (GEOMETRIC_GATE)**: Low-latency deterministic red/green buoy gate
  alignment via ``GateDetector``, exponential moving average (EMA) midpoint
  smoothing, ``HeadingPIDController`` + surge ``PIDController``, and a reactive
  close-range LiDAR safety reflex. Crucially, updates ``Costmap2D`` in the
  background ("warm costmap") so transitioning to Parkur 2 has zero cold-start
  delay.
- **Parkur 2 (COSTMAP_ASTAR)**: Seamless handoff to the already-warm
  ``Costmap2D`` + ``EnhancedAStarPlanner`` + ``LocalObstacleAvoidance`` (DWA)
  with differential thrust conversion via ``T200ThrusterMixer``.
- **Parkur 3 (PRECISION_DOCKING)**: Two-stage low-speed docking approach with
  heading alignment and smooth stop.
- **Full perception & safety stack**: ``StatisticalOutlierRemoval``,
  ``TemporalPersistenceFilter``, ``MarineEKF``, and ``SafetyWatchdog``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
import math
from typing import Literal, Sequence

import numpy as np

from ida_control import (
    HeadingPIDController,
    MixerConfig,
    PIDController,
    PIDGains,
    T200ThrusterMixer,
    USVState,
    wrap_angle,
)
from ida_navigation import (
    Costmap2D,
    EnhancedAStarPlanner,
    INSCRIBED_INFLATED_OBSTACLE,
    LocalObstacleAvoidance,
    LocalPlannerConfig,
    RobotState,
)
from ida_perception import (
    BuoyDetection,
    GateDetector,
    LidarScan,
    MarineEKF,
    StatisticalOutlierRemoval,
    TemporalPersistenceFilter,
    polar_to_cartesian,
)
from .mission_profiles import DockingTarget
from .state_machine import (
    MissionState,
    SafetyLimits,
    SafetyWatchdog,
    TelemetrySnapshot,
)


class AutonomyMode(Enum):
    """Operational autonomy modes for the SUNGUR-D hybrid controller."""

    GEOMETRIC_GATE = "GEOMETRIC_GATE"
    COSTMAP_ASTAR = "COSTMAP_ASTAR"
    PRECISION_DOCKING = "PRECISION_DOCKING"
    EMERGENCY_STOP = "EMERGENCY_STOP"


@dataclass
class HybridAutonomyConfig:
    """Tuning parameters for ``HybridAutonomyController``."""

    # Coordinate frame of incoming BuoyDetection objects
    buoy_frame: Literal["body", "world"] = "body"

    # Parkur 1: Geometric gate tracking & EMA smoothing
    ema_alpha: float = 0.4
    ema_reset_jump_m: float = 4.0
    gate_cruise_speed_mps: float = 1.25
    reflex_distance_m: float = 2.2
    reflex_fov_rad: float = math.radians(50.0)

    # Parkur 2: Costmap + Enhanced A* + DWA
    replan_interval_steps: int = 5
    costmap_decay_factor: float = 0.94
    max_linear_vel: float = 1.5
    max_angular_vel: float = 1.2

    # Parkur 3: Precision docking
    docking_approach_speed_mps: float = 0.75
    docking_final_speed_mps: float = 0.35
    docking_tolerance_m: float = 0.6
    docking_heading_tolerance_rad: float = 0.25
    docking_stop_speed_mps: float = 0.15

    # Perception filtering
    sor_k_neighbors: int = 4
    sor_std_ratio: float = 1.5
    persistence_cell_size_m: float = 0.4
    persistence_min_hits: int = 2
    persistence_max_hits: int = 8
    persistence_decay: int = 1

    # EKF & safety
    enable_ekf: bool = True
    watchdog_limits: SafetyLimits | None = None


@dataclass
class ControlTickResult:
    """Structured output returned by ``HybridAutonomyController.step``."""

    mode: AutonomyMode
    left_pwm: float
    right_pwm: float
    target_point: tuple[float, float] | None
    active_path: list[tuple[float, float]] = field(default_factory=list)
    warm_costmap_cells: int = 0
    watchdog_ok: bool = True
    estimated_pose: tuple[float, float, float] = (0.0, 0.0, 0.0)
    min_lidar_range_m: float = math.inf
    reflex_active: bool = False
    watchdog_violations: tuple[str, ...] = ()
    docked: bool = False


class HybridAutonomyController:
    """Unified 3-parkur hybrid autonomy controller for SUNGUR-D USV."""

    def __init__(
        self,
        costmap: Costmap2D | None = None,
        config: HybridAutonomyConfig | None = None,
        initial_mode: AutonomyMode = AutonomyMode.GEOMETRIC_GATE,
        gate_detector: GateDetector | None = None,
        astar_planner: EnhancedAStarPlanner | None = None,
        local_planner: LocalObstacleAvoidance | None = None,
        thruster_mixer: T200ThrusterMixer | None = None,
        watchdog: SafetyWatchdog | None = None,
    ) -> None:
        self.config = config or HybridAutonomyConfig()
        self.costmap = costmap or Costmap2D(
            width_m=120.0,
            height_m=50.0,
            resolution=0.5,
            origin_x=-5.0,
            origin_y=-25.0,
            robot_radius=0.8,
            inflation_radius=2.2,
            cost_scaling_factor=2.5,
        )

        # Perception & fusion modules
        self.gate_detector = gate_detector or GateDetector(
            min_gate_width_m=2.0,
            max_gate_width_m=12.0,
            min_confidence=0.3,
            min_forward_x=0.3,
        )
        self.sor_filter = StatisticalOutlierRemoval(
            k_neighbors=self.config.sor_k_neighbors,
            std_ratio=self.config.sor_std_ratio,
        )
        self.persistence_filter = TemporalPersistenceFilter(
            cell_size=self.config.persistence_cell_size_m,
            min_hits=self.config.persistence_min_hits,
            max_hits=self.config.persistence_max_hits,
            decay=self.config.persistence_decay,
        )
        self.ekf = MarineEKF(
            R_gps=np.diag([0.04, 0.04]),
            R_imu=np.diag([0.01, 0.02]),
        )
        self._ekf_initialized = False

        # Navigation planners
        self.astar_planner = astar_planner or EnhancedAStarPlanner(
            costmap=self.costmap,
            obstacle_weight=2.5,
            allow_diagonal=True,
            smooth=True,
        )
        self.local_planner = local_planner or LocalObstacleAvoidance(
            LocalPlannerConfig(
                max_linear_vel=self.config.max_linear_vel,
                max_angular_vel=self.config.max_angular_vel,
                max_linear_accel=2.5,
                max_angular_accel=3.0,
                dt=0.25,
                predict_time=1.6,
                sim_steps=8,
                v_samples=7,
                w_samples=15,
                window_size_m=16.0,
                lookahead_dist=3.5,
                goal_tolerance=0.6,
                progress_weight=2.6,
                heading_weight=1.0,
                clearance_weight=3.5,
                velocity_weight=0.7,
            )
        )

        # Low-level controllers & thruster mixer
        self.heading_pid = HeadingPIDController(
            PIDGains(kp=1.35, ki=0.05, kd=0.35, derivative_filter_tau=0.05, integral_limit=0.5),
            output_min=-1.0,
            output_max=1.0,
        )
        self.surge_pid = PIDController(
            PIDGains(kp=0.75, ki=0.12, kd=0.08, derivative_filter_tau=0.05, integral_limit=1.0),
            output_min=-1.0,
            output_max=1.0,
        )
        self.thruster_mixer = thruster_mixer or T200ThrusterMixer(
            MixerConfig(max_slew_rate_us_per_s=1200.0)
        )

        # Safety watchdog
        self.watchdog = watchdog or SafetyWatchdog(self.config.watchdog_limits)

        # Internal state
        self._mode: AutonomyMode = initial_mode
        self._goal: tuple[float, float] | None = None
        self._dock_target: DockingTarget | None = None
        self._dock_staging_reached: bool = False
        self._ema_gate_midpoint: tuple[float, float] | None = None
        self._active_path: list[tuple[float, float]] = []
        self._steps_since_replan: int = 0
        self._sim_time: float = 0.0
        self._warm_costmap_cells: int = int(np.count_nonzero(self.costmap.master_grid))

    # ------------------------------------------------------------------
    # Public state & mode management
    # ------------------------------------------------------------------

    @property
    def mode(self) -> AutonomyMode:
        """Current autonomy mode."""
        return self._mode

    @property
    def active_path(self) -> list[tuple[float, float]]:
        """Most recently planned A* path in world coordinates."""
        return list(self._active_path)

    @property
    def warm_costmap_cells(self) -> int:
        """Number of non-zero cells currently populated in the costmap."""
        return self._warm_costmap_cells

    def set_goal(self, goal: tuple[float, float]) -> None:
        """Set the world-frame navigation goal for A* / fallback guidance."""
        self._goal = (float(goal[0]), float(goal[1]))
        self._active_path = []
        self._steps_since_replan = self.config.replan_interval_steps

    def set_dock_target(self, target: DockingTarget) -> None:
        """Configure the Parkur 3 precision docking target."""
        self._dock_target = target
        self._dock_staging_reached = False
        self._goal = target.position

    def set_mode(
        self,
        mode: AutonomyMode,
        goal: tuple[float, float] | None = None,
        dock_target: DockingTarget | None = None,
    ) -> None:
        """Transition the controller to ``mode`` and optionally update goal/dock target."""
        if mode != self._mode:
            self.heading_pid.reset()
            self.surge_pid.reset()
            if mode == AutonomyMode.COSTMAP_ASTAR:
                self._active_path = []
                self._steps_since_replan = self.config.replan_interval_steps
            elif mode == AutonomyMode.PRECISION_DOCKING:
                self._dock_staging_reached = False
                self._active_path = []
        self._mode = mode
        if goal is not None:
            self.set_goal(goal)
        if dock_target is not None:
            self.set_dock_target(dock_target)

    def reset_emergency_stop(self, resume_mode: AutonomyMode = AutonomyMode.GEOMETRIC_GATE) -> None:
        """Clear a latched EMERGENCY_STOP and resume in ``resume_mode``."""
        self._mode = resume_mode
        self.heading_pid.reset()
        self.surge_pid.reset()
        self.thruster_mixer.reset()

    # ------------------------------------------------------------------
    # Perception, EKF, and background warm costmap pipeline
    # ------------------------------------------------------------------

    def _update_ekf(self, state: USVState, dt: float) -> tuple[float, float, float]:
        """Update the 5-state MarineEKF and return ``(est_x, est_y, est_yaw)``."""
        if not self.config.enable_ekf:
            return state.x, state.y, state.yaw

        if not self._ekf_initialized:
            self.ekf.state = np.array(
                [state.x, state.y, wrap_angle(state.yaw), state.surge_vel, state.yaw_rate],
                dtype=np.float64,
            )
            self.ekf.P = np.diag([0.05, 0.05, 0.02, 0.1, 0.05]).astype(np.float64)
            self._ekf_initialized = True
        else:
            self.ekf.state[3] = state.surge_vel
            self.ekf.predict(dt)
            self.ekf.update_gps(state.x, state.y)
            self.ekf.update_imu(state.yaw, state.yaw_rate)

        return (
            float(self.ekf.state[0]),
            float(self.ekf.state[1]),
            float(self.ekf.state[2]),
        )

    def _process_lidar_and_warm_costmap(
        self,
        lidar_scan: LidarScan | None,
        pose: tuple[float, float, float],
    ) -> tuple[np.ndarray, np.ndarray, float]:
        """Filter LiDAR scan (SOR + Temporal Persistence) and update Costmap2D.

        Runs in EVERY autonomy mode so the costmap is already warm when
        transitioning from Parkur 1 (GEOMETRIC_GATE) to Parkur 2 (COSTMAP_ASTAR).

        Returns:
            ``(persistent_body_pts, persistent_world_pts, min_range_m)``
        """
        est_x, est_y, est_yaw = pose
        if lidar_scan is None:
            self._warm_costmap_cells = int(np.count_nonzero(self.costmap.master_grid))
            return (
                np.empty((0, 2), dtype=np.float64),
                np.empty((0, 2), dtype=np.float64),
                math.inf,
            )

        raw_body = polar_to_cartesian(lidar_scan)
        if raw_body.shape[0] == 0:
            self.persistence_filter.update(np.empty((0, 2), dtype=np.float64))
            self.costmap.decay_dynamic_layer(self.config.costmap_decay_factor)
            self._warm_costmap_cells = int(np.count_nonzero(self.costmap.master_grid))
            return (
                np.empty((0, 2), dtype=np.float64),
                np.empty((0, 2), dtype=np.float64),
                math.inf,
            )

        # Stage 1: Statistical Outlier Removal (strip isolated wave-glint spikes)
        if raw_body.shape[0] >= self.config.sor_k_neighbors + 1:
            filtered_body = self.sor_filter.filter(raw_body)
        else:
            filtered_body = raw_body

        # Transform SOR-filtered points into world frame for temporal persistence
        cos_y = math.cos(est_yaw)
        sin_y = math.sin(est_yaw)
        if filtered_body.shape[0] > 0:
            wx = est_x + filtered_body[:, 0] * cos_y - filtered_body[:, 1] * sin_y
            wy = est_y + filtered_body[:, 0] * sin_y + filtered_body[:, 1] * cos_y
            world_pts = np.column_stack((wx, wy))
        else:
            world_pts = np.empty((0, 2), dtype=np.float64)

        # Stage 2: Temporal Persistence Filter in world frame
        persistent_world = self.persistence_filter.update(world_pts)

        # Stage 3: Update Costmap2D dynamic layer (warm background update)
        self.costmap.decay_dynamic_layer(self.config.costmap_decay_factor)
        if persistent_world.shape[0] > 0:
            self.costmap.update_dynamic_obstacles(persistent_world)
        master = self.costmap.update_master_grid()
        self._warm_costmap_cells = int(np.count_nonzero(master))

        # Transform persistent points back to body frame for reflex & clearance checks
        if persistent_world.shape[0] > 0:
            dx = persistent_world[:, 0] - est_x
            dy = persistent_world[:, 1] - est_y
            bx = dx * cos_y + dy * sin_y
            by = -dx * sin_y + dy * cos_y
            persistent_body = np.column_stack((bx, by))
            min_range = float(np.min(np.hypot(bx, by)))
        else:
            persistent_body = np.empty((0, 2), dtype=np.float64)
            min_range = math.inf

        return persistent_body, persistent_world, min_range

    # ------------------------------------------------------------------
    # Mode-specific control policies
    # ------------------------------------------------------------------

    def _compute_geometric_gate_control(
        self,
        state: USVState,
        pose: tuple[float, float, float],
        buoy_detections: Sequence[BuoyDetection] | None,
        persistent_body_pts: np.ndarray,
        dt: float,
    ) -> tuple[float, float, tuple[float, float] | None, bool]:
        """Parkur 1: Deterministic GateDetector + EMA midpoint + PID + safety reflex."""
        cfg = self.config
        est_x, est_y, est_yaw = pose
        cos_y = math.cos(est_yaw)
        sin_y = math.sin(est_yaw)

        target_world: tuple[float, float] | None = None

        if buoy_detections:
            if cfg.buoy_frame == "body":
                gate = self.gate_detector.select_target_gate(
                    buoy_detections, vessel_pose=(0.0, 0.0, 0.0)
                )
                if gate is not None:
                    mx_b, my_b = gate.midpoint
                    mx_w = est_x + mx_b * cos_y - my_b * sin_y
                    my_w = est_y + mx_b * sin_y + my_b * cos_y
                    raw_target = (mx_w, my_w)
                else:
                    raw_target = None
            else:
                gate = self.gate_detector.select_target_gate(
                    buoy_detections, vessel_pose=pose
                )
                raw_target = gate.midpoint if gate is not None else None

            if raw_target is not None:
                if self._ema_gate_midpoint is None:
                    self._ema_gate_midpoint = raw_target
                else:
                    jump = math.hypot(
                        raw_target[0] - self._ema_gate_midpoint[0],
                        raw_target[1] - self._ema_gate_midpoint[1],
                    )
                    if jump > cfg.ema_reset_jump_m:
                        self._ema_gate_midpoint = raw_target
                    else:
                        a = cfg.ema_alpha
                        self._ema_gate_midpoint = (
                            a * raw_target[0] + (1.0 - a) * self._ema_gate_midpoint[0],
                            a * raw_target[1] + (1.0 - a) * self._ema_gate_midpoint[1],
                        )
                target_world = self._ema_gate_midpoint

        if target_world is None:
            if self._goal is not None:
                target_world = self._goal
            elif self._ema_gate_midpoint is not None:
                # Continue forward along current heading if last gate just passed
                target_world = (est_x + 5.0 * cos_y, est_y + 5.0 * sin_y)
            else:
                target_world = (est_x + 5.0 * cos_y, est_y + 5.0 * sin_y)

        desired_yaw = math.atan2(target_world[1] - est_y, target_world[0] - est_x)
        heading_err = wrap_angle(desired_yaw - est_yaw)
        yaw_cmd = self.heading_pid.update(desired_yaw, est_yaw, dt)

        speed_scale = max(0.35, math.cos(heading_err))
        desired_speed = cfg.gate_cruise_speed_mps * speed_scale
        surge_fb = self.surge_pid.update(desired_speed, state.surge_vel, dt)
        surge_ff = desired_speed / max(cfg.max_linear_vel, 1e-6) * 0.55
        surge_cmd = float(np.clip(surge_ff + surge_fb, -1.0, 1.0))

        # Reactive close-range safety reflex on forward LiDAR sector
        reflex_active = False
        if persistent_body_pts.shape[0] > 0:
            bx = persistent_body_pts[:, 0]
            by = persistent_body_pts[:, 1]
            ranges = np.hypot(bx, by)
            bearings = np.arctan2(by, bx)
            in_cone = (bx > 0.0) & (np.abs(bearings) <= cfg.reflex_fov_rad) & (ranges < cfg.reflex_distance_m)
            if np.any(in_cone):
                reflex_active = True
                cone_idx = np.flatnonzero(in_cone)
                nearest_i = cone_idx[int(np.argmin(ranges[cone_idx]))]
                obs_y = float(by[nearest_i])
                obs_dist = float(ranges[nearest_i])
                # Steer away from nearest obstacle (obs on port/+y -> turn starboard/-yaw)
                steer_dir = -1.0 if obs_y >= 0.0 else 1.0
                urgency = float(np.clip((cfg.reflex_distance_m - obs_dist) / cfg.reflex_distance_m, 0.35, 1.0))
                yaw_cmd = float(np.clip(steer_dir * max(0.6, urgency), -1.0, 1.0))
                surge_cmd = min(surge_cmd, 0.25 * (1.0 - 0.5 * urgency))

        return surge_cmd, yaw_cmd, target_world, reflex_active

    @staticmethod
    def _densify_path(
        path: Sequence[tuple[float, float]],
        max_spacing_m: float = 1.0,
    ) -> list[tuple[float, float]]:
        """Subdivide sparse smoothed A* segments so DWA lookahead tracks corridors cleanly."""
        if len(path) <= 1:
            return list(path)
        dense: list[tuple[float, float]] = [path[0]]
        for i in range(len(path) - 1):
            x0, y0 = path[i]
            x1, y1 = path[i + 1]
            seg_len = math.hypot(x1 - x0, y1 - y0)
            steps = max(1, int(math.ceil(seg_len / max_spacing_m)))
            for s in range(1, steps + 1):
                t = s / steps
                dense.append((x0 + t * (x1 - x0), y0 + t * (y1 - y0)))
        return dense

    def _path_is_blocked(self, path: Sequence[tuple[float, float]]) -> bool:
        """Return True if any waypoint on ``path`` now lies in a lethal/inscribed cell."""
        for px, py in path:
            if self.costmap.get_cost_world(px, py) >= INSCRIBED_INFLATED_OBSTACLE:
                return True
        return False

    def _distance_to_path(self, x: float, y: float, path: Sequence[tuple[float, float]]) -> float:
        """Return Euclidean distance from ``(x, y)`` to the nearest waypoint on ``path``."""
        if not path:
            return math.inf
        return min(math.hypot(px - x, py - y) for px, py in path)

    def _compute_costmap_astar_control(
        self,
        state: USVState,
        pose: tuple[float, float, float],
        dt: float,
    ) -> tuple[float, float, tuple[float, float] | None]:
        """Parkur 2: Warm Costmap2D + EnhancedAStarPlanner + DWA local planner."""
        cfg = self.config
        est_x, est_y, est_yaw = pose
        if self._goal is None:
            return 0.0, 0.0, None

        self._steps_since_replan += 1
        path_blocked = bool(self._active_path) and self._path_is_blocked(self._active_path)
        off_path = (
            bool(self._active_path)
            and self._steps_since_replan >= cfg.replan_interval_steps
            and self._distance_to_path(est_x, est_y, self._active_path) > 2.5
        )
        need_replan = (not self._active_path) or path_blocked or off_path

        if need_replan:
            plan = self.astar_planner.plan((est_x, est_y), self._goal)
            if plan.success and plan.path:
                self._active_path = self._densify_path(plan.path, max_spacing_m=1.0)
            elif not self._active_path:
                # Fallback direct corridor so DWA can still maneuver locally
                self._active_path = self._densify_path([(est_x, est_y), self._goal], max_spacing_m=1.0)
            self._steps_since_replan = 0

        robot_state = RobotState(
            x=est_x,
            y=est_y,
            yaw=est_yaw,
            linear_vel=state.surge_vel,
            angular_vel=state.yaw_rate,
        )
        vel_cmd = self.local_planner.compute_velocity(
            robot_state, self._active_path, self.costmap
        )

        # Convert (linear_vel, angular_vel) to normalized (surge, yaw) for T200ThrusterMixer
        surge_fb = self.surge_pid.update(vel_cmd.linear_vel, state.surge_vel, dt)
        surge_ff = (vel_cmd.linear_vel / max(cfg.max_linear_vel, 1e-6)) * 0.55
        surge_cmd = float(np.clip(surge_ff + surge_fb, -1.0, 1.0))

        yaw_ff = vel_cmd.angular_vel / max(cfg.max_angular_vel, 1e-6) * 0.65
        yaw_fb = 0.45 * (vel_cmd.angular_vel - state.yaw_rate)
        yaw_cmd = float(np.clip(yaw_ff + yaw_fb, -1.0, 1.0))

        return surge_cmd, yaw_cmd, self._goal

    def _compute_precision_docking_control(
        self,
        state: USVState,
        pose: tuple[float, float, float],
        dt: float,
    ) -> tuple[float, float, tuple[float, float] | None, bool]:
        """Parkur 3: Two-stage low-speed precision docking with heading alignment & smooth stop."""
        cfg = self.config
        est_x, est_y, est_yaw = pose

        if self._dock_target is not None:
            dock_x, dock_y = self._dock_target.position
            dock_yaw = self._dock_target.dock_heading_rad
            approach_dist = self._dock_target.approach_distance_m
            approach_speed = min(self._dock_target.approach_speed_mps, cfg.docking_approach_speed_mps)
            final_speed = min(self._dock_target.docking_speed_mps, cfg.docking_final_speed_mps)
            tol_m = max(self._dock_target.acceptance_radius_m, cfg.docking_tolerance_m)
        elif self._goal is not None:
            dock_x, dock_y = self._goal
            dock_yaw = 0.0
            approach_dist = 4.0
            approach_speed = cfg.docking_approach_speed_mps
            final_speed = cfg.docking_final_speed_mps
            tol_m = cfg.docking_tolerance_m
        else:
            return 0.0, 0.0, None, False

        dist_to_dock = math.hypot(dock_x - est_x, dock_y - est_y)
        dock_heading_err = wrap_angle(dock_yaw - est_yaw)

        # Check docking completion
        if dist_to_dock <= tol_m:
            if abs(dock_heading_err) > cfg.docking_heading_tolerance_rad:
                # Fine heading alignment in place
                yaw_cmd = float(np.clip(self.heading_pid.update(dock_yaw, est_yaw, dt), -0.45, 0.45))
                surge_cmd = float(np.clip(-0.4 * state.surge_vel, -0.25, 0.25))
                return surge_cmd, yaw_cmd, (dock_x, dock_y), False

            # Smooth stop inside the dock bay
            if abs(state.surge_vel) > cfg.docking_stop_speed_mps:
                surge_cmd = float(np.clip(-0.6 * state.surge_vel, -0.35, 0.35))
                return surge_cmd, 0.0, (dock_x, dock_y), False
            return 0.0, 0.0, (dock_x, dock_y), True

        # Stage 1: Approach staging point behind the dock along dock_heading_rad
        staging_x = dock_x - approach_dist * math.cos(dock_yaw)
        staging_y = dock_y - approach_dist * math.sin(dock_yaw)
        dist_to_staging = math.hypot(staging_x - est_x, staging_y - est_y)

        # Projection along dock axis (negative when still behind the dock)
        along_dock = (est_x - dock_x) * math.cos(dock_yaw) + (est_y - dock_y) * math.sin(dock_yaw)
        if dist_to_staging <= 1.2 or along_dock >= -approach_dist * 0.85:
            self._dock_staging_reached = True

        if not self._dock_staging_reached:
            target = (staging_x, staging_y)
            desired_yaw = math.atan2(staging_y - est_y, staging_x - est_x)
            heading_err = wrap_angle(desired_yaw - est_yaw)
            desired_speed = approach_speed * max(0.3, math.cos(heading_err))
        else:
            target = (dock_x, dock_y)
            bearing_to_dock = math.atan2(dock_y - est_y, dock_x - est_x)
            # Blend bearing toward dock_yaw as we get very close
            blend = float(np.clip(1.0 - dist_to_dock / max(approach_dist, 1.0), 0.0, 0.65))
            desired_yaw = wrap_angle(bearing_to_dock + blend * wrap_angle(dock_yaw - bearing_to_dock))
            heading_err = wrap_angle(desired_yaw - est_yaw)
            # Smooth linear deceleration profile toward dock
            desired_speed = float(np.clip(dist_to_dock * 0.22, 0.14, final_speed)) * max(
                0.25, math.cos(heading_err)
            )

        yaw_cmd = float(np.clip(self.heading_pid.update(desired_yaw, est_yaw, dt), -0.65, 0.65))
        surge_fb = self.surge_pid.update(desired_speed, state.surge_vel, dt)
        surge_ff = (desired_speed / max(cfg.max_linear_vel, 1e-6)) * 0.5
        surge_cmd = float(np.clip(surge_ff + surge_fb, -0.5, 0.65))
        return surge_cmd, yaw_cmd, target, False

    # ------------------------------------------------------------------
    # Main closed-loop control tick
    # ------------------------------------------------------------------

    def step(
        self,
        state: USVState,
        lidar_scan: LidarScan | None,
        buoy_detections: Sequence[BuoyDetection] | None,
        dt: float,
        manual_e_stop: bool = False,
    ) -> ControlTickResult:
        """Execute one closed-loop perception, planning, and control tick.

        Args:
            state: Current ``USVState`` telemetry.
            lidar_scan: Latest 2D polar ``LidarScan`` in vessel body frame (or ``None``).
            buoy_detections: Sequence of ``BuoyDetection`` observations (or ``None``).
            dt: Control timestep in seconds (must be > 0).
            manual_e_stop: Optional operator emergency stop trigger.

        Returns:
            ``ControlTickResult`` with PWM commands, active mode, target, path,
            warm costmap cell count, and watchdog health status.
        """
        if dt <= 0.0 or not math.isfinite(dt):
            raise ValueError(f"dt must be a positive finite number, got {dt}.")

        self._sim_time += dt

        # 1. Localization via 5-state MarineEKF
        pose = self._update_ekf(state, dt)
        est_x, est_y, est_yaw = pose

        # 2. Perception filtering (SOR + Temporal Persistence) & background warm costmap update
        persistent_body, _persistent_world, min_lidar_range = (
            self._process_lidar_and_warm_costmap(lidar_scan, pose)
        )

        # 3. SafetyWatchdog evaluation
        snapshot = TelemetrySnapshot(
            timestamp=self._sim_time,
            position=(est_x, est_y),
            heading_rad=est_yaw,
            velocity_mps=state.surge_vel,
            battery_voltage_v=state.battery_v,
            last_heartbeat_s=self._sim_time,
            min_obstacle_distance_m=min_lidar_range,
            manual_e_stop=manual_e_stop,
        )
        wd_status = self.watchdog.evaluate(snapshot)
        if (
            wd_status.recommended_state == MissionState.EMERGENCY_STOP
            or self._mode == AutonomyMode.EMERGENCY_STOP
        ):
            self._mode = AutonomyMode.EMERGENCY_STOP
            self.thruster_mixer.reset()
            neutral = self.thruster_mixer.config.pwm_neutral
            return ControlTickResult(
                mode=AutonomyMode.EMERGENCY_STOP,
                left_pwm=neutral,
                right_pwm=neutral,
                target_point=None,
                active_path=[],
                warm_costmap_cells=self._warm_costmap_cells,
                watchdog_ok=False,
                estimated_pose=pose,
                min_lidar_range_m=min_lidar_range,
                reflex_active=False,
                watchdog_violations=wd_status.violations,
                docked=False,
            )

        # 4. Mode-specific guidance & control
        target_point: tuple[float, float] | None = None
        reflex_active = False
        docked = False

        if self._mode == AutonomyMode.GEOMETRIC_GATE:
            surge_cmd, yaw_cmd, target_point, reflex_active = (
                self._compute_geometric_gate_control(
                    state, pose, buoy_detections, persistent_body, dt
                )
            )
        elif self._mode == AutonomyMode.COSTMAP_ASTAR:
            surge_cmd, yaw_cmd, target_point = self._compute_costmap_astar_control(
                state, pose, dt
            )
        elif self._mode == AutonomyMode.PRECISION_DOCKING:
            surge_cmd, yaw_cmd, target_point, docked = (
                self._compute_precision_docking_control(state, pose, dt)
            )
        else:
            surge_cmd, yaw_cmd = 0.0, 0.0

        # 5. Differential-drive PWM mixing with slew-rate & battery voltage compensation
        left_pwm, right_pwm = self.thruster_mixer.mix(
            surge=surge_cmd,
            yaw=yaw_cmd,
            dt=dt,
            battery_voltage=state.battery_v,
        )

        return ControlTickResult(
            mode=self._mode,
            left_pwm=left_pwm,
            right_pwm=right_pwm,
            target_point=target_point,
            active_path=list(self._active_path),
            warm_costmap_cells=self._warm_costmap_cells,
            watchdog_ok=wd_status.healthy,
            estimated_pose=pose,
            min_lidar_range_m=min_lidar_range,
            reflex_active=reflex_active,
            watchdog_violations=wd_status.violations,
            docked=docked,
        )
