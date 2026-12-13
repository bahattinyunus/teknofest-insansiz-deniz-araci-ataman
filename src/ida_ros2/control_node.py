"""ROS2 Humble propulsion & thruster control node for SUNGUR-D USV.

Wraps the pure-Python control algorithms from ``ida_control``:
- ``PIDController`` (longitudinal surge velocity PID)
- ``HeadingPIDController`` (wrapped yaw heading PID)
- ``T200ThrusterMixer`` (differential-drive dual BlueRobotics T200 mixer with
  deadband, slew-rate limiting, and battery voltage compensation)

ROS2 Interfaces (when ``ROS2_AVAILABLE`` is True):
- Subscriptions:
    - ``/cmd_vel`` (``geometry_msgs/msg/Twist``)
    - ``/sungur/odometry`` (``nav_msgs/msg/Odometry``)
    - ``/battery_state`` (``sensor_msgs/msg/BatteryState``)
- Publishers:
    - ``/thrusters/pwm`` (``std_msgs/msg/Float32MultiArray``, ``[left_pwm, right_pwm]``)
"""

from __future__ import annotations

import math
from typing import Any

from ida_control import (
    HeadingPIDController,
    MixerConfig,
    PIDController,
    PIDGains,
    T200ThrusterMixer,
    wrap_angle,
)

try:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node as _RosNode
    from sensor_msgs.msg import BatteryState
    from std_msgs.msg import Float32MultiArray

    ROS2_AVAILABLE = True
except ImportError:  # pragma: no cover - exercised in non-ROS2 test environments
    rclpy = None  # type: ignore[assignment]
    Twist = Any  # type: ignore[assignment,misc]
    Odometry = Any  # type: ignore[assignment,misc]
    BatteryState = Any  # type: ignore[assignment,misc]
    Float32MultiArray = Any  # type: ignore[assignment,misc]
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


class SungurControlNode(_RosNode):
    """ROS2 propulsion control node with decoupled pure-Python PWM computation."""

    def __init__(
        self,
        node_name: str = "sungur_control_node",
        *,
        thrust_gains: PIDGains | None = None,
        yaw_gains: PIDGains | None = None,
        mixer_config: MixerConfig | None = None,
        control_rate_hz: float = 20.0,
        enable_ros: bool = True,
    ) -> None:
        self._ros_enabled = bool(ROS2_AVAILABLE and enable_ros)
        if self._ros_enabled:
            super().__init__(node_name)
        else:
            _RosNode.__init__(self, node_name)

        self.control_rate_hz = float(control_rate_hz)

        # Defaults aligned with config/params.yaml
        self.thrust_pid = PIDController(
            gains=thrust_gains
            or PIDGains(kp=0.80, ki=0.10, kd=0.05, integral_limit=0.50),
            output_min=-1.0,
            output_max=1.0,
        )
        self.heading_pid = HeadingPIDController(
            gains=yaw_gains
            or PIDGains(kp=1.20, ki=0.20, kd=0.10, integral_limit=0.40),
            output_min=-1.0,
            output_max=1.0,
        )
        self.thruster_mixer = T200ThrusterMixer(
            config=mixer_config
            or MixerConfig(
                pwm_min=1100.0,
                pwm_neutral=1500.0,
                pwm_max=1900.0,
                pwm_deadband=30.0,
                nominal_voltage=16.0,
                min_comp_voltage=13.6,
                max_comp_voltage=16.8,
            )
        )

        # Internal state used by ROS2 topic callbacks
        self._target_vel: float = 0.0
        self._target_yaw_rate: float = 0.0
        self._target_yaw: float = 0.0
        self._current_vel: float = 0.0
        self._current_yaw: float = 0.0
        self._battery_voltage: float = self.thruster_mixer.config.nominal_voltage
        self.last_pwm: tuple[float, float] = self.thruster_mixer.last_pwm

        if self._ros_enabled:
            self._init_ros_interfaces()

    def _init_ros_interfaces(self) -> None:  # pragma: no cover - requires ROS2 runtime
        """Create ROS2 subscriptions, PWM publisher, and control timer."""
        self.cmd_vel_sub = self.create_subscription(
            Twist, "/cmd_vel", self._cmd_vel_callback, 10
        )
        self.odom_sub = self.create_subscription(
            Odometry, "/sungur/odometry", self._odom_callback, 20
        )
        self.battery_sub = self.create_subscription(
            BatteryState, "/battery_state", self._battery_callback, 10
        )

        self.pwm_pub = self.create_publisher(
            Float32MultiArray, "/thrusters/pwm", 20
        )

        period = 1.0 / max(self.control_rate_hz, 1e-3)
        self.control_timer = self.create_timer(period, self._control_timer_callback)

    # ------------------------------------------------------------------
    # Pure-Python adapter methods (usable with or without ROS2)
    # ------------------------------------------------------------------

    def reset(self) -> None:
        """Reset thrust PID, heading PID, and thruster mixer slew-rate state."""
        self.thrust_pid.reset()
        self.heading_pid.reset()
        self.thruster_mixer.reset()
        self.last_pwm = self.thruster_mixer.last_pwm

    def compute_thruster_pwm(
        self,
        target_vel: float,
        current_vel: float,
        target_yaw: float,
        current_yaw: float,
        dt: float,
        battery_v: float | None = None,
    ) -> tuple[float, float]:
        """Compute left and right BlueRobotics T200 ESC PWM signals (microseconds).

        Args:
            target_vel: Desired forward surge velocity in m/s.
            current_vel: Measured forward surge velocity in m/s.
            target_yaw: Desired vessel heading in radians.
            current_yaw: Measured vessel heading in radians.
            dt: Control timestep in seconds (must be > 0).
            battery_v: Optional measured battery pack voltage in volts for
                thrust voltage-sag compensation.

        Returns:
            Tuple ``(left_pwm, right_pwm)`` in microseconds within
            ``[pwm_min, pwm_max]``.
        """
        surge_cmd = self.thrust_pid.update(target_vel, current_vel, dt)
        yaw_cmd = self.heading_pid.update(target_yaw, current_yaw, dt)
        left_pwm, right_pwm = self.thruster_mixer.mix(
            surge=surge_cmd,
            yaw=yaw_cmd,
            dt=dt,
            battery_voltage=battery_v,
        )
        self.last_pwm = (left_pwm, right_pwm)
        return self.last_pwm

    # ------------------------------------------------------------------
    # ROS2 callbacks
    # ------------------------------------------------------------------

    def _cmd_vel_callback(self, msg: Twist) -> None:  # pragma: no cover
        self._target_vel = float(msg.linear.x)
        self._target_yaw_rate = float(msg.angular.z)

    def _odom_callback(self, msg: Odometry) -> None:  # pragma: no cover
        q = msg.pose.pose.orientation
        self._current_yaw = _quat_to_yaw(q.x, q.y, q.z, q.w)
        self._current_vel = float(msg.twist.twist.linear.x)

    def _battery_callback(self, msg: BatteryState) -> None:  # pragma: no cover
        if msg.voltage > 0.0 and math.isfinite(msg.voltage):
            self._battery_voltage = float(msg.voltage)

    def _control_timer_callback(self) -> None:  # pragma: no cover
        dt = 1.0 / max(self.control_rate_hz, 1e-3)
        self._target_yaw = wrap_angle(
            self._current_yaw + self._target_yaw_rate * dt
        )
        left_pwm, right_pwm = self.compute_thruster_pwm(
            target_vel=self._target_vel,
            current_vel=self._current_vel,
            target_yaw=self._target_yaw,
            current_yaw=self._current_yaw,
            dt=dt,
            battery_v=self._battery_voltage,
        )
        out = Float32MultiArray()
        out.data = [float(left_pwm), float(right_pwm)]
        self.pwm_pub.publish(out)


def main(args: list[str] | None = None) -> None:  # pragma: no cover
    """ROS2 entry point for ``SungurControlNode``."""
    if not ROS2_AVAILABLE:
        raise RuntimeError(
            "ROS2 (rclpy) is not installed in this Python environment."
        )
    rclpy.init(args=args)
    node = SungurControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":  # pragma: no cover
    main()
