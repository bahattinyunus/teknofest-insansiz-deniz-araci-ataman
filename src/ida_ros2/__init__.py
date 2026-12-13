"""ROS2 Humble node wrappers for the SUNGUR-D Autonomous USV stack.

Every node module in this package provides a clean ``ROS2_AVAILABLE`` guard so
that the autonomy stack runs natively under ROS2 Humble (Ubuntu 22.04 / Jetson
Orin Nano) while remaining safely importable and unit-testable in pure Python
environments without ``rclpy`` installed.
"""

from __future__ import annotations

from .control_node import ROS2_AVAILABLE, SungurControlNode
from .navigation_node import SungurNavigationNode
from .perception_node import SungurPerceptionNode

__all__ = [
    "ROS2_AVAILABLE",
    "SungurControlNode",
    "SungurNavigationNode",
    "SungurPerceptionNode",
]
