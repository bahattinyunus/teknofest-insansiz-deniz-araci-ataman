"""ROS2 Humble bringup launch file for the KORFEZ Autonomous USV stack.

Loads central autonomy parameters (``config/params.yaml``) and Nav2 costmap
configuration (``config/nav2_costmap.yaml``), and starts the perception,
navigation, and propulsion control nodes.

Usage:
    ros2 launch korfez_autonomy korfez_bringup.launch.py use_sim_time:=false
"""

from __future__ import annotations

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _default_config_dir() -> Path:
    """Resolve the package config directory (installed share or local source)."""
    try:
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory("korfez_autonomy")) / "config"
    except Exception:
        return Path(__file__).resolve().parent.parent / "config"


def generate_launch_description() -> LaunchDescription:
    """Construct the ROS2 LaunchDescription for KORFEZ autonomy bringup."""
    config_dir = _default_config_dir()
    default_params_file = str(config_dir / "params.yaml")
    default_costmap_file = str(config_dir / "nav2_costmap.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    nav2_costmap_file = LaunchConfiguration("nav2_costmap_file")

    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock (Gazebo / rosbag) if true.",
    )
    declare_params_file = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Path to KORFEZ central system parameters YAML file.",
    )
    declare_costmap_file = DeclareLaunchArgument(
        "nav2_costmap_file",
        default_value=default_costmap_file,
        description="Path to KORFEZ ROS2 Nav2 costmap configuration YAML file.",
    )

    perception_node = Node(
        package="korfez_autonomy",
        executable="perception_node",
        name="korfez_perception_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
        ],
    )

    navigation_node = Node(
        package="korfez_autonomy",
        executable="navigation_node",
        name="korfez_navigation_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            params_file,
            nav2_costmap_file,
            {"use_sim_time": use_sim_time},
        ],
    )

    control_node = Node(
        package="korfez_autonomy",
        executable="control_node",
        name="korfez_control_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            params_file,
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            declare_use_sim_time,
            declare_params_file,
            declare_costmap_file,
            perception_node,
            navigation_node,
            control_node,
        ]
    )
