"""Launch robot_state_publisher, the joint-state bridge and RViz2.

Usage from the repository root (after sourcing ROS 2 and building this package):
    ros2 launch modular_hand_bridge twin.launch.py
    ros2 launch modular_hand_bridge twin.launch.py urdf_file:=/path/to/real.urdf \
        mapping_file:=/path/to/joint_mapping.yaml use_rviz:=true
"""

from __future__ import annotations

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _pick_pair(base: Path) -> tuple[Path, Path, Path]:
    imp_urdf = base / "robot_description" / "imported" / "active.urdf"
    imp_map = base / "imported_joint_mapping.yaml"
    if imp_urdf.is_file() and imp_map.is_file():
        return imp_urdf, imp_map, base / "robot_description" / "config" / "twin.rviz"
    return (
        base / "robot_description" / "urdf" / "modular_hand.urdf",
        base / "joint_mapping.yaml",
        base / "robot_description" / "config" / "twin.rviz",
    )


def _source_paths() -> tuple[Path, Path, Path]:
    here = Path(__file__).resolve()
    # Source tree: digital_twin/ros2_bridge/launch/twin.launch.py
    for base in here.parents:
        if (base / "joint_mapping.yaml").is_file() and (base / "robot_description").is_dir():
            return _pick_pair(base)
    fallback = Path.cwd() / "digital_twin"
    return _pick_pair(fallback)


def _launch_setup(context, *args, **kwargs):
    default_urdf, default_mapping, rviz_config = _source_paths()
    urdf_file = Path(LaunchConfiguration("urdf_file").perform(context) or default_urdf)
    mapping_file = Path(LaunchConfiguration("mapping_file").perform(context) or default_mapping)
    backend_url = LaunchConfiguration("backend_url").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"

    if not urdf_file.is_file():
        raise RuntimeError(f"URDF file not found: {urdf_file}")
    robot_description = urdf_file.read_text(encoding="utf-8")

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}],
    )

    bridge = Node(
        package="modular_hand_bridge",
        executable="joint_state_bridge",
        name="modular_hand_joint_state_bridge",
        output="screen",
        parameters=[
            {
                "backend_url": backend_url,
                "mapping_file": str(mapping_file),
                "use_sim_time": use_sim_time,
            }
        ],
    )

    rviz_arguments = ["-d", str(rviz_config)] if rviz_config.is_file() else []
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=rviz_arguments,
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )
    return [robot_state_publisher, bridge, rviz]


def generate_launch_description() -> LaunchDescription:
    default_urdf, default_mapping, _ = _source_paths()
    return LaunchDescription(
        [
            DeclareLaunchArgument("urdf_file", default_value=str(default_urdf)),
            DeclareLaunchArgument("mapping_file", default_value=str(default_mapping)),
            DeclareLaunchArgument("backend_url", default_value="ws://127.0.0.1:8000/ws/twin"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            OpaqueFunction(function=_launch_setup),
        ]
    )
