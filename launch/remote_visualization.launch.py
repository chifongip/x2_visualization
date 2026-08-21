from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    package_path = Path(get_package_share_directory("x2_visualization"))
    moveit_config = MoveItConfigsBuilder(
        "x2_ultra", package_name="agibot_x2_moveit_config"
    ).to_moveit_configs()

    pcd_file = LaunchConfiguration("pcd_file")
    static_map_topic = LaunchConfiguration("static_map_topic")
    static_map_frame = LaunchConfiguration("static_map_frame")
    static_map_min_z = LaunchConfiguration("static_map_min_z")
    static_map_max_z = LaunchConfiguration("static_map_max_z")
    map_z_offset = LaunchConfiguration("map_z_offset")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "pcd_file",
                default_value="/home/ubuntu/x2_ws/2026-08-18-Lab_voxel_0_05m.pcd",
                description="Local static PCD map rendered by RViz.",
            ),
            DeclareLaunchArgument(
                "static_map_topic",
                default_value="/viz/static_map",
                description="Local RViz topic used for the static PCD map.",
            ),
            DeclareLaunchArgument(
                "static_map_frame",
                default_value="map",
                description="TF frame assigned to the local static PCD map.",
            ),
            DeclareLaunchArgument(
                "static_map_min_z",
                default_value="-1000.0",
                description="Minimum map-frame Z retained in the local static PCD map.",
            ),
            DeclareLaunchArgument(
                "static_map_max_z",
                default_value="2.0",
                description="Maximum map-frame Z retained in the local static PCD map.",
            ),
            DeclareLaunchArgument(
                "map_z_offset",
                default_value="-0.75",
                description=(
                    "Meters added to the rendered navigation map and costmap Z origins."
                ),
            ),
            Node(
                package="x2_visualization",
                executable="static_pcd_publisher",
                name="static_pcd_publisher",
                output="screen",
                parameters=[
                    {
                        "pcd_file": pcd_file,
                        "topic": static_map_topic,
                        "frame_id": static_map_frame,
                        "min_z": ParameterValue(static_map_min_z, value_type=float),
                        "max_z": ParameterValue(static_map_max_z, value_type=float),
                    }
                ],
            ),
            Node(
                package="x2_visualization",
                executable="occupancy_grid_z_offset",
                name="navigation_map_z_offset",
                output="screen",
                parameters=[
                    {
                        "input_topic": "/map",
                        "output_topic": "/viz/map",
                        "source_transient_local": True,
                        "z_offset": ParameterValue(map_z_offset, value_type=float),
                    }
                ],
            ),
            Node(
                package="x2_visualization",
                executable="occupancy_grid_z_offset",
                name="global_costmap_z_offset",
                output="screen",
                parameters=[
                    {
                        "input_topic": "/global_costmap/costmap",
                        "output_topic": "/viz/global_costmap",
                        "source_transient_local": False,
                        "z_offset": ParameterValue(map_z_offset, value_type=float),
                    }
                ],
            ),
            Node(
                package="x2_visualization",
                executable="occupancy_grid_z_offset",
                name="local_costmap_z_offset",
                output="screen",
                parameters=[
                    {
                        "input_topic": "/local_costmap/costmap",
                        "output_topic": "/viz/local_costmap",
                        "source_transient_local": False,
                        "z_offset": ParameterValue(map_z_offset, value_type=float),
                    }
                ],
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                name="remote_rviz",
                output="screen",
                arguments=[
                    "-d",
                    str(package_path / "rviz" / "remote_visualization.rviz"),
                ],
                parameters=[
                    moveit_config.robot_description,
                    moveit_config.robot_description_semantic,
                    moveit_config.robot_description_kinematics,
                    moveit_config.joint_limits,
                ],
            ),
        ]
    )
