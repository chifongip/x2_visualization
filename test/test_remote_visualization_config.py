from pathlib import Path
import xml.etree.ElementTree as ET

import yaml


PACKAGE_DIR = Path(__file__).parents[1]
LAUNCH_FILE = PACKAGE_DIR / "launch" / "remote_visualization.launch.py"
RVIZ_FILE = PACKAGE_DIR / "rviz" / "remote_visualization.rviz"
PACKAGE_XML = PACKAGE_DIR / "package.xml"
CMAKE_FILE = PACKAGE_DIR / "CMakeLists.txt"
PUBLISHER_SOURCE = PACKAGE_DIR / "src" / "static_pcd_publisher.cpp"
GRID_OFFSET_SOURCE = PACKAGE_DIR / "src" / "occupancy_grid_z_offset.cpp"


def test_remote_visualization_uses_only_local_pcd_and_rviz_nodes():
    launch_source = LAUNCH_FILE.read_text(encoding="utf-8")

    assert 'package="x2_visualization"' in launch_source
    assert 'executable="static_pcd_publisher"' in launch_source
    assert 'executable="occupancy_grid_z_offset"' in launch_source
    assert 'package="rviz2"' in launch_source
    assert 'executable="rviz2"' in launch_source
    for forbidden in (
        "robot_state_publisher",
        "joint_state_publisher",
        "ros2_control",
        "controller_manager",
        "moveit_ros_move_group",
        "nav2_",
        "fast_lio",
        "open3d_loc",
    ):
        assert forbidden not in launch_source


def test_remote_visualization_loads_local_moveit_description():
    launch_source = LAUNCH_FILE.read_text(encoding="utf-8")

    assert "MoveItConfigsBuilder" in launch_source
    assert "agibot_x2_moveit_config" in launch_source
    assert "moveit_config.robot_description" in launch_source
    assert "moveit_config.robot_description_semantic" in launch_source
    assert "moveit_config.robot_description_kinematics" in launch_source
    assert "moveit_config.joint_limits" in launch_source
    assert '"static_map_min_z"' in launch_source
    assert '"static_map_max_z"' in launch_source


def test_rviz_uses_bounded_live_cloud_and_native_interaction_topics():
    configuration = yaml.safe_load(RVIZ_FILE.read_text(encoding="utf-8"))
    displays = configuration["Visualization Manager"]["Displays"]
    displays_by_name = {display["Name"]: display for display in displays}

    static_map = displays_by_name["Static 3D Map"]
    assert static_map["Topic"]["Value"] == "/viz/static_map"
    assert static_map["Topic"]["Durability Policy"] == "Transient Local"
    assert static_map["Topic"]["Reliability Policy"] == "Reliable"

    assert displays_by_name["Navigation Map"]["Topic"]["Value"] == "/viz/map"
    assert (
        displays_by_name["Global Costmap"]["Topic"]["Value"]
        == "/viz/global_costmap"
    )
    assert (
        displays_by_name["Local Costmap"]["Topic"]["Value"]
        == "/viz/local_costmap"
    )
    for display_name in ("Navigation Map", "Global Costmap", "Local Costmap"):
        assert (
            displays_by_name[display_name]["Topic"]["Durability Policy"]
            == "Transient Local"
        )

    navigation_cloud = displays_by_name["Navigation Cloud"]
    assert navigation_cloud["Topic"]["Value"] == "/scan_nav/cloud"
    assert navigation_cloud["Topic"]["Depth"] == 1
    assert navigation_cloud["Topic"]["Reliability Policy"] == "Best Effort"

    motion_planning = displays_by_name["Motion Planning"]
    assert motion_planning["Class"] == "moveit_rviz_plugin/MotionPlanning"
    assert motion_planning["Planning Scene Topic"] == "monitored_planning_scene"

    box_marker = displays_by_name["Box Marker"]
    assert box_marker["Class"] == "rviz_default_plugins/MarkerArray"
    assert box_marker["Namespaces"]["localized_box"] is True
    assert box_marker["Topic"]["Value"] == "/box_markers"
    assert box_marker["Topic"]["Depth"] == 5
    assert box_marker["Topic"]["Durability Policy"] == "Volatile"
    assert box_marker["Topic"]["Reliability Policy"] == "Reliable"

    table_marker = displays_by_name["Table Marker"]
    assert table_marker["Class"] == "rviz_default_plugins/MarkerArray"
    assert table_marker["Namespaces"]["collision_table"] is True
    assert table_marker["Topic"]["Value"] == "/table_markers"
    assert table_marker["Topic"]["Depth"] == 1
    assert table_marker["Topic"]["Durability Policy"] == "Transient Local"
    assert table_marker["Topic"]["Reliability Policy"] == "Reliable"

    tools = configuration["Visualization Manager"]["Tools"]
    topics_by_class = {
        tool["Class"]: tool["Topic"]["Value"] for tool in tools if "Topic" in tool
    }
    assert topics_by_class["rviz_default_plugins/SetInitialPose"] == "/initialpose"
    assert topics_by_class["rviz_default_plugins/SetGoal"] == "/goal_pose"


def test_rviz_does_not_subscribe_to_raw_or_registered_clouds():
    rviz_source = RVIZ_FILE.read_text(encoding="utf-8")
    launch_source = LAUNCH_FILE.read_text(encoding="utf-8")
    raw_cloud = "/aima/hal/sensor/lidar_chest_front/lidar_pointcloud"

    assert raw_cloud not in rviz_source
    assert raw_cloud not in launch_source
    assert "/cloud_registered_1" not in rviz_source
    assert "/cloud_registered_1" not in launch_source


def test_static_pcd_publisher_is_reliable_and_transient_local():
    publisher_source = PUBLISHER_SOURCE.read_text(encoding="utf-8")

    assert "pcl::io::loadPCDFile" in publisher_source
    assert "pcl_conversions::fromPCL" in publisher_source
    assert "pcl::PassThrough<pcl::PCLPointCloud2>" in publisher_source
    assert 'z_filter.setFilterFieldName("z")' in publisher_source
    assert 'declare_parameter<double>("min_z", -1000.0)' in publisher_source
    assert 'declare_parameter<double>("max_z", 1000.0)' in publisher_source
    assert "qos.transient_local().reliable()" in publisher_source
    assert 'declare_parameter<std::string>("frame_id", "map")' in publisher_source


def test_local_grid_relay_applies_only_a_visual_z_offset():
    launch_source = LAUNCH_FILE.read_text(encoding="utf-8")
    relay_source = GRID_OFFSET_SOURCE.read_text(encoding="utf-8")

    assert '"map_z_offset"' in launch_source
    assert '"input_topic": "/map"' in launch_source
    assert '"output_topic": "/viz/map"' in launch_source
    assert '"output_topic": "/viz/global_costmap"' in launch_source
    assert '"output_topic": "/viz/local_costmap"' in launch_source
    assert "output.info.origin.position.z += z_offset_" in relay_source
    assert "output_qos.transient_local().reliable()" in relay_source


def test_package_installs_visualization_resources_and_dependencies():
    package = ET.parse(PACKAGE_XML).getroot()
    dependencies = {
        dependency.text
        for dependency in package.findall("depend") + package.findall("exec_depend")
    }

    assert {
        "agibot_x2_moveit_config",
        "moveit_configs_utils",
        "moveit_ros_visualization",
        "nav_msgs",
        "pcl_conversions",
        "rviz2",
    } <= dependencies

    cmake_source = CMAKE_FILE.read_text(encoding="utf-8")
    assert (
        "install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})"
        in cmake_source
    )
    assert "static_pcd_publisher" in cmake_source
    assert "occupancy_grid_z_offset" in cmake_source
