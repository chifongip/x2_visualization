# X2 Visualization

This package runs a workstation-only RViz session for an X2 robot. It loads a
static PCD map from the workstation filesystem and receives robot TF, joint
state, localization, Nav2, MoveIt, and the filtered `/scan_nav/cloud` topic
through DDS.

It does not start a state publisher, controller manager, MoveIt server, FAST-LIO,
localization, or Nav2. Do not add the raw LiDAR or `/cloud_registered_1` topics
to this RViz profile; process and bound high-bandwidth clouds on the robot.

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/x2_ws/install/setup.bash
ros2 launch x2_visualization remote_visualization.launch.py
```

Override the local PCD path when the workspace is installed elsewhere:

```bash
ros2 launch x2_visualization remote_visualization.launch.py \
  pcd_file:=/absolute/path/to/2026-08-18-Lab_voxel_0_05m.pcd
```

Remove ceiling points from the local static PCD by setting its map-frame Z
limit. This changes only the workstation rendering, not the original PCD or
any robot topic:

```bash
ros2 launch x2_visualization remote_visualization.launch.py \
  static_map_max_z:=2.0
```

Use `static_map_min_z` as needed to crop the floor or low outliers. Both bounds
default to `-1000.0` and `1000.0`, which preserves the complete map.

Lower or raise the rendered 2D navigation map and costmaps without changing
the robot's Nav2 data:

```bash
ros2 launch x2_visualization remote_visualization.launch.py map_z_offset:=-0.75
```

`map_z_offset` is in meters and defaults to `0.0`. The visualization relays
publish `/viz/map`, `/viz/global_costmap`, and `/viz/local_costmap`; the robot's
`/map` and costmap topics remain unchanged.

The RViz `2D Pose Estimate` and `2D Goal Pose` tools publish to `/initialpose`
and `/goal_pose`. The live robot `bt_navigator` subscribes to `/goal_pose`.
MoveIt controls connect to the robot's existing MoveIt services and actions.
When the manipulation table tracker is running, the RViz profile also renders
its stable table collision model from `/table_markers`.
