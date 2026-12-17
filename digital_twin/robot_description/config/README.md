# robot_description/config

Placeholder kinematic configuration for the digital twin.

- `twin.rviz` is a minimal RViz2 layout for the placeholder URDF. If your RViz2
  version rejects it, start `rviz2` with `use_rviz:=true` and no config, then
  set the fixed frame to `hand_base` and add a RobotModel display.
- `joint_mapping.yaml` lives one level up in `digital_twin/` so both ROS 2 and
  the browser twin use the same mapping.

There are no mechanical dimensions from the supplied CAD image in this folder.
The placeholder dimensions are arbitrary and must not be used to manufacture
parts.
