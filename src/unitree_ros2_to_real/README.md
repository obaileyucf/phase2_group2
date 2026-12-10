# Unitree Go1 ROS 2 bridge

This package provides SDK UDP bridge and example nodes for the Go1. It uses the
`ros2_unitree_legged_msgs` package, now installed as a sibling package so
`colcon` discovers it, and Unitree Legged SDK 3.8.0 from
`../unitree_guide/library/unitree_legged_sdk-3.8.0` in this workspace.

The package is written against ROS 2 APIs and is configured to build with the
workspace's ROS 2 Jazzy installation. The original upstream README recommends
ROS 2 Eloquent and SDK 3.5.1; this Jazzy configuration is a local port and has
not been validated against physical Go1 hardware.

From the workspace root, build the message package and bridge with:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to unitree_legged_real
source install/setup.bash
```

To use a different Unitree SDK 3.8.0 location, pass its directory as
`-DUNITREE_SDK_DIR=/path/to/unitree_legged_sdk-3.8.0` to colcon's CMake
configuration, for example with `--cmake-args`.

The bridge exposes raw high-level and low-level Unitree messages. It is not a
`ros2_control` hardware interface and does not adapt `junior_ctrl`'s effort
commands. Low-level commands can affect the robot; do not test them on a
standing or unsupported robot. Validate the Go1 firmware, network route, and
control-mode procedure before any physical operation.
