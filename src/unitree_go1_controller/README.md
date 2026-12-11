# Direct Go1 ROS 2 hardware controller

This package ports the direct Unitree SDK controller from `~/go1_ros2_jazzy_ws`.
It owns the low-level UDP socket and runs the FSM and SDK send/receive cycle in
one 500 Hz loop. It bypasses `go1_hardware` and `controller_manager`; do not run
both hardware paths at the same time.

Build and launch from the `phase2_group2` workspace:

```bash
cd ~/phase2_group2
source /opt/ros/jazzy/setup.bash
source /tmp/go1_native_v2_build/install/setup.bash
source src/go1_hardware/scripts/ros_environment.bash
ros2 launch unitree_go1_controller go1_controller.launch.py gait:=walk
```

The controller starts in passive damping. On the Go1 wireless remote, L2+A
requests fixed stand, START starts the selected gait, and L2+B returns to
passive. The low-level SDK endpoint is configured in `src/interface/IOSDK.cpp`.

This is the direct SDK path and has no 12 Nm software cap. On stale feedback it
falls back to passive damping and requires a fresh remote stand request after
feedback returns.
