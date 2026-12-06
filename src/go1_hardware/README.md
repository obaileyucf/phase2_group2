# Go1 ros2_control hardware path

This package adds a low-level Go1 `SystemInterface` backed by the vendored Unitree Legged SDK 3.8. It exports the 12 joints in Unitree motor order (`FR`, `FL`, `RR`, `RL`) with effort command and position/velocity/effort state interfaces. The existing `unitree_guide/Go1JointController` can therefore use the same interfaces as in Gazebo.

The interface is opt-in. The default launch does not activate the hardware component or send packets. Activating it requires `allow_actuation:=true`; it then exchanges low-level packets with the robot and can affect motor behavior. It also publishes the SDK IMU data on `/trunk_imu`, which the existing gait process requires alongside `/joint_states`. Start with the robot safely supported and confirm the correct wired IP. This code has not been validated on a physical robot.

Build this package together with `go1_description`, `go1_gazebo`, and `unitree_guide` in a ROS 2 workspace. Example launch syntax (do not run until the robot is safely secured):

```bash
ros2 launch go1_hardware go1_hardware.launch.py \
  robot_ip:=192.168.123.10 allow_actuation:=true \
  activate_hardware:=true start_effort_controller:=true
```

Then, in another terminal, run the gait controller with simulated time disabled:

```bash
ros2 run go1_gazebo junior_ctrl --ros-args -p gait:=walk -p use_sim_time:=false
```

The gait profile is selected at startup; the keyboard controls shown by the node still start/stop gait motion. Do not run `go1_gazebo gazeboSim.launch.py` at the same time: it starts another controller manager and publishes competing simulated joint/IMU topics.

The controller listens on `/go1_effort_controller/commands` for `std_msgs/msg/Float64MultiArray` with 12 groups of `[q, dq, Kp, Kd, tau]` in Unitree motor order, as implemented by `Go1JointController`. Without fresh commands it requests zero effort. The SDK `PowerProtect` and position/effort limits are applied, but these do not replace physical safety procedures or validation.

This is a joint-level low-level interface, not the separate `unitree_ros` high-level velocity driver. The `unitree_ros` package should not be run simultaneously because it uses the same robot communication path at high level.
