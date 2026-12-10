# Go1 ros2_control hardware path

This package adds a low-level Go1 `SystemInterface` backed by the vendored Unitree Legged SDK 3.8. It exports the 12 joints in Unitree motor order (`FR`, `FL`, `RR`, `RL`) with effort command and position/velocity/effort state interfaces. The existing `unitree_guide/Go1JointController` can therefore use the same interfaces as in Gazebo.

The default launch does not activate the hardware component or send packets. To inspect feedback, activate the hardware with `allow_actuation:=false`; the plugin listens for low-level state and publishes `/joint_states` and `/trunk_imu` without sending motor commands. If no low-level state arrives, this does not prove the link works; do not enable actuation as a communication test. The SDK target is the wired low-level endpoint. This code has not been validated on a physical robot.

Build this package together with `go1_description`, `go1_gazebo`, and `unitree_guide` in a ROS 2 workspace. A read-only feedback check can be launched with:

```bash
ros2 launch go1_hardware go1_hardware.launch.py \
  robot_ip:=192.168.123.10 allow_actuation:=false \
  activate_hardware:=true start_effort_controller:=false
```

Do not run `go1_gazebo gazeboSim.launch.py` at the same time: it starts another controller manager and publishes competing simulated joint/IMU topics.

The effort controller listens on `/go1_effort_controller/commands` for `std_msgs/msg/Float64MultiArray` with 12 groups of `[q, dq, Kp, Kd, tau]` in Unitree motor order, as implemented by `Go1JointController`. Enabling actuation can change motor behavior; zero torque is not a safe support strategy for a standing robot. Validate control mode, feedback, gains, and startup/arming behavior before enabling it on hardware.

This is a joint-level low-level interface, not the separate `unitree_ros` high-level velocity driver. The `unitree_ros` package should not be run simultaneously because it uses the same robot communication path at high level.

## Startup interlocks

The plugin uses the SDK validated receive counter rather than interpreting the
return status as a byte count. Unknown joint state is NaN until real feedback
arrives. Motor transmission requires allow_actuation, fresh validated feedback,
and finite commands from the effort controller. Normal effort packets also
pass through the SDK's PowerProtect check. The hardware controller marks
missing or expired commands as NaN. Gazebo uses zero effort in those cases.
No bootstrap motor packets are sent to obtain feedback. If the firmware requires
an outbound handshake before publishing state, read-only startup will wait;
that handshake must be verified before adding it.

Loss of feedback or valid commands after transmission starts latches a fault.
The plugin ignores controller efforts and attempts to send damping commands
while it stays active. Damping does not hold a stand. An SDK PowerProtect
rejection or send failure returns an error to the controller manager.
The allow_actuation launch option grants permission to transmit once the
startup interlocks pass.

junior_ctrl selects real gains with platform:=real and defaults to wall time
for that platform. It supports selecting walk, trot, canter, or gallop at
startup. The keyboard gait sequence is simulation-only. Physical stability,
gain tuning, and control handover still need validation.
Use only one SDK client: this hardware plugin and unitree_ros2_to_real are
alternative transports and must not run together against the robot.

## WSL DDS troubleshooting

If controller_manager waits for robot_description, the failure is local ROS DDS
communication before hardware initialization. An optional local_ros:=true
launch setting forces loopback Fast DDS for all nodes launched here. It remains
off by default because the two-process local delivery check did not pass in the
current environment; it is a diagnostic option, not a verified fix. This option
also requires separate junior_ctrl/RViz terminals to use the same RMW and XML
profile (config/local_dds.xml), domain ID, and discovery settings.
Do not enable actuation to troubleshoot robot_description delivery.
