# Go1 gait scaling in Gazebo

The `go1-gait-scaling` branch adds a keyboard-controlled gait sequence for the Unitree Go1 in Gazebo Harmonic. It incorporates hardware and launch fixes from `main` through `b7020a1` and keeps the original simulation gait timing.

| Gait | Forward speed target (m/s) |
| --- | ---: |
| Walk | 0.24 |
| Trot | 0.50 |
| Canter | 0.62 |
| Transverse gallop | 1.00 |

The sequence uses estimated forward speed and compatible foot support before switching gaits. It also limits acceleration and preserves the commanded position and velocity of feet already in swing during a handoff. This sequence mode is for simulation.

## Build on Ubuntu 24.04

Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) and enable its APT repository first. These commands also work in Ubuntu 24.04 under WSL2 with a working Gazebo GUI.

```bash
sudo apt update &&
sudo apt install git git-lfs libeigen3-dev ros-dev-tools \
  ros-jazzy-ros-base ros-jazzy-rviz2 ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control ros-jazzy-controller-interface \
  ros-jazzy-realtime-tools ros-jazzy-joint-state-broadcaster \
  ros-jazzy-robot-state-publisher ros-jazzy-tf2-ros
```

```bash
GIT_LFS_SKIP_SMUDGE=1 git clone --single-branch --branch go1-gait-scaling \
  https://github.com/obaileyucf/phase2_group2.git "$HOME/go1_gait_scaling" &&
cd "$HOME/go1_gait_scaling" &&
git lfs pull &&
source /opt/ros/jazzy/setup.bash &&
colcon build --base-paths src/go1_description src/unitree_guide src/go1_gazebo \
  --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Run the simulation

Use a fresh terminal for Gazebo. The launch starts Gazebo without RViz.

```bash
source "$HOME/go1_gait_scaling/install/setup.bash" &&
ros2 launch go1_gazebo gazeboSim.launch.py \
  go1_description:="$HOME/go1_gait_scaling/src/go1_description"
```

Once the robot spawns and the controllers start, open a second terminal.

```bash
source "$HOME/go1_gait_scaling/install/setup.bash" &&
ros2 run go1_gazebo junior_ctrl --ros-args -p gait:=sequence
```

Keep keyboard focus on the controller terminal.

| Key | Action |
| --- | --- |
| `2` | Stand from passive mode. Wait for the Go1 to settle. |
| `4` | Arm the sequence. |
| `W` | Start walking or request the next gait. Wait for `Shifted to ...` before requesting another shift. |
| Space while moving | Brake through the slower gaits and return to standing. |
| `W` after `Standing` | Start walking again. |
| Space after `Standing` | Enter passive damping. Use `2` and `4` to rearm. |

Use separate taps. If a shift is pending, the controller logs its measured speed and the entry threshold.

### Review the footfalls in slow motion

While Gazebo is running, use a spare terminal to set half speed with a 1 ms physics step.

```bash
source /opt/ros/jazzy/setup.bash &&
gz service -s /world/empty/set_physics \
  --reqtype gz.msgs.Physics --reptype gz.msgs.Boolean \
  --timeout 3000 \
  --req 'max_step_size: 0.001, real_time_factor: 0.5'
```

Use `1.0` for normal speed. This setting applies to the current Gazebo session.
