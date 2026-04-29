# PharmaBot Hospital — ROS 2 Humble Setup Guide
# Ubuntu 22.04 + Gazebo Fortress + Nav2 Humble
# =================================================

## 1. Install ROS 2 Humble (if not already done)

```bash
# Add ROS 2 apt repo
sudo apt install software-properties-common curl -y
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
sudo apt update
sudo apt install ros-humble-desktop -y
```

## 2. Install Gazebo Fortress + ROS bridge

```bash
# Gazebo Fortress (the version that ships with Humble)
sudo apt install ignition-fortress -y

# ROS 2 <-> Gazebo bridge packages
sudo apt install \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  ros-humble-ros-gz-interfaces \
  -y
```

> **Note on package names:** On some Humble mirrors the packages are named
> `ros-humble-ros-ign-gazebo`, `ros-humble-ros-ign-bridge`, etc. (legacy
> "ign" naming). The launch file handles both automatically.

## 3. Install TurtleBot3 packages

```bash
sudo apt install \
  ros-humble-turtlebot3 \
  ros-humble-turtlebot3-simulations \
  ros-humble-turtlebot3-description \
  -y
```

## 4. Install Nav2

```bash
sudo apt install \
  ros-humble-nav2-bringup \
  ros-humble-nav2-msgs \
  ros-humble-navigation2 \
  -y
```

## 5. Install RViz2 + Nav2 plugin

```bash
sudo apt install \
  ros-humble-rviz2 \
  ros-humble-nav2-rviz-plugins \
  -y
```

## 6. Create your workspace and copy the package

```bash
mkdir -p ~/pharmabot_ws/src
cd ~/pharmabot_ws/src

# Copy the provided package folder here so you have:
#   ~/pharmabot_ws/src/pharmabot_system/
#     ├── package.xml
#     ├── CMakeLists.txt
#     ├── worlds/hospital_realistic.world
#     ├── maps/hospital_realistic.yaml
#     ├── maps/hospital_realistic.pgm
#     ├── config/nav2_params.yaml
#     └── launch/pharmabot_hospital_realistic.launch.py
```

## 7. Build

```bash
cd ~/pharmabot_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select pharmabot_system
source install/setup.bash
```

## 8. Run

```bash
# Required env vars
export TURTLEBOT3_MODEL=burger
source ~/pharmabot_ws/install/setup.bash

ros2 launch pharmabot_system pharmabot_hospital_realistic.launch.py
```

Optional overrides:
```bash
ros2 launch pharmabot_system pharmabot_hospital_realistic.launch.py \
  use_rviz:=true \
  world:=/abs/path/to/custom.world \
  map:=/abs/path/to/custom.yaml
```

## 9. Send Nav2 goals (in a second terminal)

```bash
source ~/pharmabot_ws/install/setup.bash

# Example: send robot to Room N1
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, \
    pose: {position: {x: 10.5, y: 6.5, z: 0.0}, \
           orientation: {x: 0.0, y: 0.0, z: -0.707, w: 0.707}}}}"

# Send robot back to Pharmacy
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: 'map'}, \
    pose: {position: {x: -12.0, y: 4.0, z: 0.0}, \
           orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}"
```

Delivery goal coordinates (map frame):
| Location   |   X   |   Y   |  Yaw (rad) |
|------------|------:|------:|-----------:|
| Pharmacy   | -12.0 |  4.0  |    0.0     |
| Room N1    |  10.5 |  6.5  |   -1.5708  |
| Room N2    |  15.5 |  6.5  |   -1.5708  |
| Room N3    |  20.5 |  6.5  |   -1.5708  |
| Room S1    |  10.5 | -6.5  |    1.5708  |
| Room S2    |  15.5 | -6.5  |    1.5708  |

## 10. Troubleshooting

### "Package ros_gz_sim not found"
```bash
# Try the legacy ign name
sudo apt install ros-humble-ros-ign-gazebo ros-humble-ros-ign-bridge -y
# Then edit the launch file: change "ros_gz_sim" → "ros_ign_gazebo"
#                              change "ros_gz_bridge" → "ros_ign_bridge"
```

### Robot not visible in Gazebo
- Wait 10+ seconds after launch; the world has many elements to load.
- Check: `ros2 topic echo /robot_description | head -5` — must not be empty.

### Laser scan not visible in RViz
```bash
ros2 topic list | grep scan     # should show /scan
ros2 topic hz /scan             # should be ~10 Hz in sim
```
If empty: the bridge may use `/scan_raw` instead of `/scan`. Check with:
```bash
ros2 topic list | grep -i scan
```
Then add the correct topic to the bridge arguments.

### Nav2 "waiting for costmap" / no plan found
- AMCL needs the initial pose. The params set it automatically to pharmacy
  coordinates. If it drifts, publish manually:
```bash
ros2 topic pub -1 /initialpose geometry_msgs/msg/PoseWithCovarianceStamped \
  "{header: {frame_id: 'map'}, \
    pose: {pose: {position: {x: -12.0, y: 4.0, z: 0.0}, \
                  orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}, \
           covariance: [0.25,0,0,0,0,0, 0,0.25,0,0,0,0, \
                        0,0,0,0,0,0, 0,0,0,0,0,0, \
                        0,0,0,0,0,0, 0,0,0,0,0,0.07]}}"
```

### "gz_args" not recognized
Your `ros_gz_sim` launch file uses `ign_args` instead:
Change in launch file:
```python
"gz_args": ["-r -v 1 ", world_file],
# →
"ign_args": ["-r -v 1 ", world_file],
```

### TF tree broken / robot frame missing
```bash
ros2 run tf2_tools view_frames
# If odom→base_link missing: the DiffDrive plugin in the world needs
# the robot's topic prefix. Check turtlebot3_burger.urdf plugin config.
```

## Key differences from the original (non-Humble) version

| Item | Original | Humble-fixed |
|------|----------|--------------|
| World plugins | `gz::sim::systems::*` | `ignition::gazebo::systems::*` |
| Plugin .so names | `gz-sim-*-system` | `libignition-gazebo-*-system.so` |
| Bridge msg namespace | `gz.msgs.*` | `ignition.msgs.*` |
| Spawn delay | 4 s | 5 s (more reliable) |
| Bridge delay | 5 s | 6 s |
| Nav2 delay | 7 s | 9 s |
| RViz delay | 9 s | 11 s |
| PharmaBot delay | 11 s | 13 s |
| Nav2 params | missing `robot_model_type` | `nav2_amcl::DifferentialMotionModel` |
| Nav2 params | missing behavior_server plugins | complete plugin list |
| Initial pose | manual | auto-set in AMCL params |
