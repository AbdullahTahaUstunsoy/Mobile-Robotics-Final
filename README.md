# Greenhouse Complex Robot: Mapping, Localization and Navigation

BIMU4101 Introduction to Mobile Robotics, final project. Our midterm greenhouse robot (4-wheel
skid-steer, 2D lidar, IMU, RGB camera, bumper) maps a multi-room greenhouse complex in Gazebo,
localizes itself in the saved map and navigates autonomously between the charging station, the
greenhouse halls and the harvest delivery point.

Scenario and design decisions: [docs/scenario.md](docs/scenario.md) (Turkish).

> **Status: skeleton.** Simulation, world, robot and teleop work. SLAM, localization and Nav2 are
> still to be added to `greenhouse_navigation`.

## Packages

| Package | Contents |
|---|---|
| `greenhouse_description` | Robot URDF/xacro (base, lidar, IMU, camera, bumper, Gazebo plugins) |
| `greenhouse_bringup` | Greenhouse complex world, ros_gz bridge, `sim.launch.py` |
| `greenhouse_navigation` | `mapping.launch.py`, `navigation.launch.py`, parameters, saved map, RViz configs |
| `greenhouse_behavior` | Python nodes: WASD teleop (later: mission, battery, harvest) |

## World

```
 y=7  +-----------+------------------------------+
      | CHARGING  |  GREENHOUSE HALL A (4 rows)  |
      | STATION   |                              |
 y=1  +--door-----+----------------door----------+
      |              MAIN CORRIDOR               |
 y=-1 +--door-----+------door--------------------+
      | DELIVERY  |  GREENHOUSE HALL B (3 rows   |
      | POINT     |   + water tank)              |
 y=-7 +-----------+------------------------------+
      x=0        x=4                           x=16
```
The robot starts at the charging dock (world x=0.9, y=4.0, yaw=0). The world file is generated:
edit `tools/generate_world.py` and run `python3 tools/generate_world.py`, never edit the `.sdf`
by hand.

## Robot interface

All nodes use simulation time (`use_sim_time: true`, `/clock` from Gazebo).

| Topic | Type | Direction | Frame / note |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo → ROS | `lidar_link`, 360°, 360 rays, 0.12–8 m, 10 Hz |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo → ROS | `odom` → `base_footprint`, 30 Hz |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo → ROS | `odom` → `base_footprint` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | robot_state_publisher | `base_footprint` → `base_link` → sensor frames |
| `/imu` | `sensor_msgs/msg/Imu` | Gazebo → ROS | `imu_link`, 30 Hz |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo → ROS | `camera_optical_link`, faces right |
| `/bumper` | `ros_gz_interfaces/msg/Contacts` | Gazebo → ROS | front bumper contacts |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → Gazebo | velocity command |

TF tree: `map → odom → base_footprint → base_link → {chassis, wheels, lidar_link, imu_link,
camera_link → camera_optical_link, bumper_link}`. `map → odom` comes from SLAM (mapping) or the
localization node (navigation).

## Installation

Tested on Ubuntu with ROS 2 Lyrical and Gazebo (gz sim 10).

```bash
sudo apt install ros-lyrical-ros-gz ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-rviz2 ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
  ros-lyrical-slam-toolbox ros-lyrical-robot-localization

git clone https://github.com/AbdullahTahaUstunsoy/Mobile-Robotics-Final.git
cd Mobile-Robotics-Final
source /opt/ros/lyrical/setup.bash
colcon build
source install/setup.bash
```

## Running

Simulation only (Gazebo + RViz, odom frame fixed):
```bash
ros2 launch greenhouse_bringup sim.launch.py
```

Mapping and navigation modes (skeleton: currently simulation + their RViz configs):
```bash
ros2 launch greenhouse_navigation mapping.launch.py
ros2 launch greenhouse_navigation navigation.launch.py
```

Drive the robot in a second terminal (hold W/A/S/D, Q/E, space to stop, PgUp/PgDn speed):
```bash
source install/setup.bash
ros2 run greenhouse_behavior wasd_teleop
```

Launch arguments of `sim.launch.py`: `headless:=true` (no Gazebo GUI), `rviz:=false`,
`x:=` `y:=` `yaw:=` (spawn pose), `world:=` (another world file).

### Troubleshooting

- **The robot never appears, the log repeats `Requesting list of world names`:** gz-transport
  discovery is broken by a VPN interface (for example Cloudflare WARP). `sim.launch.py` sets
  `GZ_IP=127.0.0.1` for this; if you run `gz` commands by hand, export it in that terminal too.

## Development

```bash
pipx run ruff check src tools      # or: uvx ruff check src tools
pipx run ruff format src tools
```
CI runs the same lint, a `colcon build`, and checks that the world `.sdf` matches the generator.
