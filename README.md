# Greenhouse Complex Robot: Mapping, Localization and Navigation

BIMU4101 Introduction to Mobile Robotics, final project. Our midterm greenhouse robot (4-wheel
skid-steer, 2D lidar, IMU, RGB camera, bumper) maps a multi-room greenhouse complex in Gazebo,
localizes itself in the saved map and navigates autonomously between the charging station, the
greenhouse halls and the harvest delivery point.

Scenario and design decisions: [docs/scenario.md](docs/scenario.md) (Turkish).
Package choices: [docs/tech_stack.md](docs/tech_stack.md) (Turkish).
Task division proposal (draft): [docs/task_division_proposal.pdf](docs/task_division_proposal.pdf).

## Status

| Step | Package | State |
|---|---|---|
| Simulation, world, robot, teleop | `greenhouse_bringup`, `greenhouse_description`, `greenhouse_behavior` | Done |
| 1. Mapping | `slam_toolbox` | **Done**: `mapping.launch.py`, saved map in `greenhouse_navigation/maps/` |
| 2. Localization | `nav2_amcl` (+ `robot_localization` EKF) | **Done**: AMCL, global localization and sensor fusion |
| 3. Planning and navigation | Nav2 | **Done**: NavFn (A*) + Regulated Pure Pursuit, 3-goal run tested |
| Virtual battery and charging | `greenhouse_behavior` | **Done**: battery simulation, charging and 9 unit tests |
| Mission | `greenhouse_behavior` | **Done**: harvest tour, delivery, charging when the battery is low: `mission.launch.py` |

## Packages

| Package | Contents |
|---|---|
| `greenhouse_description` | Robot URDF/xacro (base, lidar, IMU, camera, bumper, harvest crate with weight sensor, Gazebo plugins) |
| `greenhouse_bringup` | Greenhouse complex world, ros_gz bridge, `sim.launch.py` |
| `greenhouse_navigation` | Mapping, localization, EKF and navigation launch files, parameters, saved map and RViz configs |
| `greenhouse_behavior` | Python nodes: WASD teleop, sensor covariance, virtual battery and charging, apple detection, crate weight, harvest, mission |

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

#### Apples and harvest lanes

Apples hang at random places on both long faces of every planter row: 57 in total, 40 ripe red
ones (`apple_<lane>_<i>`, to harvest) and 17 unripe yellow-green ones (`unripe_<lane>_<i>`, to
leave). Some faces have only unripe apples, so the robot must also pass rows without harvesting.
The placement is random but seeded (`APPLE_SEED` in `tools/generate_world.py`), so the world file
is reproducible and CI can check it. Every apple is its own static model, so the harvest can
remove it by name. The apples are 4 cm spheres at 0.32-0.58 m, above the lidar scan plane, so the
saved map is still valid.

The camera looks to the robot's right, so the robot harvests a face by driving along it with the
row on its right: north along a west face, south along an east face, 0.45 m from the planter.
The generator also writes these **harvest lanes** (map frame) to
`src/greenhouse_behavior/config/harvest_lanes.yaml`; CI checks that both generated files are
up to date. `test_apples.py` checks that every apple is in the camera view from its lane.

#### Apple detection

`apple_detector` finds the apples in the camera image with HSV color masks (ported from the
midterm color detection): red = ripe, yellow-green = unripe, and only round blobs count.
```bash
ros2 launch greenhouse_behavior apple_detector.launch.py
```
| Topic | Type | Content |
|---|---|---|
| `/apple_detected` | `vision_msgs/Detection2DArray` | every frame: one detection per apple, `class_id` `ripe` or `unripe`, box in pixels, position in the camera frame |
| `/apple_detector/debug_image` | `sensor_msgs/Image` | camera image with the boxes and the color masks |
| `/apple_detector/markers` | `visualization_msgs/MarkerArray` | a sphere per apple in 3D |

The distance of an apple comes from its known size (pinhole model: `z = fx * 0.08 m / diameter
in pixels`), so the markers sit roughly on the apples (to about 0.1 m). The RViz configuration of
`navigation.launch.py` shows the **Apple detection** image and the **Detected apples** markers.
Thresholds are parameters of the node; the colors measured in the simulation are in
`test_apple_detection.py` (shaded west faces and sunlit east faces).

#### Crate and weight sensor

The robot carries a crate (0.24 × 0.21 × 0.10 m, 0.5 kg) on the rear of its top plate, inside the
chassis outline, so the Nav2 footprint did not change. A force/torque sensor on the fixed
`crate_joint` measures what the crate pushes on the chassis (`preserveFixedJoint` keeps the joint
through URDF→SDF). `crate_weight` turns it into the load in kg:
```bash
ros2 launch greenhouse_behavior crate_weight.launch.py
```
| Topic | Type | Content |
|---|---|---|
| `/crate/wrench` | `geometry_msgs/WrenchStamped` | raw sensor, 30 Hz (crate + apples) |
| `/crate/weight` | `std_msgs/Float32` | load in kg without the crate, 5 Hz |
| `/crate/full` | `std_msgs/Bool` | latched; true from 5 apples (`full_weight_kg: 0.75`, apple 0.15 kg) |

While the robot accelerates or turns, the apples roll against the walls and the raw force swings by
about one apple. The node takes the **median of the last second**, which removed these swings
completely in the simulation. Every apple dropped into the crate added exactly 0.15 kg, and five
apples stayed in the crate during a Nav2 drive from the dock to hall A.
Backup plan: `source:=count` computes the weight from `/crate/apple_count` (`std_msgs/Int32`,
from the harvest node) instead of the sensor; the mission node sees the same topics.

Try it: with `navigation.launch.py` and `crate_weight.launch.py` running, `python3
tools/crate_demo.py` drops 5 apples into the crate one by one, drives to hall A with Nav2 and
checks the weight at every step (prints PASS/FAIL; `--apples N`, `--no-drive`, `--goal X Y`).

#### Harvest: picking apples into the crate

`harvest` picks the **ripe** apples the camera sees and drops them into the crate; unripe apples
stay on the tree. For each ripe detection on `/apple_detected` it finds the apple model in the
world (camera point → `base_footprint` with TF → world), removes that model from the tree
(`gz service .../remove`) and drops an apple into the crate (`gz service .../create`), where the
force/torque sensor weighs it. Picking is a simulated arm: Gazebo's ground-truth robot pose
(`/ground_truth/pose`) is used only to name the picked apple and to place the new one in the
crate. Optional sounds: a pop per apple, a chime when done (`play_sound:=true`, needs `paplay`;
see `harvest_sound.py`).
```bash
ros2 launch greenhouse_behavior harvest.launch.py   # apple_detector + crate_weight + harvest
# drive along a harvest lane (row on the robot's right), then:
ros2 service call /harvest/start std_srvs/srv/Trigger
ros2 service call /crate/unload std_srvs/srv/Trigger   # empty the crate (at the delivery point)
```
| Interface | Type | Meaning |
|---|---|---|
| `/harvest/start`, `/harvest/stop` | `std_srvs/srv/Trigger` | pick the ripe apples in view, one per second, until none is left in view or the crate is full |
| `/crate/unload` | `std_srvs/srv/Trigger` | only within 0.8 m of the delivery point (1.1, −8.0): moves the crate apples onto the delivery table, count back to 0 |
| `/harvest/status` | `std_msgs/msg/String` | latched: `IDLE`, `HARVESTING`, `DONE` (no ripe apple left in view), `CRATE_FULL`, `FAILED` (a ripe apple is in view but could not be picked; the reason is in the log) |
| `/crate/apple_count` | `std_msgs/msg/Int32` | latched; also feeds `crate_weight source:=count` |

Harvest whole rows: `tools/harvest_lane.py` drives the robot along harvest lanes with Nav2 and
stops whenever the camera sees a ripe apple, calls `/harvest/start`, waits until the apples in
view are picked and drives on. When the crate is full it stops, or with `--deliver` it drives to
the delivery point, unloads onto the table and comes back to where it stopped.
```bash
python3 tools/harvest_lane.py hall_a2_west               # one lane (--list: all lane names)
python3 tools/harvest_lane.py hall_a2_west hall_a2_east  # both faces of a row
python3 tools/harvest_lane.py --deliver hall_a0_west hall_a0_east  # deliver when full
```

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
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM / Map Server | `map` |
| `/amcl_pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | AMCL | Estimated global pose |
| `/particle_cloud` | `nav2_msgs/msg/ParticleCloud` | AMCL | Localization particles |
| `/odom/with_covariance` | `nav_msgs/msg/Odometry` | Sensor covariance node | Odometry input for EKF |
| `/imu/with_covariance` | `sensor_msgs/msg/Imu` | Sensor covariance node | IMU input for EKF |
| `/odometry/filtered` | `nav_msgs/msg/Odometry` | EKF | Fused odometry |
| `/battery_state` | `sensor_msgs/msg/BatteryState` | Battery node | Battery level and charging status |
| `/ground_truth/pose` | `geometry_msgs/msg/PoseStamped` | Gazebo → ROS | true robot pose in the Gazebo world, 30 Hz; not used for navigation |
| `/crate/wrench` | `geometry_msgs/msg/WrenchStamped` | Gazebo → ROS | crate force/torque sensor, 30 Hz |
| `/crate/weight` | `std_msgs/msg/Float32` | Crate weight node | load in kg |
| `/crate/full` | `std_msgs/msg/Bool` | Crate weight node | latched, true from 5 apples |

TF tree: `map → odom → base_footprint → base_link → {chassis → crate_link, wheels, lidar_link, imu_link,
camera_link → camera_optical_link, bumper_link}`.

| Transform | Published by |
|---|---|
| `map → odom` | slam_toolbox (mapping), AMCL (navigation) |
| `odom → base_footprint` | Gazebo DiffDrive by default, or EKF when enabled |
| `base_footprint → base_link → sensors` | robot_state_publisher (static, from the URDF) |
| `base_link → wheels` | robot_state_publisher from `/joint_states`, ~21 Hz |

## Installation

Tested on Ubuntu 26.04 with ROS 2 Lyrical and Gazebo (gz sim 10).

```bash
# Upgrade first: new ROS packages are built against the latest core packages (see Troubleshooting)
sudo apt update && sudo apt full-upgrade -y
sudo apt install -y ros-lyrical-ros-gz ros-lyrical-xacro ros-lyrical-robot-state-publisher \
  ros-lyrical-rviz2 ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
  ros-lyrical-slam-toolbox ros-lyrical-nav2-map-server ros-lyrical-robot-localization \
  ros-lyrical-nav2-rviz-plugins ros-lyrical-rqt-tf-tree python3-pytest

git clone https://github.com/AbdullahTahaUstunsoy/Mobile-Robotics-Final.git
cd Mobile-Robotics-Final
source /opt/ros/lyrical/setup.bash
# Installs anything still missing that a package.xml declares; reports nothing if all are present
rosdep install --from-paths src --ignore-src -y --rosdistro lyrical
colcon build --symlink-install
source install/setup.bash
```
Inside a Docker container as root, drop `sudo`.

With `--symlink-install`, edits to existing launch, YAML, RViz and Python files take effect after
restarting the launch. Run `colcon build` again after adding a new file, changing `package.xml`,
`setup.py` or `CMakeLists.txt`, or pulling new commits.

## Running

### Simulation only

Gazebo + RViz with the `odom` frame fixed:
```bash
ros2 launch greenhouse_bringup sim.launch.py
```
Launch arguments: `headless:=true` (no Gazebo GUI), `rviz:=false`, `rviz_config:=<file>`,
`x:=` `y:=` `yaw:=` (spawn pose), `world:=` (another world file),
`bridge_odom_tf:=false` (use EKF as the odometry TF publisher).

### 1. Mapping

World + robot + slam_toolbox + RViz (`map` frame fixed):
```bash
ros2 launch greenhouse_navigation mapping.launch.py
```
Drive the robot in a second terminal (hold W/A/S/D, Q/E to turn in place, space to stop,
PgUp/PgDn speed):
```bash
ros2 run greenhouse_behavior wasd_teleop
```
Driving tips for a clean map:
- Keep the speed low and **turn slowly**. The skid-steer base slips in turns and its wheel
  odometry loses heading; fast turns show up as doubled, tilted walls.
- Visit every room and drive between the rows.
- **Finish where you started** (charging station) so that loop closure can remove the drift.

Save the map while the mapping launch is still running (from the repository root):
```bash
ros2 run nav2_map_server map_saver_cli -f src/greenhouse_navigation/maps/greenhouse \
  --ros-args -p use_sim_time:=true
```
This writes `greenhouse.pgm` + `greenhouse.yaml` (0.05 m/pixel). The saved map in this repository
is used by the navigation mode.

TF tree screenshot (with a launch running):
```bash
ros2 run rqt_tf_tree rqt_tf_tree
```

#### SLAM configuration

`greenhouse_navigation/config/slam.yaml`, slam_toolbox in online async mode (graph-based SLAM with
scan matching and loop closure). Values not listed keep the slam_toolbox defaults.

| Parameter | Value (default) | Why |
|---|---|---|
| `base_frame`, `odom_frame`, `map_frame`, `scan_topic` | `base_footprint`, `odom`, `map`, `/scan` | Frames and topic of our robot |
| `min_laser_range` | 0.25 (0.0) | The camera mast is ~0.23 m from `lidar_link`; SLAM also reads `/scan_filtered`, which drops the mast and the crate |
| `max_laser_range` | 8.0 (20.0) | Range of our lidar |
| `minimum_travel_distance` / `_heading` | 0.2 m / 0.2 rad (0.5 / 0.5) | Narrow rows and small rooms: add scans more often |
| `map_update_interval` | 2.0 s (5.0) | See the map grow faster in RViz |
| `distance_variance_penalty` / `angle_variance_penalty` | 0.3 / 0.6 (0.5 / 1.0) | The corridor looks the same along its length: trust odometry more during scan matching |
| `loop_search_maximum_distance`, `loop_match_minimum_chain_size`, `loop_match_minimum_response_fine` | 2.0 m, 15, 0.6 (3.0, 10, 0.45) | Hall A and B are similar on purpose: only accept nearby, long and strong loop closures |

### 2. Localization and sensor fusion

Localization uses the saved occupancy grid map, AMCL and an Extended Kalman Filter
(EKF). AMCL estimates the global robot pose using lidar scans and odometry.

#### Running localization

Run each command in a separate terminal. Source the ROS and workspace setup
files in every terminal.

Terminal 1 - Simulation:

```bash
ros2 launch greenhouse_bringup sim.launch.py headless:=true rviz:=false bridge_odom_tf:=false
```

Terminal 2 - Map Server and AMCL:

```bash
ros2 launch greenhouse_navigation localization.launch.py map:="$PWD/src/greenhouse_navigation/maps/greenhouse.yaml"
```

Terminal 3 - EKF:

```bash
ros2 launch greenhouse_navigation ekf.launch.py publish_tf:=true
```

Terminal 4 - RViz:

```bash
rviz2 -d src/greenhouse_navigation/rviz/localization.rviz --ros-args -p use_sim_time:=true
```

On a virtual machine, use `LIBGL_ALWAYS_SOFTWARE=1` before the RViz command
if hardware rendering causes problems.

Terminal 5 - Manual control:

```bash
ros2 run greenhouse_behavior wasd_teleop
```

Run the commands from the repository root.

Use the 2D Pose Estimate tool in RViz to initialize the robot near its
actual position. The charging station is approximately at (0, 0) in
the saved map.

#### AMCL configuration

Configuration file: `src/greenhouse_navigation/config/amcl.yaml`.

| Parameter | Value |
|---|---|
| Global frame | `map` |
| Odometry frame | `odom` |
| Robot base frame | `base_footprint` |
| Laser topic | `/scan_filtered` (without the camera mast and the crate) |
| Minimum particles | 1000 |
| Maximum particles | 5000 |
| Laser model | Likelihood field |
| Motion model | Differential drive |
| Minimum update distance | 0.10 m |
| Minimum update angle | 0.15 rad |

The particle cloud is displayed in RViz using Best Effort reliability.

#### Global localization and recovery

An incorrect initial pose can be assigned using RViz.

Redistribute AMCL particles across the map:

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty "{}"
```

Request an update without moving:

```bash
ros2 service call /request_nomotion_update std_srvs/srv/Empty "{}"
```

Drive slowly to collect additional lidar observations.

The recovery experiment showed that stationary observations were not
sufficient to resolve all pose ambiguities. After moving the robot,
AMCL converged near the correct pose in the charging room.

Global localization was triggered manually. Automatic kidnapped-robot
detection is not implemented. Similar greenhouse rooms can create
localization ambiguity.

#### Extended Kalman Filter

The EKF combines wheel odometry and IMU measurements in 2D mode.

- Wheel odometry provides linear velocity measurements.
- The IMU provides yaw and yaw rate.
- The sensor covariance node supplies covariance values for inputs
  that originally have zero covariance.
- These covariance values are simulation assumptions, not sensor calibration.
- The filtered odometry is published on `/odometry/filtered`.

Configuration file: `src/greenhouse_navigation/config/ekf.yaml`.

When EKF TF publishing is enabled, disable the Gazebo odometry TF
publisher using `bridge_odom_tf:=false`.

The resulting TF chain is:

```text
map -- AMCL --> odom -- EKF --> base_footprint
```

The original `/odom` topic remains available for comparison.

Useful monitoring commands:

```bash
ros2 topic echo /odom --once
ros2 topic echo /odometry/filtered --once
ros2 topic echo /amcl_pose --once
ros2 run tf2_ros tf2_echo map base_footprint --ros-args -p use_sim_time:=true
```

#### Odometry experiment

Wheel odometry and EKF odometry were compared against the Gazebo
ground-truth pose in one continuous driving experiment.

| Measurement | Raw odometry error | EKF error |
|---|---:|---:|
| First straight segment | 1.41 cm | 1.25 cm |
| Heading after a right turn | 0.74 degrees | Approximately 0 degrees |
| Final straight segment displacement | 2.55 cm | 0.36 cm |
| Final accumulated position | 20.10 cm | 17.87 cm |

The final accumulated position error decreased by approximately 11%.
The IMU improved heading estimation, but wheel slip during turns still
caused position error.

These measurements come from a single simulation experiment and
should not be treated as general accuracy guarantees.

### Virtual battery and charging

The battery node models battery consumption based on traveled distance
and elapsed simulation time.

Start the battery node in a separate terminal:

```bash
ros2 launch greenhouse_behavior battery.launch.py
```

| Parameter | Value |
|---|---|
| Initial battery level | 100% |
| Low battery threshold | 20% |
| Distance consumption | 0.5 percentage points per meter |
| Time consumption | 0.05 percentage points per second |
| Charging rate | 2 percentage points per second |
| Charging station position | Map (0, 0) |
| Charging radius | 0.35 m |
| Charging orientation tolerance | 30 degrees |
| Publication frequency | 1 Hz (simulation time) |

Charging starts when the robot is within the charging radius, has the
correct orientation and is stationary. The charging location is
determined using the map-to-base TF transform.

This is a virtual proximity-based charging system, not a physical
electrical contact simulation.

Monitor battery state:

```bash
ros2 topic echo /battery_state --once
```

Manually lower the battery to 15% for demonstration:

```bash
ros2 service call /battery/set_low std_srvs/srv/Trigger "{}"
```

Call this service away from the charging station to demonstrate
low-battery behavior without immediate recharging.

Battery state interface:

| Field | Value |
|---|---|
| `percentage` | Fraction between 0.0 and 1.0 |
| `power_supply_status` | 1: Charging |
| `power_supply_status` | 2: Discharging |
| `power_supply_status` | 3: Not charging |
| `power_supply_status` | 4: Full |

#### Battery simulation results

| Test | Result |
|---|---|
| Idle consumption over 11 simulated seconds | 0.55 percentage points |
| Consumption over 23 seconds and 1.139 m | 1.719 percentage points |
| Low battery warning below 20% | Passed |
| Charging station detection | Passed |
| Charging over 9 simulated seconds | 49.35% to 67.35% |
| Full charge | 100%, status 4 |
| Leaving the charging station | Discharging, status 2 |
| Automated battery unit tests | 9/9 passed |

Run the battery unit tests:

```bash
python3 -m pytest src/greenhouse_behavior/test/test_battery_node.py -v
```

The unit tests verify battery calculations and state transitions.
Dock detection was tested separately in the running simulation.

### 3. Planning and navigation

One launch starts everything: simulation, EKF, map server + AMCL (started at the dock pose, no
"2D Pose Estimate" needed), the LiDAR filter, Nav2 and RViz.
```bash
ros2 launch greenhouse_navigation navigation.launch.py
```
Launch arguments: `map:=<yaml>` (default: the saved map), `params_file:=<yaml>` (default:
`config/nav2.yaml`), `headless:=true`, `rviz:=false`. Nav2 comes up about 8 s after launch
(`lifecycle_manager_navigation: Managed nodes are active`). Then send a goal with **Nav2 Goal**
in RViz.

#### Goals from the command line

Map frame = world frame shifted by the dock position: `map = world - (0.9, 4.0)`.

| Goal | World (x, y) | Map (x, y) |
|---|---|---|
| Charging dock | (0.9, 4.0) | (0.0, 0.0) |
| Hall A, aisle between rows 2 and 3 | (9.3, 4.3) | (8.4, 0.3) |
| Hall B, aisle between rows 1 and 2 | (7.1, -4.3) | (6.2, -8.3) |
| Delivery point | (2.0, -4.0) | (1.1, -8.0) |

One goal:
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 8.4, y: 0.3}, orientation: {z: 0.7071, w: 0.7071}}}}"
```
Three goals in a row (hall B, delivery point, back to the dock):
```bash
ros2 action send_goal /follow_waypoints nav2_msgs/action/FollowWaypoints "{poses: [
  {header: {frame_id: map}, pose: {position: {x: 6.2, y: -8.3}, orientation: {z: -0.7071, w: 0.7071}}},
  {header: {frame_id: map}, pose: {position: {x: 1.1, y: -8.0}, orientation: {z: 1.0, w: 0.0}}},
  {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}]}"
```
Tested results: dock to hall A in 49 s; the three-goal run in 108 s with no missed waypoints and
no recovery behaviour.

#### Nav2 configuration

Configuration file: `src/greenhouse_navigation/config/nav2.yaml` (derived from the Nav2 1.5.3
defaults in `nav2_bringup`; the reasons are in the file's comments).

| Part | Choice |
|---|---|
| Global planner | NavFn with A* |
| Controller | Regulated Pure Pursuit, 0.4 m/s and 1.0 rad/s max, rotates in place to face the path |
| Robot shape | Footprint polygon 0.59 x 0.36 m (with bumper), not a circle |
| Goal tolerance | 0.10 m (default 0.25), 0.25 rad: the robot must stop within 0.35 m of the dock to charge |
| Costmaps | Global: static + obstacle + inflation; local (4 x 4 m rolling): obstacle + inflation |
| Inflation | 0.55 m, cost scaling 3.5 (keeps a free lane through the 1.5 m doors) |
| Velocity pipeline | controller -> velocity smoother -> collision monitor -> `/cmd_vel` (`Twist`, not stamped) |
| Recoveries | Default behavior tree: clear costmaps, spin, wait, back up |

RViz shows the global plan in blue (`/plan`), the local plan in orange (`/transformed_global_plan`, the
part of the path the controller follows now) and its next arc in magenta (`/lookahead_collision_arc`).
Regulated Pure Pursuit does not publish `/local_plan`.

The LiDAR sees the robot's own camera mast (about 6 beams at 0.21 m, behind on the right) and
the harvest crate (about 50 beams, 0.23–0.48 m behind). `laser_filters` removes both with box
filters (`config/scan_filter.yaml`); `localization.launch.py` starts the filter, and AMCL and Nav2
both read `/scan_filtered`. Without it the collision monitor finds points inside the footprint and
never lets the robot move, and AMCL would match the crate walls against the map.

### 4. Mission: the whole scenario

One launch starts everything: navigation, virtual battery, apple detection, crate weight, harvest
and the mission node, which runs the tour on its own.
```bash
ros2 launch greenhouse_navigation mission.launch.py
```
| Launch argument | Default | Meaning |
|---|---|---|
| `autostart_mission` | `true` | start the tour when Nav2 is ready; `false`: wait for `/mission/start` |
| `lanes` | tour in `mission.yaml` | harvest lanes, e.g. `hall_a0_west,hall_a0_east`, or `all` |
| `log_dir` | `~/.ros/mission_logs` | folder for the CSV files |
| `headless`, `rviz`, `play_sound` | `false`, `true`, `false` | as in the other launch files |

```
GO_TO_LANE -> SCAN_LANE -> STOPPING -> HARVEST -> SCAN_LANE ... -> next lane
crate full, or no lanes left:  GO_TO_DELIVERY -> UNLOAD -> back to the lane
battery < 20 %, or all done:   GO_TO_DOCK -> CHARGING (to 100 %) -> back to the lane, or DONE
```
Priority: battery, then full crate, then harvest. After charging or unloading the robot goes on
where it left the lane. A failed Nav2 goal is sent 3 times; then a lane is skipped, and for the
dock or the delivery point the mission ends in `FAILED`.

| Interface | Type | Meaning |
|---|---|---|
| `/mission/start`, `/mission/stop` | `std_srvs/srv/Trigger` | start or go on; cancel the goal and wait (progress is kept) |
| `/mission/return_to_dock` | `std_srvs/srv/Trigger` | drive to the dock and stay there |
| `/mission/go_to` | `std_msgs/msg/String` | drive to a place: `dock`, `delivery`, `hall_a`, `hall_b` or a lane name |
| `/mission/state` | `std_msgs/msg/String` | latched JSON: state, target, lane, next lane, battery, apples, delivered, failed picks |

Places and the default tour are in `greenhouse_behavior/config/mission.yaml`. Demo of the low
battery during a tour:
```bash
ros2 service call /battery/set_low std_srvs/srv/Trigger "{}"
ros2 topic pub --once /mission/go_to std_msgs/msg/String "{data: hall_b}"
```
Each run writes `<time>_goals.csv` (one row per Nav2 goal: duration, result, distance, battery,
apples) and `<time>_track.csv` (battery, position and crate once per second).

Plots and a goal table for the report, from the newest run or a given `_track.csv`:
```bash
python3 tools/plot_mission.py                    # PNG files next to the CSV files
python3 tools/plot_mission.py --out docs/images  # or in another folder
```

Tested result: the default tour (4 lanes) picked and delivered all 14 ripe apples in 3 deliveries
in 8.5 min of simulation time, including one interruption by a low battery.

The decisions are in `mission_logic.py`, without ROS, so they have unit tests:
```bash
python3 -m pytest src/greenhouse_behavior/test/test_mission_logic.py -v
```

### New obstacle (demo)

Put a crate that is not in the saved map into the corridor while the robot drives, and remove it:

```bash
python3 tools/spawn_obstacle.py --at 5.5 -0.3  # in the corridor, 0.3 m to the side: used in the demo
python3 tools/spawn_obstacle.py                # in the middle: the gap is small, the robot can get stuck
python3 tools/spawn_obstacle.py --at 9.7 0.5   # world frame; here it blocks the door of hall A
python3 tools/spawn_obstacle.py --remove
```

### Report and demo plan

`docs/demo.md` is the plan of the live demo. The report text is `docs/report/report.template.html`;
`python3 docs/report/build_report.py` writes `docs/report/report.pdf` (needs Google Chrome).

## Troubleshooting

- **slam_toolbox dies at start with `symbol lookup error ... undefined symbol:
  has_buffer_fields_std_msgs__msg__Header`:** the freshly installed package was built against
  newer ROS core packages than the installed ones. Upgrade everything and rebuild:
  `sudo apt update && sudo apt full-upgrade -y`, then
  `rm -rf build install log && colcon build --symlink-install`.
- **`colcon build` fails with `[Errno 17] File exists: .../build/<pkg>/resource/<pkg>`:** stale
  symlinks from an earlier `--symlink-install` build of a Python package. Remove only that
  package's build output and rebuild: `rm -rf build/<pkg> install/<pkg> && colcon build --symlink-install`.
- **Nav2 goal aborts with `Failed to make progress` and the robot does not move:** check
  that only one simulation runs (`pgrep -a gz-sim-main`). A Gazebo left over from an earlier run
  publishes on the same topics, and `/scan` and `/clock` then come from different worlds (logs
  show `timestamps differ` or `Message Filter dropping message`). Kill it and relaunch.
- **`headless:=true` crashes Gazebo (exit code 139, `OpenGL 3.3 is not supported`):** headless
  rendering could not create an OpenGL context. On a laptop with an NVIDIA GPU this happened after
  a driver upgrade without reboot (`nvidia-smi`: `Driver/library version mismatch`): reboot. Until
  then, run with the Gazebo window (leave `headless` at its default).
- **RViz shows `Global Status: Error` / `Frame [map] does not exist`:** nothing publishes
  `map → odom`, so SLAM (or later AMCL) is not running. Check the launch terminal for errors and
  `ros2 node list | grep slam`.
- **RViz asks to save the config on exit:** answer no unless you mean it. With
  `--symlink-install` the RViz configs in `install/` are links to the files in `src/`, so saving
  changes the repository.
- **The robot never appears, the log repeats `Requesting list of world names`:** gz-transport
  discovery is broken by a VPN interface (for example Cloudflare WARP). `sim.launch.py` sets
  `GZ_IP=127.0.0.1` for this; if you run `gz` commands by hand, export it in that terminal too.

## Development

```bash
pipx run ruff check src tools      # or: uvx ruff check src tools
pipx run ruff format src tools
```
CI runs the same lint, a `colcon build`, and checks that the world `.sdf` matches the generator.

Workflow: work on a feature branch, open a pull request to `main`. Merging needs the `CI / lint`
and `CI / build` checks to pass and one approving review.
