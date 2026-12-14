# Porter Navigation

Porter, the load-carrying robot from our midterm project, maps a depot in
Gazebo, localizes itself in the saved map and drives autonomously to
delivery points. The work is selecting existing ROS 2 packages, configuring
them for Porter and running them together as one system.

BIMU4101 Introduction to Mobile Robotics, final project.

| Member | Student ID | GitHub |
|---|---|---|
| Arda AYDIN | 1306230121 | [ArdaAyd](https://github.com/ArdaAyd) |
| Ahmet Melih ÜSTÜNER | 1306230119 | [bbRc0](https://github.com/bbRc0) |

## Status

- [x] Porter adapted to the navigation stack
- [x] Simulation package: world loading, robot spawn, ROS-Gazebo bridge
- [x] Depot world
- [ ] Mapping with slam_toolbox and the saved map
- [ ] Localization with AMCL, including the wrong-initial-pose test
- [ ] Navigation with Nav2: three goals in sequence, avoiding an unmapped obstacle

## Packages

| Package | Contents |
|---|---|
| `porter_description` | URDF/Xacro model of Porter and its sensors |
| `porter_gazebo` | Depot world, ROS-Gazebo bridge, `sim.launch.py` |
| `porter_navigation` | `mapping.launch.py`, `navigation.launch.py`, parameter files, saved map, RViz views |

## Requirements

- Ubuntu 26.04
- ROS 2 Lyrical
- Gazebo Jetty (installed with `ros-lyrical-ros-gz`)

## Installation

```bash
sudo apt update && sudo apt upgrade
git clone https://github.com/ArdaAyd/porter-navigation.git
cd porter-navigation
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Running

Mapping mode (world, robot, SLAM, RViz):

```bash
ros2 launch porter_navigation mapping.launch.py
```

Navigation mode (world, robot, saved map, localization, Nav2, RViz):

```bash
ros2 launch porter_navigation navigation.launch.py
```

Both accept `gui:=false` to run Gazebo without its window and `rviz:=false`
to skip RViz.

## Depot world

The depot has a 20 m by 14 m interior, a loading area, four shelving rows,
an eastern corridor, an office and a charging room. Different shelf lengths,
offsets and room furniture distinguish the areas. Wall piers break up long
plain surfaces for scan matching. Every solid object is static and has matching
visual and collision geometry. The shelving has a closed 0.40 m plinth, so the
LiDAR at 0.25 m sees the full rack footprint. Station markers are visual-only
1 m squares, 5 mm thick.

![Depot viewed from above in Gazebo](docs/depot_top.png)

![Depot shelving and rooms viewed at an angle in Gazebo](docs/depot_angle.png)

Shelf aisles are 2.10 m wide; both room doorways are 1.80 m wide. The eastern
through-corridor is at least 2.91 m wide between the racks and room walls.
The spawn at `(0, 0, yaw 0)` has 2.70 m to the nearest solid object, exceeding
the required 1.50 m clear radius. The stations below are connected to the
spawn even when obstacles are expanded by a conservative 0.55 m robot radius.

| Station | Area | World x (m) | World y (m) | Yaw (degrees) | Nearest solid (m) | Marker |
|---|---|---|---|---|---|---|
| S1 | Shelving aisle | 7.0 | -1.0 | 0 | 1.05 | Yellow |
| S2 | Office | 15.2 | 4.0 | 90 | 1.06 | Blue |
| S3 | Charging room | 15.5 | -5.4 | -90 | 1.30 | Green |
| S4 (optional) | Loading area | 0.0 | 3.0 | 180 | 2.80 | Orange |

These are world-frame positions for the mapping and mission handoff. No
temporary or moving obstacles are included in `depot.sdf`; the later obstacle
launch will add them after map saving. The loading-area route near `(2.5, 0)`
is kept open for that demonstration.

At this stage, `mapping.launch.py` opens the depot, robot and RViz for inspection.
SLAM integration and the saved map are the next task. To inspect the world with
keyboard commands in a second terminal sourced from this workspace:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.5
```

Keep linear speed at or below 0.3 m/s and turn rate at or below 0.5 rad/s while
checking the passages. In RViz, the cyan scan points should lie on the walls,
piers and rack plinths. The current inspection view uses `odom`; the mapping
task will add `/map` and switch its fixed frame to `map`.

## Robot interface

| Topic | Type | Source |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | Gazebo LiDAR, through the bridge |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive, through the bridge |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands to Gazebo DiffDrive |
| `/tf` | `tf2_msgs/msg/TFMessage` | `odom → base_footprint` from DiffDrive, wheel joints from `robot_state_publisher` |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Fixed robot frames from `robot_state_publisher` |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo wheel joints, through the bridge |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo simulation time |

Frames: `map → odom → base_footprint → base_link → lidar_link`.
`base_footprint` lies on the ground under the drive axle, the point Porter
turns about. Every node runs with `use_sim_time: true`.

| LiDAR | |
|---|---|
| Field of view | 180° (front mounted; the chassis blocks the rear) |
| Resolution | 0.5°, 361 rays |
| Range | 0.10–10 m |
| Rate | 10 Hz |

## Adapting Porter to the navigation stack

Measured in an empty world by turning in place in 90° steps and comparing
`/odom` with the pose Gazebo reports:

| Problem | Before | Change | After |
|---|---|---|---|
| Odometry under-counts turns | 32° drift per full turn | Sphere wheel collisions instead of cylinders | 0.0° |
| `base_footprint` not on the turning axis | 0.14–0.20 m error during turns | `base_footprint` moved under the drive axle | 0.000 m |
| LiDAR resolution | 1°, 181 rays | 361 rays | 0.5° |
