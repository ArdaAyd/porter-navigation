# Porter Navigation

Porter, the load-carrying robot from our midterm project, maps a depot in
Gazebo, localizes itself in the saved map and delivers to four stations on its
own, going around a pallet that was not there during mapping. The work is
choosing existing ROS 2 packages, adapting Porter to them, tuning them and
starting everything from our own package.

BIMU4101 Introduction to Mobile Robotics, final project.

| Member | Student ID | GitHub |
|---|---|---|
| Arda AYDIN | 1306230121 | [ArdaAyd](https://github.com/ArdaAyd) |
| Ahmet Melih ÜSTÜNER | 1306230119 | [bbRc0](https://github.com/bbRc0) |

![Porter going round the unmapped pallet in RViz](docs/navigation.png)

## Packages

| Package | Contents |
|---|---|
| `porter_description` | Porter's URDF/Xacro model and sensors |
| `porter_gazebo` | Depot world, ROS-Gazebo bridge, `sim.launch.py`, pallet and moving box |
| `porter_navigation` | `mapping.launch.py`, `navigation.launch.py`, `delivery_mission.launch.py`, parameters, saved map, RViz views, mission and teleop nodes |

| Step | Package |
|---|---|
| Mapping | slam_toolbox (online, async) |
| Localization | Nav2 AMCL with `nav2_map_server` |
| Planning | Nav2 NavFn (Dijkstra) |
| Control | Nav2 MPPI |
| Behaviors | Nav2 behavior server and `bt_navigator` with the default tree |

## Installation

Ubuntu 26.04, ROS 2 Lyrical and Gazebo Jetty (`ros-lyrical-ros-gz`).

```bash
git clone https://github.com/ArdaAyd/porter-navigation.git
cd porter-navigation
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

On a machine where rosdep has never been used, run `sudo rosdep init` and
`rosdep update` first. Build and run in the same ROS installation: a workspace
built against another distribution fails to load the world.

## Running

Both launch files accept `gui:=false` (no Gazebo window) and `rviz:=false`.
Run the other commands in a second terminal sourced from this workspace.

### Mapping

```bash
ros2 launch porter_navigation mapping.launch.py
ros2 run porter_navigation wasd_teleop.py
```

Hold `W`/`S` to drive forward or slowly back, `A`/`D` to turn in place and
`Q`/`E` to drive while turning; release to stop. Turn once at the spawn, drive
through every aisle and both rooms, look back along each passage (the LiDAR
only sees forward) and return to the spawn. Then save the map:

```bash
ros2 run nav2_map_server map_saver_cli -f src/porter_navigation/maps/depot \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 \
  -p map_subscribe_transient_local:=true
```

### Navigation

```bash
ros2 launch porter_navigation navigation.launch.py
```

Porter starts localized at the spawn. Send goals with **2D Goal Pose** in RViz,
or run the delivery mission, which visits S1, S2, S3 and S4 in turn:

```bash
ros2 launch porter_navigation delivery_mission.launch.py
```

Add the unmapped pallet (default `(11.0, 1.5)`, on the way from S1 to the
office; `x:=` and `y:=` move it) or the moving box:

```bash
ros2 launch porter_gazebo obstacle.launch.py
ros2 launch porter_gazebo moving_obstacle.launch.py
```

Give a wrong pose with **2D Pose Estimate**; to recover, give the right one or
spread the particles over the whole map and drive:

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

If RViz shows no costmaps and the mission keeps logging `Waiting for Nav2 to
become active`, restart `navigation.launch.py`.

## How it works

### Robot

| Topic | Type | Source |
|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR, 180° in front, 361 rays, 0.10–10 m, 10 Hz |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo DiffDrive |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | Velocity commands to DiffDrive |
| `/tf`, `/tf_static` | `tf2_msgs/msg/TFMessage` | DiffDrive and `robot_state_publisher` |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo simulation time |

TF: `map → odom` (AMCL, or slam_toolbox while mapping), `odom → base_footprint`
(DiffDrive), `base_footprint → base_link → sensors` (`robot_state_publisher`).
Every node uses simulation time. Before navigation we fixed two odometry errors
measured in an empty world:

| Problem | Before | Change | After |
|---|---|---|---|
| Odometry under-counts turns | 32° per full turn | Sphere wheel collisions instead of cylinders | 0.0° |
| `base_footprint` off the turning axis | 0.14–0.20 m TF error in turns | `base_footprint` under the drive axle | 0.000 m |

### Depot world

A 20 m by 14 m depot with a loading area, four shelving rows, an eastern
corridor, an office and a charging room. Different shelf lengths, room
furniture and wall piers keep the aisles from looking alike to scan matching,
and the racks stand on a closed 0.40 m plinth that the LiDAR at 0.25 m can see.
Aisles are 2.10 m wide and doors 1.80 m.

| Station | Area | x (m) | y (m) | Heading |
|---|---|---|---|---|
| S1 | Shelving aisle | 7.0 | -1.0 | 0° |
| S2 | Office | 15.2 | 4.0 | 90° |
| S3 | Charging room | 15.5 | -5.4 | -90° |
| S4 | Loading area | 0.0 | 3.0 | 180° |

![Depot from above in Gazebo](docs/depot_top.png)

### Mapping

`config/slam_toolbox.yaml` starts from slam_toolbox's online-async example. The
scan range matches the sensor (0.1–10 m), a scan is kept every 0.2 m or
0.2 rad, and loop closure is stricter (search distance 2 m, chain of 15 scans,
responses 0.55/0.65, no response expansion): with the defaults, scans from one
aisle matched the next and produced duplicate walls. The saved map is 409 by
286 cells at 0.05 m.

![Live mapping in RViz](docs/mapping_midway.png)

![Saved map](docs/depot_map.png)

### Localization

AMCL uses Porter's frames and starts at the spawn. With the example's motion
noise (`alpha1`–`alpha4` 0.2) the cloud stayed wide; Porter's odometry is
accurate, and 0.05 halved the largest error on a test route (0.185 m to
0.075 m). Over a full delivery mission AMCL stayed within 0.19 m and 2.6° of
Gazebo's pose, most of which is the saved map's 0.1 m offset from the world.

| Wrong initial pose | Result after a 6.5 m route |
|---|---|
| Small error `(0.7, -0.5, 20°)` | Converged to 0.09 m |
| Large error `(15.2, 4.0, 90°)` | Did not converge; the cloud stays tight in the wrong place |
| Large error, then `/reinitialize_global_localization` | Converged in both runs (0.08 m, 0.33 m) |
| Large error with recovery particles (`recovery_alpha_*`) | Did not converge, so they stay off |

### Navigation

`navigation.launch.py` starts the map server, AMCL, the planner, controller and
behavior servers and `bt_navigator`. One lifecycle manager brings them up once
the first `/odom` message arrives: started together with Gazebo, a lifecycle
reply was sometimes lost and Nav2 never became active (3 of 30 launches before,
none of 30 after).

| Setting | Value | Reason |
|---|---|---|
| Footprint | Circle, radius 0.6 m | Porter turns about its axle; no part of the body is further than 0.55 m from it |
| Global costmap | Map + LiDAR + inflation | With the pallet only in the local costmap, MPPI got stuck in front of it |
| Obstacle layers | `max_obstacle_height: 2.0` | The default 0 discarded every scan point |
| Inflation | 1.0 m, scaling 3.0 | Keeps Porter centred in aisles and doors |
| Planner | NavFn, Dijkstra | A* failed to extract the office to charging room path |
| Controller | MPPI, 0.5 m/s, 1.0 rad/s, reverse ≤ 0.1 m/s | The LiDAR cannot see behind |
| Goal tolerance | 0.2 m, 0.15 rad | 0.1 rad made the progress checker start recoveries |
| `enable_stamped_cmd_vel` | false | The bridge uses `Twist` |

The delivery mission (`scripts/delivery_mission.py`, stations in
`config/stations.yaml`) sends one `NavigateToPose` goal per station, waits 3 s
at each and prints a summary; Ctrl+C cancels the current goal. It uses its own
action client because `nav2_simple_commander` publishes `(0, 0, 0)` on
`/initialpose` while waiting for Nav2. Three runs reached all four stations
without a recovery, with legs of about 16, 27, 37 and 53 s (simulation time).

| Pallet at `(11.0, 1.5)` | S2 leg | Recoveries | Closest |
|---|---|---|---|
| None | 27.0 s | 0 | |
| Added before the mission | 29.5 s | 0 | 0.45 m |
| Added during the mission | 29.8 s | 0 | 0.44 m |
| Only in the local costmap | Aborted, 109 s | 9 | 0.00 m |

The moving box crosses the loading area at `x = -1.2 m`, which no route
crosses; with it running the mission was unaffected.

## Limitations

- The 2D LiDAR scans one plane 0.25 m above the floor; an obstacle entirely
  above or below it is invisible.
- The LiDAR sees only the front half, so reversing is blind.
- Gaps under about 1.2 m count as blocked for the 0.6 m circle, although Porter
  is 0.82 m wide.
- If Porter is pushed against an obstacle the wheels slip, odometry keeps
  counting and AMCL loses the pose; give a new pose with 2D Pose Estimate.
- AMCL does not recover from a large initial error by itself.
