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
- [x] Mapping with slam_toolbox and the saved map
- [x] Post-map pallet and optional moving obstacle
- [x] Localization with AMCL, including the wrong-initial-pose test
- [x] Navigation with Nav2, avoiding an unmapped obstacle with the local planner
- [x] Delivery mission: three goals in sequence from a script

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

On a machine where rosdep has never been used, run `sudo rosdep init` and
`rosdep update` once before `rosdep install`.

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
launch will add them after map saving. The open floor east of the shelving, on
the way from S1 to the office, is used for the pallet.

To inspect the world and build its map, use keyboard commands in a second
terminal sourced from this workspace:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.3 -p turn:=0.3
```

Keep linear speed at or below 0.3 m/s and turn rate at or below 0.5 rad/s while
checking the passages. In RViz, the cyan scan points should lie on the walls,
piers and rack plinths.

## Mapping

`mapping.launch.py` starts the simulation, includes slam_toolbox's
`online_async_launch.py` and opens the saved RViz view with `/map`, `/scan`
and the robot model in the `map` frame. The upstream lifecycle launch configures
and activates SLAM automatically. All nodes use simulation time; Gazebo supplies
`odom` to `base_footprint`, and SLAM supplies `map` to `odom`.

The configuration starts from slam_toolbox's installed online-async example.
Porter's changes in `config/slam_toolbox.yaml` are:

| Parameter | Example | Porter | Reason |
|---|---|---|---|
| `min_laser_range` | 0.0 m | 0.1 m | Match the sensor's minimum range |
| `max_laser_range` | 20.0 m | 10.0 m | Match the sensor's maximum range |
| `minimum_travel_distance` | 0.5 m | 0.2 m | Retain more scans through shelf aisles |
| `minimum_travel_heading` | 0.5 rad | 0.2 rad | Retain more scans during doorway turns |
| `map_update_interval` | 5.0 s | 2.0 s | Show map growth more frequently in RViz |
| `scan_buffer_size` | 10 | 20 | Keep more context around distinct shelf ends |
| `loop_search_maximum_distance` | 3.0 m | 2.0 m | Limit candidates near aisles spaced 2.8 m apart |
| `loop_match_minimum_chain_size` | 10 | 15 | Require a longer consistent scan chain |
| `loop_match_minimum_response_coarse` | 0.35 | 0.55 | Reject weak coarse loop matches |
| `loop_match_minimum_response_fine` | 0.45 | 0.65 | Reject weak refined loop matches |
| `loop_search_space_dimension` | 8.0 m | 4.0 m | Bound the loop alignment search |
| `use_response_expansion` | true | false | Keep weak local matches inside the normal search window |

Resolution remains 0.05 m and loop closing stays enabled. Async processing can
drop scans when the VM falls behind instead of building up a queue. Cartographer
is not available as a ROS node package for our Lyrical installation; slam_toolbox
provides the supported 2D mapping workflow here.

Start mapping in one terminal and the bounded teleop command above in another.
Turn once through 360 degrees at the spawn, survey the loading area, pass
through every shelf aisle, enter both rooms and
look back along each passage: the front LiDAR does not see behind the robot.
Return to `(0, 0)` so SLAM can match the loading area again and correct drift.
Then save the live map from the repository root in a third sourced terminal:

```bash
ros2 run nav2_map_server map_saver_cli -f src/porter_navigation/maps/depot \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=10.0 \
  -p map_subscribe_transient_local:=true
```

The saved occupancy map belongs in `src/porter_navigation/maps/depot.pgm` with
its matching `depot.yaml`. It must be regenerated if the static world changes.
Keep unmapped demonstration obstacles out of this survey; they are added later.

![Live mapping partway through the survey](docs/mapping_midway.png)

![Completed survey in RViz](docs/mapping_complete.png)

![Saved occupancy grid](docs/depot_map.png)

Trials with 0.15 m/rad sampling and permissive matching produced duplicate
walls around the repeated shelving. The configuration retains 0.2 m/rad and
uses the stricter matching limits above. Loop closing remains enabled; the
initial full turn provides views to match again when returning to the spawn.
Parameter meanings are documented in the
[upstream matcher reference](https://github.com/SteveMacenski/slam_toolbox#matcher-params).
World coordinates are approximate mission targets: check them in the saved map
when configuring localization and delivery goals.

The saved survey has a 409 by 286 cell grid at 0.05 m resolution. All four station
centres are connected to the spawn after a conservative 0.55 m obstacle inflation.
In this run, the 95th-percentile distance of occupied cells from the static world
geometry was 0.14 m, down from 0.30 m in the first survey. Reloading the PGM/YAML
through `map_server` preserved every occupied, free and unknown cell.

## Localization

`navigation.launch.py` starts the simulation, `map_server` with
`maps/depot.yaml`, AMCL, and a lifecycle manager that configures and activates
the map server and then AMCL. RViz shows the map, the AMCL particle cloud and
the AMCL pose with its covariance. AMCL publishes `map → odom`, so Porter's pose
in the map is `map → odom → base_footprint`. `/amcl_pose` is published only on
filter updates (every 0.25 m or 0.2 rad); between updates the TF chain carries
the estimate forward with odometry.

`config/nav2_params.yaml` holds only parameters set on purpose; everything else
keeps AMCL's defaults. Frames (`map`, `odom`, `base_footprint`), the `scan` topic
and the differential motion model are stated explicitly.

| Parameter | Example | Porter | Reason |
|---|---|---|---|
| `alpha1`–`alpha4` | 0.2 | 0.05 | Porter's odometry is accurate (0.0° drift per full turn, 6 mm over 2 m) |
| `set_initial_pose` | false | true | Porter always spawns at the map origin |
| `initial_pose` | | (0, 0, 0) | Spawn pose |

The same route (1 m, 1 m, 90° left, 1.5 m, 90° right, 1 m) was driven from a
fresh simulation with each setting, comparing the TF estimate with Gazebo's pose.
Errors include the ~0.1 m offset between the saved map and the world.

| | `alpha` 0.2 | `alpha` 0.05 |
|---|---|---|
| Cloud spread (position, heading) | 0.20–0.26 m, 7–12° | 0.10–0.16 m, 4–6° |
| Largest error (position, heading) | 0.185 m, 2.1° | 0.075 m, 0.8° |

### Wrong initial pose

Porter spawned at `(0, 0, 0)` and AMCL was given a wrong pose on `/initialpose`
with RViz's default covariance, then driven 6.5 m with a full turn in place.

| Test | Pose given to AMCL | Result |
|---|---|---|
| Small error | `(0.7, -0.5, 20°)` | Converged: 0.09 m and 0.1° after the route |
| Large error | `(15.2, 4.0, 90°)`, the office | Did not converge: 8.9 m and 110° after the route, with a tight cloud |
| Global relocalization | Large error, then `/reinitialize_global_localization` | Converged in both runs: 0.08 m and 0.33 m after the route |
| Recovery particles | Large error, `recovery_alpha_slow` 0.001 and `recovery_alpha_fast` 0.1 | Did not converge |

A small error converges because the initial cloud still covers the true pose.
After a large error no particle lies near the true pose, so resampling cannot
find it, and AMCL does not notice: its cloud stays tight. Recovery is either a
corrected pose from RViz's 2D Pose Estimate or spreading the particles over the
whole map and driving through distinctive areas:

```bash
ros2 service call /reinitialize_global_localization std_srvs/srv/Empty
```

Global relocalization converged slowly when it started in a shelf aisle, where
parallel racks constrain the position across the aisle but not along it.
Recovery particles react to a sudden drop in scan likelihood after good
localization, not to a wrong start; they also did not help when Porter was
pushed into a rack, so they stay disabled. Limitations: a single front 180°
LiDAR, repeated shelving, and wheel odometry, which keeps counting when the
wheels slip against an obstacle.

### Driving by hand

```bash
ros2 run porter_navigation wasd_teleop.py
```

Hold `W`/`S` to drive forward or slowly backward, `A`/`D` to turn in place and
`Q`/`E` to drive forward while turning; release the key to stop. Speeds are
0.3 m/s and 0.5 rad/s, with smoothed acceleration. Publishing stops shortly
after Porter halts, so the node does not override Nav2 if left open.

## Navigation

`navigation.launch.py` also starts the Nav2 planner, controller, behavior and
behavior-tree servers; one lifecycle manager activates the map server, AMCL and
these four in order. The behavior tree is Nav2's default
`navigate_to_pose_w_replanning_and_recovery.xml`: it replans at 1 Hz and, when
stuck, clears the costmaps, spins, waits and backs up. As with AMCL,
`config/nav2_params.yaml` sets only what Porter needs.

The lifecycle manager starts only after the first `/odom` message, that is,
once Gazebo has loaded the world and spawned Porter. Started together with
everything else, it configured the Nav2 nodes while Gazebo was still loading,
and now and then a node's reply to the lifecycle manager was lost
(`failed to send response to /<node>/change_state (timeout)`), so Nav2 never
became active. This happened in 3 of 30 headless launches before the change
and in none of 30 after it; Nav2 is now ready about 3 s later.

| Setting | Choice | Reason |
|---|---|---|
| Global planner | NavFn, Dijkstra (`use_astar: false`) | NavFn's A* leaves parts of the potential undefined; extracting the longest route (office to charging room) exhausted its cycle limit and the goal aborted after 9 recoveries. Dijkstra reached all four goals without a recovery |
| `allow_unknown` | false | The saved map leaves the area behind the southern rack unknown |
| Controller | MPPI, differential-drive model | `vx` −0.1 to 0.5 m/s (the LiDAR is blind behind), `wz` ≤ 1.0 rad/s, accelerations ≤ 1.0 m/s² and 2.0 rad/s² to stay within the drive's 1.5 m/s² limit |
| Footprint | Circle, `robot_radius: 0.6` | Porter turns about its axle, near the rear of the body; no part of the body is more than 0.55 m from it. The circle covers every heading, so turning in place cannot clip an obstacle, and MPPI needs no footprint checks (control-rate warnings went from 3–4 per run to none) |
| Global costmap | Static map + LiDAR obstacle layer + inflation | The global planner must know unmapped obstacles too; see below |
| Obstacle layers | Local: 5 m × 5 m rolling window, 4 m marking range; global: 5 m | `max_obstacle_height: 2.0` per source; its default of 0 discarded every scan point (taken at 0.25 m), so an added pallet never reached any costmap and Porter drove into it |
| Inflation | Radius 1.0 m, scaling 3.0 | Keeps Porter centred in the 2.1 m aisles and 1.8 m doors |
| Goal tolerance | 0.2 m, 0.15 rad | See below |
| `enable_stamped_cmd_vel` | false | The bridge and teleop use `geometry_msgs/msg/Twist` |

The four stations were visited in order (S1, S2, S3, S4) from a fresh
simulation for each setting:

| Goal tolerance | Recoveries | S3 leg | Heading error at the goals |
|---|---|---|---|
| 0.25 m, 0.25 rad (default) | 0 | 40.5 s | 12.5–14.2° |
| 0.15 m, 0.1 rad | 10 | 89.7 s | 0.2–6.0° |
| 0.2 m, 0.15 rad (used) | 0 | 41.0 s | 1.4–8.6° |

With the final settings the legs took 19.5, 31.7, 43.4 and 53.0 s with no
recovery, and Porter's body never came closer than 0.45 m to a solid object.

### Avoiding the unmapped pallet

The pallet's default position, `(11.0, 1.5)`, is on Porter's path from S1 to
the office (S2). Leaving the S1 aisle, Porter heads diagonally across the open
floor east of the shelving towards the office door, and the pallet stands in
the middle of that line, about 4 m ahead when Porter leaves the aisle.

MPPI turns the robot away from the pallet as soon as the local costmap (updated
at 5 Hz) marks it; the global planner, replanning at 1 Hz, routes the path
around it. Leaving the pallet to the local costmap alone was tried first and
failed: the global plan ran through the pallet, and MPPI, which looks about
1.4 m ahead, drove up to it and found no way past, because every short detour
first moved away from the goal.

Full missions from a fresh simulation (simulation time):

| Pallet | Pallet in local costmap only | Pallet in both costmaps (used) |
|---|---|---|
| Added before the mission | S2 aborted after 9 recoveries, 109.1 s; Porter's body reached the pallet | S2 in 29.5 s (27.0 s without the pallet), no recovery, closest 0.45 m; 4 of 4 stations |
| Added 8 s into the mission | | S2 in 29.8 s, no recovery, closest 0.44 m; 4 of 4 stations |

Earlier tests with the pallet at `(2.5, 0)`, beside the path to S1, pointed the
same way: with a goal right behind the pallet the local-only setup aborted
after 9 recoveries (102 s wall-clock) while the used setup reached it in 16.5 s,
and a pallet that appeared 0.3 m in front of Porter cost one recovery.

### Limitations

- The 2D LiDAR scans a single plane 0.25 m above the floor. An obstacle that
  lies entirely above or below that plane, such as a box raised off the floor,
  never reaches a costmap and Porter drives into it.
- The 0.6 m circular footprint is wider than Porter (0.82 m across). Gaps
  narrower than about 1.2 m count as blocked even where Porter could drive
  straight through, for example the 1.10–1.40 m strip between the southern rack
  and the south wall. A polygon footprint with a footprint-aware planner (Smac
  Hybrid-A* or State Lattice) would allow it; the delivery routes do not need
  it, since doors are 1.8 m and aisles 2.1 m wide.

### Using it

RViz shows the map, both costmaps, the global plan, the local plan
(`Local plan (MPPI)`; tick `Candidate Trajectories` to see the sampled
trajectories), the footprint, the particle cloud and the AMCL pose. Send a goal
with **2D Goal Pose**; a goal inside the cyan band (within 0.6 m of an
obstacle) cannot be reached, since Porter's body would overlap the obstacle
there. To add the pallet while navigating (at `(11.0, 1.5)` unless `x:=` and
`y:=` are given):

```bash
ros2 launch porter_gazebo obstacle.launch.py
```

MPPI's optimal trajectory is also published on
`/controller_server/optimal_trajectory` as `nav_msgs/msg/Trajectory`, which RViz
cannot draw; the view uses the `visualize` marker array instead.

## Delivery mission

With `navigation.launch.py` running, start the mission in a second terminal:

```bash
ros2 launch porter_navigation delivery_mission.launch.py
```

`scripts/delivery_mission.py` sends one `NavigateToPose` goal per station
through Nav2's `navigate_to_pose` action, in the order of `route` in
`config/stations.yaml`. It waits for simulation time and an active
`bt_navigator` first, logs the remaining distance every 5 s, waits
`dwell_time` (3 s) at each reached station, moves on after a failed leg and
prints a summary. Ctrl+C cancels the current goal, so Porter stops.

```yaml
route: ["S1", "S2", "S3", "S4"]
stations:
  S1: [7.0, -1.0, 0.0]        # x, y in metres, heading in degrees (map frame)
```

The node uses its own action client rather than `nav2_simple_commander`:
`BasicNavigator.waitUntilNav2Active()` publishes `(0, 0, 0)` on `/initialpose`
before checking for an AMCL pose, which would reset localization if the mission
started anywhere but the spawn.

Two runs from a fresh simulation reached all four stations without a recovery
(simulation time, unloading excluded):

| Run | S1 | S2 | S3 | S4 |
|---|---|---|---|---|
| 1 | 16.4 s | 27.1 s | 36.9 s | 52.8 s |
| 2 | 16.5 s | 27.0 s | 37.3 s | 52.8 s |

Interrupting on the way to S2 canceled that goal (status `CANCELED`) and left
Porter at rest; a route naming a station without coordinates stops the node at
start-up with `stations.S9 must be [x, y, yaw in degrees]`.

If RViz shows no costmaps and the mission keeps logging `Waiting for Nav2 to
become active`, the Nav2 bring-up did not finish (see Navigation); a node
reports `inactive` in `ros2 lifecycle get`. Restart `navigation.launch.py`.

## Unmapped obstacles

Keep obstacles out of mapping. In a second sourced terminal, add the pallet
to an already running depot (normally the navigation session):

```bash
ros2 launch porter_gazebo obstacle.launch.py
```

The static loaded pallet is 0.8 by 0.6 by 0.5 m and intersects the LiDAR plane.
Its footprint is free in the saved map. At the default position `(11.0, 1.5)`
it stands on the route from S1 to the office, with about 1.9 m of open floor
between it and the office wall and open floor to the west; Porter still reaches
all four stations with it in place. Check a custom `x`/`y` against the robot,
shelves and intended route before the demo.

Add the optional yellow box crossing separately:

```bash
ros2 launch porter_gazebo moving_obstacle.launch.py
```

This simplified forklift obstacle follows `x = -1.2 m`, between `y = -2.0 m`
and `y = 3.5 m`, with small deviations while turning. Gazebo's installed
[TrajectoryFollower](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1TrajectoryFollower.html)
applies forces and torque to visit these world-frame waypoints in a loop.
The model uses linear drag from the Hydrodynamics system, with added mass
and Coriolis disabled: 8 N against 26.67 N s/m gives about 0.3 m/s. Gravity
is disabled and the box sits 2 cm above the floor to avoid ground friction;
this is a sensor/collision obstacle, not a forklift dynamics model. For the
optional moving-obstacle demo, integrate a return manoeuvre from S4 through
`(-1.2, 3.0)` so the paths intersect. The crossing clears again and avoids the
stationary spawn and default pallet. It does not detect or yield to a moving robot.

Both commands add models to the existing `depot` world and finish after
creation. They do not start another simulation or edit the saved map. Run
each once per session; fixed names and disabled automatic renaming prevent
duplicate obstacles. Closing the spawn terminal does not remove a model;
restarting the simulation restores the obstacle-free base world.

To pause/resume the crossing, send `true`/`false` to its Gazebo topic in a
terminal with the same `GZ_PARTITION` as the simulation:

```bash
gz topic -t /model/forklift/trajectory_follower/pause -m gz.msgs.Boolean -p 'data: true'
gz topic -t /model/forklift/trajectory_follower/pause -m gz.msgs.Boolean -p 'data: false'
```

![Post-map pallet at its first position (2.5, 0) and moving box in Gazebo](docs/obstacles_gazebo.png)

![Pallet at its first position detected in the isolated Nav2 obstacle-layer test](docs/obstacles_costmap.png)

The costmap image comes from an isolated `nav2_costmap_2d` test using the
actual `/scan`, odometry and TF, with obstacle and inflation layers in `odom`.
The pallet front was detected about 1.59 m from the LiDAR and marked occupied;
the saved map and base world remained byte-for-byte unchanged. This checks
obstacle sensing, not autonomous avoidance; the navigation tests are under
[Avoiding the unmapped pallet](#avoiding-the-unmapped-pallet).
Over 110 simulated seconds, the moving box crossed `y = 1.5 m` four times,
stayed within 0.06 m of the intended x coordinate and reached at most 0.30 m/s.
Conservative bounding circles left at least 0.097 m between it and the robot
at the spawn, and 2.745 m to the pallet at its first position `(2.5, 0)`.
These measurements cover the scripted crossing with a stationary robot.
After rotating Porter to face the crossing, LiDAR and the isolated costmap
also detected the moving box. Pause/resume commands stopped and restarted it.

With navigation running and the box crossing, the delivery mission reached all
four stations without a recovery (16.5, 26.9, 37.0 and 52.9 s); the box came no
closer than 0.60 m to Porter's body, while Porter waited at the spawn. The lane
crosses no delivery route, so this run shows that the box does not disturb the
mission, not that Porter avoids a moving obstacle. A goal beyond the lane is
not possible: the 1.1–1.5 m between the lane and the west wall piers is
narrower than Porter's 1.2 m circle, and the box does not yield to the robot.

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
