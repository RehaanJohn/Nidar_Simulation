# GarudaNEX

Nidar_Simulation carries the Humble/Fortress port of [GarudaNEX](https://github.com/princepatel51204-dot/GarudaNEX).

[![build](https://github.com/princepatel51204-dot/GarudaNEX/actions/workflows/build.yml/badge.svg)](https://github.com/princepatel51204-dot/GarudaNEX/actions/workflows/build.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)
![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E)
![PX4 v1.14 + Fortress patch](https://img.shields.io/badge/PX4-v1.14-1E88E5)

Autonomous GPS-denied exploration for a quadrotor UAV - ROS 2 Humble, PX4 SITL,
Gazebo Fortress. The explorer is given no map or waypoints.
After manual flight entry, it builds a 2D occupancy map and a 3D octree of a 60 x 40 m
multi-zone facility, and decides where to fly next by maximising expected
information gain per unit of traversal cost.

## Historical demo — Jazzy/Harmonic

[![Watch the run](docs/images/fig_trajectory.png)](https://drive.google.com/file/d/1JNC1zzmyb7lha-aQv7NykxdP3TNV22g3/view?usp=sharing)

**[Watch the full autonomous run](https://drive.google.com/file/d/1JNC1zzmyb7lha-aQv7NykxdP3TNV22g3/view?usp=sharing)** - take-off, frontier selection, 3D mapping,
obstacle avoidance and return-to-home. No map, no waypoints, no operator input.

## Historical results — original Jazzy/Harmonic run

| Metric | Value |
|---|---|
| Environment | 60 x 40 m GPS-denied facility, 76 obstacle links |
| Map produced | 64.9 x 46.8 m, 2131 m2 free space, 74.5% cells known |
| Distance flown | 671 m, fully autonomous |
| Duration | 33.9 min |
| Goals reached | 58 / 78 (74.4%) |
| Dead-ends auto-retired | 12 |
| Zones retired by coverage memory | 51 |
| Stuck recoveries needed | 0 |
| Peak speed | 2.64 m/s |
| Closest obstacle approach | 0.55 m (LiDAR range_min) |
| Collisions | 0 |
| Human input after launch | none |

![Coverage growth](docs/images/fig_coverage.png)
![Obstacle clearance](docs/images/fig_clearance.png)

## Why a 3D LiDAR

The stack flattens a 16-ring 3D scan into a 2D LaserScan for SLAM, but keeps the
full cloud for the 3D octree. Measured against the world's
own collision geometry:

| Sensor | Detected | Missed |
|---|---|---|
| Single 2D slice at cruise altitude | 62 / 76 (81.6%) | 14 (18.4%) |
| 16-ring 3D LiDAR | 76 / 76 (100%) | 0 |

Every missed obstacle is a pallet spanning 0.00-1.10 m, entirely below the
1.25-1.75 m scan band. A 2D-only drone at cruise altitude is blind to them.

![2D vs 3D](docs/images/fig_2d_vs_3d.png)

## Exploration policy

Naive frontier exploration picks the nearest frontier by Euclidean distance.
In a partitioned facility a frontier 3 m away through a wall outranks one 5 m
away down an open aisle, so the planner thrashes. Each frontier cluster is
scored as:

    utility = w_gain*gain - w_path*path + zone_bonus - w_turn*turn

- gain: unknown cells inside the sensor footprint, O(1) per candidate via a
  summed-area table over the unknown mask
- path: actual traversal length from Nav2 ComputePathToPose, not a straight line
- turn: heading-change penalty, producing smooth sweeps instead of zig-zag
- zone_bonus: favours the robot's current 12 m zone, finishing a region first

Three behaviours prevent stalling: goal commitment with 20% hysteresis; early
re-plan when a target's gain collapses below 35% of its selection value; and
information-based blacklisting, retiring goals that succeed but grow the map by
under 1000 cells - the only thing that kills unresolvable-frontier ping-pong.

## Architecture

    Gazebo Fortress -> gz_bridge -> /points_raw (PointCloud2)
        |-> pointcloud_to_laserscan -> /scan -> slam_toolbox -> /map
        |-> octomap_server -> /octomap_binary (3D)

    PX4 SITL --uXRCE-DDS--> odometry_bridge -> /odom + TF

    /map + /scan + TF -> Nav2 (NavFn + MPPI) -> /cmd_vel -> PX4 offboard

    smart_explorer -> NavigateToPose / ComputePathToPose -> Nav2
    run_recorder   -> metrics.csv + summary JSON

Seven ROS 2 packages: garudanex_sim, garudanex_bridge, garudanex_navigation,
garudanex_explore, garudanex_mission, garudanex_bringup, garudanex_description.

## Quickstart

Ubuntu 22.04, ROS 2 Humble and Gazebo Fortress 6 are the supported target.
Use the separate, pinned PX4 checkout created by the bootstrap:

```bash
source /opt/ros/humble/setup.bash
bash tools/bootstrap_fortress.sh
bash setup_px4.sh
colcon build --base-paths src .deps/px4_msgs
source install/setup.bash
bash src/garudanex_bringup/scripts/start.sh garudanex_facility
```

Then take off and enter offboard mode in PX4, launch navigation with
`ros2 launch garudanex_navigation navigation.launch.py`, and start the recorder
and explorer. Full prerequisites, readiness gates and commands are in
[docs/RUNBOOK.md](docs/RUNBOOK.md).

Nav2 uses the planar scan for avoidance; the full cloud feeds 3D mapping.
Arming, takeoff, offboard entry and landing are explicit PX4 console actions.
[Migration validation](docs/MIGRATION_VALIDATION.md) distinguishes current
measurements from the historical demonstration below.

## NIDAR AirMouse maze

The `nidar_airmouse` world follows the Figure 2 floor plan with six 2 × 2 m
survivor areas, a 15 × 15 m footprint and 2.4384 m (8 ft) clearance under the net.
The only opening is on the south wall at the southwest corner. The aircraft
starts facing north on the 2 × 2 ft pad at (-6.9925, -7.8048) m.
S1 stands slightly farther inside its room to keep the entrance route open.

![AirMouse floor plan with numbered survivors and green launch pad](src/garudanex_sim/docs/airmouse_floorplan.png)

After installing the Humble/Fortress prerequisites in the [runbook](docs/RUNBOOK.md),
install the `gazebo-common` package for its standing human mesh, then run from
the repo root:

```bash
bash setup_px4.sh
colcon build --base-paths src .deps/px4_msgs --packages-select garudanex_sim garudanex_bringup
bash src/garudanex_bringup/scripts/start.sh nidar_airmouse
```

If the standing mesh is already installed elsewhere, set
`AIRMOUSE_ACTOR_ASSETS` to the directory containing `stand.dae`.
The forward RGB camera publishes 640 × 480 images on `/airmouse/camera/image`
for a person detector. Six stationary human figures occupy distinct rooms.
Open the camera in another terminal from the checkout root with
`bash src/garudanex_bringup/scripts/view_camera.sh`. The viewer clears Snap GTK
module paths in its own process.

Run `python3 src/garudanex_sim/tools/gen_airmouse.py --seed 42` to vary the
positions inside the marked areas before startup. Omit `--seed 42` to restore
the reference placements.

The reference allows 5 minutes for setup and 30 minutes for flight. The world
defines the route back to the launch pad. Flight timing and landing are managed
by the mission operator.

## Measurement methodology

run_recorder is a standalone node, independent of the explorer, sampling at 1 Hz:
pose from TF, cumulative path length, speed, closest LiDAR return, and grid
statistics. It writes metrics.csv incrementally and rewrites its summary every
10 samples, so an interrupted run still yields valid data. Scan clearance is a limited proxy; the 0.55 m scan cutoff prevents it from
independently establishing collision-free flight.

## Continuous integration

The Ubuntu 22.04/Humble workflow builds the workspace and runs compatibility
and bridge tests. `tools/ci_validate.py` runs on every push. Beyond syntax and manifest checks it
enforces configuration invariants that were each discovered the hard way:

| Guard | Why |
|---|---|
| inflation_radius > robot_radius | below this MPPI has no cost gradient and the drone clips walls |
| GridBased.allow_unknown is false | otherwise the planner routes through unmapped space into sealed rooms |
| FollowPath.vx_max <= 1.5 | 1.8 m/s caused wall contact in 1.6 m doorways |
| motion_model is Omni | a multirotor is not differential-drive |
| robot_base_frame is base_footprint | the planar projection Nav2 and slam_toolbox require |

## Known limitations

- 72.6% goal success; most failures are long-range goals over 30 m
- Coverage plateaus at 75.4%; the remainder is deliberately sealed rooms
- SLAM is 2D; the 3D octree uses the same poses and is not separately optimised

## Debugging notes

docs/debugging.md documents 16 failure classes where every health check reported
green and nothing worked.
