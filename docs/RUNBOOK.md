# Humble / Fortress operating runbook

Run commands from the repository root. Ubuntu 22.04, ROS 2 Humble and Gazebo
Fortress 6 are required. The PX4 v1.14 compatibility patch and dependency pins
are maintained in this repository; your other PX4 checkout is not used.

## Install and build

```bash
sudo apt-get install git cmake ninja-build build-essential tmux ignition-fortress \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-yaml \
  ros-humble-ros-gz-bridge ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-nav2-mppi-controller ros-humble-nav2-collision-monitor \
  ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan \
  ros-humble-octomap-server ros-humble-xacro ros-humble-rviz2
source /opt/ros/humble/setup.bash
bash tools/bootstrap_fortress.sh
bash setup_px4.sh
# PX4's normal Ubuntu build prerequisites are also required. If missing,
# install the Python requirements from the pinned PX4 checkout.
rosdep install --from-paths src .deps/px4_msgs --ignore-src -r -y
colcon build --base-paths src .deps/px4_msgs
source install/setup.bash
```

`dependencies.lock.json` pins PX4, its matching messages and DDS Agent.
PX4's own submodules remain pinned by its commit. `.deps/` is local and ignored.
The bootstrap refuses a checkout at a different revision. Set `PX4_DIR` to an
isolated checkout at the pinned revision, or `GARUDANEX_WS` to this workspace,
to override defaults. `MICRO_XRCE_AGENT` overrides the agent executable.
Do not source another workspace containing different `px4_msgs` definitions.

## Terminal 1: simulation and flight entry

```bash
bash src/garudanex_bringup/scripts/start.sh garudanex_facility
```

The dedicated tmux server is `garudanex`. Window `px4` contains its console,
`ros` contains bridges, perception and SLAM; `shell` is a sourced terminal.
The default world uses local primitive geometry. `garudanex_warehouse_hq`
additionally downloads MovAi models from Gazebo Fuel on first use.

In the PX4 console:

```text
param set MIS_TAKEOFF_ALT 1.5
commander takeoff
# Wait until airborne, then:
commander mode offboard
```
Rehaan@20066625

Arming and flight mode changes are explicit operator actions. The bridge holds
1.5 m altitude; vertical Twist commands are ignored. Automatic explorer landing
is unsupported. Use `commander land` after the run.

For headless startup without attaching:

```bash
HEADLESS=1 GARUDANEX_RVIZ=0 GARUDANEX_DETACH=1 \
  bash src/garudanex_bringup/scripts/start.sh garudanex_facility
# Attach later:
tmux -L garudanex attach -t garudanex
```

## Terminal 2: navigation

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
bash src/garudanex_bringup/scripts/check.sh flight 90
ros2 launch garudanex_navigation navigation.launch.py
```

Launch navigation once. Its lifecycle manager activates all eight servers.
The command chain is `/cmd_vel_nav` → velocity smoother → `/cmd_vel_smoothed`
→ collision monitor → `/cmd_vel` → PX4. Manual square flights and explorer
bootstrap/recovery commands also use `/cmd_vel_nav` and require this chain.

## Terminals 3 and 4: recorder and exploration

Source ROS and `install/setup.bash` in each terminal. Use the same `RUN` path:

```bash
export RUN="$PWD/results/run_$(date +%m%d_%H%M)"
mkdir -p "$RUN"
python3 tools/wait_ready.py navigation --timeout 90
ros2 run garudanex_explore run_recorder --ros-args \
  -p use_sim_time:=true -p results_dir:="$RUN"
```

```bash
# Set RUN to the directory printed/used in terminal 3.
ros2 run garudanex_explore smart_explorer --ros-args \
  -p use_sim_time:=true -p results_dir:="$RUN"
```

Each explorer readiness gate waits at most 60 s for its action server, map or
cruise altitude. `readiness_timeout` configures that limit; `climb_speed` was
removed. `land_on_finish=true` now fails with an explicit unsupported-operation
error.
It saves the occupancy map and summary, attempts return to its recorded home,
and holds altitude. Ctrl-C also attempts to save and return home; allow that
cleanup to finish. Stop the recorder afterward to write its final summary.

`mission_executor` remains available for YAML waypoint routes; it requires
armed/offboard PX4 status and fresh SLAM transforms.

## Checks and cleanup

```bash
python3 tools/ci_validate.py
python3 -m unittest discover -s tools/tests -v
colcon test --packages-select garudanex_bridge
colcon test-result --verbose
ros2 topic info /scan                # exactly one publisher
ros2 topic info /points_raw          # full 16-ring cloud
ros2 topic info /octomap_binary
```

Land through PX4 before stopping a run. Stop Nav2, recorder and explorer in their
terminals, then:

```bash
bash src/garudanex_bringup/scripts/stop.sh
```

Cleanup targets only registered process trees, their dedicated pane process
groups, and the dedicated tmux session.
Restart simulation between runs so each starts with a fresh map. The batch tool
uses the same isolated session and waits for manual flight entry on each run.

## Interpretation of results

The 3D cloud feeds OctoMap; Nav2 uses the flattened scan. This is planar
navigation, not full 3D obstacle avoidance. The pinned PX4 baseline retains its
simulated estimator sensors; a working simulation does not establish real-world
GPS-denied flight capability. LiDAR-derived contact samples are not independent
collision evidence, particularly below the scan's minimum range.

See [migration validation](MIGRATION_VALIDATION.md) for observed results and
remaining validation limits. Previous README charts describe the original
Jazzy/Harmonic run and must not be used as Humble/Fortress measurements.
