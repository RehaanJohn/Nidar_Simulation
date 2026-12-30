# AirMouse search and rescue in simulation

Use a fresh Ubuntu terminal. The launcher selects the generated
`nidar_airmouse` world, starts a private tmux server, Gazebo Fortress,
PX4 SITL, ROS 2 Humble, RViz and Mission Planner. Start leaves PX4 disarmed.

```bash
cd ~/Nidar/Nidar_Simulation
tools/desktop.sh start
tools/desktop.sh status
```

1. In Mission Planner click **Connect** with **UDP 14659** (system 10).
   Under **Simulation**, click **Connect ROS 2** with `/odom`, `/map`
   and `base_footprint`. Open **GNSS-DENIED → Live ROS map**.
   The separate Gazebo Iris and built-in simulator controls start other profiles.
2. Allow the detector to warm up. Check for a fresh map, pose and
   `.runtime/sar-desktop/current/detections.json`. Mission status starts
   when the mission process starts. Keep the desktop running throughout.
3. Only when ready to arm and fly the simulated vehicle, run the following.

```bash
tools/desktop.sh mission
tools/desktop.sh status
```

The mission command starts automatic takeoff, entry, search and return.
If the estimator check fails before the mission window opens, inspect
`px4.log` and `localization.log` and wait for external XY fusion.
Each session allows one mission. Use `tools/desktop.sh attach` to see the
windows, then Ctrl+B followed by D to detach. No separate smart_explorer,
Nav2 goals, PX4 arming commands or other flight controller are needed.

- Use `tools/desktop.sh return` to request a partial return. The request
  stays latched for this session. Monitor the actual phase and PX4 status.
- After landing and disarming, run `tools/desktop.sh stop`. This terminates
  the private simulation stack. It does not command a landing.
- To run a separate headless simulation use `tools/airmouse.sh` with the
  same subcommands in a fresh shell. Test uses instance 8, domain 104,
  XRCE 8896 and UDP 14658. Desktop uses instance 9, domain 105, XRCE 8897
  and UDP 14659. Use only on a simulation host with these ports and domains
  reserved. Keep hardware disconnected.

## Mission and evidence

The pad is the local origin. Positive Y points through the entrance. Only
the boundary, pad and entrance geometry are preloaded. The controller uses
IMU-assisted laser odometry, downward ranging with a short barometric
fallback, and live scans. A local fence restricts search goals and checks
predicted motion. The gate corridor is enabled only during pad transit.
SLAM Toolbox publishes the display map. The SAR controller plans directly
on its own live occupancy grid to keep a single writer of PX4 setpoints.
Estimation drift, contact, and failsafes can still cause boundary violations.

YOLO11n person detections are associated with time-aligned laser ranges
and odometry. Three observations within five processed frames confirm a
track. Markers are spatial estimates. Close people can merge and drift can
produce duplicates. Hover over a confirmed ID in Mission Planner for the
saved image path. Six confirmations trigger return. Search exhaustion,
lost camera, repeated stalls or the return reserve can trigger a partial
return. The reserve uses the lesser of the reported battery and a simulated
1200 s discharge estimate, allows 1.4 times travel time at 0.14 m/s plus
35 s and keeps a 20% margin. No separate mission deadline is set.
Blocked return or lost localization can force an emergency landing or
PX4 failsafe. Check the logs even when the mission reports completion.

Each run has its own directory under `results/`. Inspect the last desktop
run with the following commands. Replace `sar-desktop` with `sar-test`
for a headless flight.

```bash
run=$(readlink -f .runtime/sar-desktop/current)
cat "$run/mission_summary.json"
ls "$run/evidence"
python3 tools/evaluate_sar.py "$run"/log/*/*.ulg
```

The directory contains the raw and annotated best camera frames, trajectory
CSV, component logs, PX4 ULog and the final search grid in PGM/YAML format
in the launch frame. The offline evaluator needs pyulog and SciPy. It checks
airborne centre positions, gate crossings, estimator flags, disarm and pad
error. It matches confirmed positions to distinct simulated people within
0.75 m. Inspect the images for false positives. Only the evaluator and
simulator fixtures read actor truth.

## Local setup and regression checks

The local machine uses an ignored `.runtime/paths.sh`. On a new installation
build the pinned Fortress PX4 with the AirMouse camera model, PX4 messages,
Micro XRCE Agent, ROS packages and Linux Mission Planner binary. Provide
Gazebo Classic's stand.dae asset at /usr/share/gazebo-11/media/models,
tmux, ROS Gazebo bridges, SLAM Toolbox, OpenCV, NumPy and SciPy.
Set the following variables in the paths file to match the installation.

- PX4_DIR points to the patched checkout containing build/px4_sitl_default.
- MICRO_XRCE_AGENT and SAR_PLANNER are paths to the executables.
- SAR_INSTALL points to the colcon install prefix, defaulting to install.
- SAR_PYTHON points to a separate Python environment with Ultralytics.
  SAR_WEIGHTS points to yolo11n.pt. See [camera benchmark](camera_benchmark.md).

The historical GarudaNEX baseline at eea8bae used a different facility.
Its navigation and bridge tuning are retained byte-for-byte in the two
facility.yaml profiles. The explorer has since gained costmap and flight
health checks. Its [Humble trial](MIGRATION_VALIDATION.md) recorded 33
goals and a return timeout. It did not test this 15 m maze. The original
unbounded frontier search could select exterior free space through the
entrance. The new mission uses the local boundary and explicit entry phase.

```bash
source tools/airmouse_env.sh
python3 tools/ci_validate.py
python3 -m unittest discover -s tools/tests
colcon test --build-base build/sar --install-base install/sar --packages-select typhon_bridge
colcon test-result --test-result-base build/sar --verbose
```

[Logged partial flight](sar_partial_run.json) on 8e13842 reached 3.54 m
inside, confirmed one person and returned through the entrance. The
subsequent search changes require separate validation. The ten
[entrance trials](sar_entry_runs.jsonl) only test entry and return.

## Remaining validation issue

In the [72badb6 test flight](sar_turn_run.json), the drone entered, confirmed
one person and ran out of reachable viewpoints. Replaying paired scans and
odometry near simulation second 132 showed occupied cells about 0.80 m
apart beside that person. The planner requires 0.412 m on each side
of the centre and checks the full route. A 2.5 cm grid and pose errors
limit the accuracy of this measurement. It describes the observed map at
cruise altitude, not a survey of the physical opening.

The full six-person objective is unverified. For the next test, compare
raw point-cloud slices at the rotor and landing-gear heights with the
flattened scan before changing the flight envelope. Keep camera evidence
and the return path checks enabled. Do not infer success from the static
camera benchmark or from a landing alone.
