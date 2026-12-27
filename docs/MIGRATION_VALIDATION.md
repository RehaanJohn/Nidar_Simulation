# Humble / Fortress migration validation

Validated locally on Ubuntu 22.04 with ROS 2 Humble and Gazebo Fortress 6.18.0.
PX4, px4_msgs and DDS Agent revisions are recorded in `dependencies.lock.json`.
The separate PX4 checkout uses `patches/px4-v1.14.0-fortress.patch`; the user's
existing PX4 checkout and Harmonic installation were preserved.

## Build and compatibility checks

- All eight workspace packages built: seven GarudaNEX packages plus px4_msgs.
- Eight C++ tests passed, including seven coordinate-transform tests and
  legacy/versioned PX4 topic naming.
- Four Python tests passed against installed Humble plugin exports, action
  result interfaces, sensor/world configuration and scoped shutdown. The
  shutdown test verifies orphan cleanup while preserving an unrelated process.
- Python syntax, XML/SDF parsing, navigation invariants, shell syntax and
  `git diff --check` passed. The PX4 patch passes reverse-application checking.
- The five message schemas used by the flight bridges match the pinned PX4
  definitions: odometry, local position, status, offboard mode and setpoints.

## Simulation and navigation

- Isolated PX4 v1.14 SITL compiled and ran against Fortress transport 11.
- Valid PX4 odometry, explicit arming/takeoff, offboard entry and hover verified.
  A 15-second hover probe collected 1,867 samples at 1.43–1.56 m altitude.
- Low-speed forward and lateral commands produced the expected directions.
  Positive ROS yaw produced decreasing NED heading; horizontal speed settled
  below 0.01 m/s after command publication stopped.
- A full 360×16 cloud (5,760 points) was published in `lidar_link`; exactly one
  node published `/scan`. OctoMap produced 206,078 bytes at 0.15 m resolution
  in `map` after the exploration run.
- SLAM mapping and all eight Nav2 lifecycle servers became ready.
- A three-metre NavigateToPose goal succeeded. Goal cancellation and a
  one-second wait recovery action succeeded.
- Runtime graph inspection confirmed controller/recovery outputs feed only the
  velocity smoother, then the collision monitor, then the PX4 velocity bridge.
- Clean restart exercised the same launch scripts. Final shutdown left no
  simulator processes from the main validation run.

The Humble TF race was fixed by sending the footprint transform before the
base-link transform in one TF message. Startup cleanup was corrected to remove
Gazebo processes reparented by the PX4 initialization shell.

## Autonomous facility run

The explorer received no map or waypoints. Flight entry was performed explicitly
through PX4 after its preflight-ready flag became true. The run was interrupted
after eleven minutes to exercise map saving and return-home handling.

| Measurement | Observed |
|---|---:|
| Explorer duration before cleanup | 649.9 s |
| Goals reached / failed | 33 / 2 |
| Completed memory zones | 24 |
| Stuck recoveries | 0 |
| Recorder duration including cleanup | 737.1 s |
| Recorded travel distance | 349.88 m |
| Initial → final known cells | 0.90% → 63.72% |
| Final mapped free area | 1,284.3 m² |
| Recorded maximum speed | 0.90 m/s |

Map image/YAML, CSV, logs and both summaries are preserved locally under
`results/humble_fortress_validation/` (ignored run artifacts). The compact,
tracked results are in [humble_fortress_validation.json](humble_fortress_validation.json).

Return home was attempted but exceeded the existing 75-second goal timeout;
the goal was canceled and the drone held altitude. Landing was then commanded
through PX4. This run demonstrates a return-home attempt, not a successful
return. NavFn also logged map-boundary errors during dynamic map expansion;
exploration continued and subsequently reached more goals.

The recorder's zero contact samples do not independently establish zero
collisions: its threshold lies below the flattened scan's minimum range.
Historical Jazzy/Harmonic charts in the README are separate measurements.

## World coverage

The facility, polished facility and primitive warehouse loaded in isolated
headless Fortress servers and exited successfully after five simulation steps.
The optional photoreal warehouse depends on external Gazebo Fuel assets;
two bounded load attempts timed out, including a retry with a valid local
Fuel cache. Its XML parses, but complete runtime validation
requires successful download and loading of those assets.

## Remaining limits

- Return-home completion beyond the existing goal timeout is not guaranteed.
- This is fixed-altitude planar navigation with a separate 3D map, not a 3D
  flight planner or point-cloud-driven Nav2 avoidance system.
- The baseline retains PX4's simulated estimator sensors; real-world
  GPS-denied flight was not tested.
- GitHub Actions was updated for Humble build/compatibility checks but has
  not been run remotely in this session.
