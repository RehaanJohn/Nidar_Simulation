#!/usr/bin/env bash
# Usage: start.sh [world] [spawn pose]; GARUDANEX_DETACH=1 for batch/headless.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/env.sh"
WORLD="${1:-garudanex_facility}"
SPAWN="${2:-0,0,0.15,0,0,0}"
[ "$WORLD" != garudanex_warehouse_hq ] || SPAWN="${2:-0,4,0.15,0,0,0}"
if [ "$WORLD" = nidar_airmouse ]; then
  SPAWN="${2:--6.9925,-7.8048,0.15,0,0,1.570796}"
  ACTOR_ASSETS="${AIRMOUSE_ACTOR_ASSETS:-/usr/share/gazebo-11/media/models}"
  [ -r "$ACTOR_ASSETS/stand.dae" ] || { echo 'Install gazebo-common or set AIRMOUSE_ACTOR_ASSETS to a directory containing stand.dae'; exit 1; }
  export IGN_GAZEBO_RESOURCE_PATH="$ACTOR_ASSETS:$IGN_GAZEBO_RESOURCE_PATH"
  export IGN_FILE_PATH="$ACTOR_ASSETS:${IGN_FILE_PATH:-}"
fi
for cmd in tmux ign python3; do
  command -v "$cmd" >/dev/null || { echo "Missing prerequisite: $cmd"; exit 1; }
done
[ -f "$GARUDANEX_WS/install/setup.bash" ] || { echo 'Build the workspace first'; exit 1; }
[ -x "$MICRO_XRCE_AGENT" ] || { echo 'Run tools/bootstrap_fortress.sh first'; exit 1; }
ign gazebo --versions | grep -q '^6\.' || { echo 'Fortress 6 required'; exit 1; }
set +u
source /opt/ros/humble/setup.bash
source "$GARUDANEX_WS/install/setup.bash"
set -u
for pkg in pointcloud_to_laserscan octomap_server slam_toolbox garudanex_bridge; do
  ros2 pkg prefix "$pkg" >/dev/null || { echo "Missing ROS package: $pkg"; exit 1; }
done
[ -f "$PX4_DIR/Tools/simulation/gz/worlds/$WORLD.sdf" ] || { echo "Unknown world: $WORLD (run setup_px4.sh)"; exit 1; }
[ -x "$PX4_DIR/build/px4_sitl_default/bin/px4" ] || { echo 'Build isolated PX4 first'; exit 1; }
"$HERE/stop.sh"
# PX4 v1.14 only forwards the pose when spawning an explicit Gazebo model.
export PX4_GZ_MODEL=x500_lidar_2d PX4_GZ_WORLD="$WORLD" PX4_GZ_MODEL_POSE="$SPAWN"
# Explicit paths passed as arguments keep whitespace safe.
printf -v px4cmd '%q ' "$HERE/run_window.sh" px4 bash -c 'set -e; cd "$PX4_DIR"; exec make px4_sitl gz_x500_lidar_2d'
tmux -L garudanex new-session -d -s garudanex -n px4 "$px4cmd"
printf -v roscmd '%q ' "$HERE/run_window.sh" ros bash -c 'set -e; cd "$GARUDANEX_WS"; python3 tools/wait_ready.py clock-gz --timeout 90; exec ros2 launch garudanex_bringup garudanex_sitl.launch.py world:="$PX4_GZ_WORLD"'
tmux -L garudanex new-window -t garudanex -n ros "$roscmd"
printf -v shellcmd '%q ' bash -c 'set -e; cd "$GARUDANEX_WS"; set +u
source /opt/ros/humble/setup.bash; source install/setup.bash; exec bash'
tmux -L garudanex new-window -t garudanex -n shell "$shellcmd"
if [ "${GARUDANEX_RVIZ:-1}" = 1 ]; then
  printf -v rvizcmd '%q ' "$HERE/run_window.sh" rviz bash -c 'set -e; cd "$GARUDANEX_WS"; python3 tools/wait_ready.py sensors --timeout 120; exec rviz2 -d src/garudanex_description/rviz/garudanex.rviz --ros-args -p use_sim_time:=true'
  tmux -L garudanex new-window -t garudanex -n rviz "$rvizcmd"
fi
echo "GarudaNEX started: $WORLD. Attach: tmux -L garudanex attach -t garudanex"
[ "${GARUDANEX_DETACH:-0}" = 1 ] || exec tmux -L garudanex attach -t garudanex
