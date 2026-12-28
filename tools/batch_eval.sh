#!/usr/bin/env bash
# Batch exploration after manual flight entry for each run.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/src/typhon_bringup/scripts/env.sh"
set +u
source /opt/ros/humble/setup.bash
source "$TYPHON_WS/install/setup.bash"
set -u
BATCH="$TYPHON_WS/results/batch_$(date +%m%d_%H%M)"
mkdir -p "$BATCH"
trap 'bash "$ROOT/src/typhon_bringup/scripts/stop.sh"' EXIT
for ((i=1;i<=${1:-1};i++)); do
  RUN="$BATCH/run$i"
  mkdir -p "$RUN"
  TYPHON_DETACH=1 bash "$ROOT/src/typhon_bringup/scripts/start.sh" typhon_facility
  echo 'Enter commander takeoff, then commander mode offboard in the PX4 pane.'
  python3 "$ROOT/tools/wait_ready.py" flight --timeout 180
  printf -v navcmd '%q ' "$ROOT/src/typhon_bringup/scripts/run_window.sh" nav ros2 launch typhon_navigation navigation.launch.py
  tmux -L typhon new-window -t typhon -n nav "$navcmd"
  python3 "$ROOT/tools/wait_ready.py" navigation --timeout 90
  printf -v reccmd '%q ' "$ROOT/src/typhon_bringup/scripts/run_window.sh" recorder ros2 run typhon_explore run_recorder --ros-args -p use_sim_time:=true -p results_dir:="$RUN"
  tmux -L typhon new-window -t typhon -n recorder "$reccmd"
  timeout --signal=INT --kill-after=150 "${2:-2400}" ros2 run typhon_explore smart_explorer --ros-args -p use_sim_time:=true -p results_dir:="$RUN" > "$RUN/explorer.log" 2>&1 || status=$?
  bash "$ROOT/src/typhon_bringup/scripts/stop.sh"
done
