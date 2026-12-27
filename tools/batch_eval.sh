#!/usr/bin/env bash
# Batch exploration after manual flight entry for each run.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$ROOT/src/garudanex_bringup/scripts/env.sh"
set +u
source /opt/ros/humble/setup.bash
source "$GARUDANEX_WS/install/setup.bash"
set -u
BATCH="$GARUDANEX_WS/results/batch_$(date +%m%d_%H%M)"
mkdir -p "$BATCH"
trap 'bash "$ROOT/src/garudanex_bringup/scripts/stop.sh"' EXIT
for ((i=1;i<=${1:-1};i++)); do
  RUN="$BATCH/run$i"
  mkdir -p "$RUN"
  GARUDANEX_DETACH=1 bash "$ROOT/src/garudanex_bringup/scripts/start.sh" garudanex_facility
  echo 'Enter commander takeoff, then commander mode offboard in the PX4 pane.'
  python3 "$ROOT/tools/wait_ready.py" flight --timeout 180
  printf -v navcmd '%q ' "$ROOT/src/garudanex_bringup/scripts/run_window.sh" nav ros2 launch garudanex_navigation navigation.launch.py
  tmux -L garudanex new-window -t garudanex -n nav "$navcmd"
  python3 "$ROOT/tools/wait_ready.py" navigation --timeout 90
  printf -v reccmd '%q ' "$ROOT/src/garudanex_bringup/scripts/run_window.sh" recorder ros2 run garudanex_explore run_recorder --ros-args -p use_sim_time:=true -p results_dir:="$RUN"
  tmux -L garudanex new-window -t garudanex -n recorder "$reccmd"
  timeout --signal=INT --kill-after=150 "${2:-2400}" ros2 run garudanex_explore smart_explorer --ros-args -p use_sim_time:=true -p results_dir:="$RUN" > "$RUN/explorer.log" 2>&1 || status=$?
  bash "$ROOT/src/garudanex_bringup/scripts/stop.sh"
done
