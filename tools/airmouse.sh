#!/usr/bin/env bash
set -eo pipefail
source "$(dirname "$0")/airmouse_env.sh"
cd "$TYPHON_WS"
mux() { tmux -S "$SAR_BASE/server" "$@"; }
window() {
    local name=$1
    shift
    printf -v cmd '%q ' "$@"
    printf -v shell '%q ' bash -c "cd \"\$SAR_RUN\"; set -o pipefail; $cmd 2>&1 | tee $name.log"
    if mux has-session -t sar 2>/dev/null; then
        mux new-window -dt sar -n "$name" "$shell"
    else
        mux new-session -ds sar -n "$name" "$shell"
    fi
}
case "${1:-}" in
 stop)
    for w in $(mux list-windows -t sar -F '#W' 2>/dev/null); do
        mux send-keys -t "sar:$w" C-c || true
    done
    sleep 3
    mux kill-session -t sar 2>/dev/null || true
    exit ;;
 mission)
    mux has-session -t sar
    export SAR_RUN="$(readlink -f "$SAR_BASE/current")"
    [[ -d "$SAR_RUN" && ! -f "$SAR_RUN/mission.log" ]] || { echo "Start a fresh session"; exit 1; }
    python3 tools/sar_check.py
    window mission python3 -u -m typhon_mission.sar --ros-args -p use_sim_time:=true
    exit ;;
 attach) exec tmux -S "$SAR_BASE/server" attach -t sar ;;
 start) ;;
 *) echo 'Usage: tools/airmouse.sh start|mission|attach|stop' >&2; exit 2 ;;
esac
mkdir -p "$SAR_BASE" results
if mux has-session -t sar 2>/dev/null || grep -q "/tmp/px4-sock-$SAR_INSTANCE$" /proc/net/unix; then
    echo 'Instance already present. Inspect before restarting.' >&2; exit 1
fi
[[ -x "$SAR_PYTHON" && -r "$SAR_WEIGHTS" ]] || { echo "Set SAR_PYTHON and SAR_WEIGHTS" >&2; exit 1; }
[[ -x "$MICRO_XRCE_AGENT" && -x "$SAR_BUILD/bin/px4" && -r /usr/share/gazebo-11/media/models/stand.dae ]]
export SAR_RUN="$(mktemp -d "$TYPHON_WS/results/sar-$(date +%Y%m%d-%H%M%S)-XXXX")"
export ROS_LOG_DIR="$SAR_RUN/ros"
ln -sfn "$SAR_RUN" "$SAR_BASE/current"
python3 tools/prepare_sar.py
window agent "$MICRO_XRCE_AGENT" udp4 -p "$PX4_UXRCE_DDS_PORT"
window gazebo ign gazebo -r -s "$SAR_RUN/nidar_airmouse.sdf"
python3 tools/wait_ready.py clock-gz --timeout 45
window px4 "$SAR_BUILD/bin/px4" -i "$SAR_INSTANCE" -s etc/init.d-posix/rcS
window sensors ros2 launch typhon_sim gz_bridge.launch.py world:=nidar_airmouse
window range ros2 run ros_gz_bridge parameter_bridge '/sar/height@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan'
window lidar ros2 launch typhon_sim perception_3d.launch.py world:=nidar_airmouse model:=x500_lidar_2d_$SAR_INSTANCE
window localization python3 -m typhon_localization.node --ros-args -p use_sim_time:=true
window description ros2 launch typhon_description description.launch.py
window slam ros2 launch typhon_navigation slam.launch.py
window detector python3 -m typhon_perception.node --ros-args -p use_sim_time:=true
echo "$SAR_RUN"
