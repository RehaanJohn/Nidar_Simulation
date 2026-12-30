#!/usr/bin/env bash
# Independent of a previously sourced desktop session.
export TYPHON_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$TYPHON_WS/.runtime/paths.sh" ]]; then source "$TYPHON_WS/.runtime/paths.sh"; fi
export PX4_DIR="${PX4_DIR:-$TYPHON_WS/.deps/PX4-Autopilot}"
export MICRO_XRCE_AGENT="${MICRO_XRCE_AGENT:-$TYPHON_WS/.deps/agent-build/MicroXRCEAgent}"
export SAR_MODE="${SAR_MODE:-test}"
case "$SAR_MODE" in
 test) export ROS_DOMAIN_ID=104 PX4_UXRCE_DDS_PORT=8896 SAR_INSTANCE=8 SAR_GCS=14658 HEADLESS=1 ;;
 desktop) export ROS_DOMAIN_ID=105 PX4_UXRCE_DDS_PORT=8897 SAR_INSTANCE=9 SAR_GCS=14659; unset HEADLESS ;;
 *) echo "Unknown SAR_MODE" >&2; return 1 ;;
esac
export SAR_BASE="$TYPHON_WS/.runtime/sar-$SAR_MODE"
export IGN_PARTITION="nidar-sar-$UID-$SAR_MODE" IGN_IP=127.0.0.1 ROS_LOCALHOST_ONLY=0
export SAR_BUILD="$PX4_DIR/build/px4_sitl_default"
export IGN_GAZEBO_RESOURCE_PATH="$SAR_BASE/current/models:$PX4_DIR/Tools/simulation/gz/models:/usr/share/gazebo-11/media/models"
export IGN_FILE_PATH="$IGN_GAZEBO_RESOURCE_PATH"
export PX4_GZ_WORLDS="$TYPHON_WS/src/typhon_sim/worlds"
export PX4_GZ_MODEL=x500_lidar_2d PX4_GZ_WORLD=nidar_airmouse PX4_SIM_MODEL=gz_x500_lidar_2d
export PX4_GZ_MODEL_POSE="-6.9925,-7.8048,0.15,0,0,1.570796"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
source /opt/ros/humble/setup.bash
if [[ -n "${PX4_MSGS_SETUP:-}" ]]; then source "$PX4_MSGS_SETUP"; fi
source "${SAR_INSTALL:-$TYPHON_WS/install}/local_setup.bash"
export PYTHONPATH="$TYPHON_WS/tools:$TYPHON_WS/src/typhon_localization:$TYPHON_WS/src/typhon_mission:$TYPHON_WS/src/typhon_perception:$PYTHONPATH"
export SAR_PYTHON="${SAR_PYTHON:-$HOME/Nidar/Human_detection_model/venv/bin/python}"
export SAR_WEIGHTS="${SAR_WEIGHTS:-$HOME/Nidar/Human_detection_model/yolo11n.pt}"
