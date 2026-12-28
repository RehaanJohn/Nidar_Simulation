#!/usr/bin/env bash
# Source from a checkout, not from a copied installed script.
if [ -z "${TYPHON_WS:-}" ]; then
  TYPHON_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  while [ ! -f "$TYPHON_WS/dependencies.lock.json" ]; do
    [ "$TYPHON_WS" != / ] || { echo 'Set TYPHON_WS to the checkout root' >&2; return 1; }
    TYPHON_WS="$(dirname "$TYPHON_WS")"
  done
fi
PX4_DIR="${PX4_DIR:-$TYPHON_WS/.deps/PX4-Autopilot}"
MICRO_XRCE_AGENT="${MICRO_XRCE_AGENT:-$TYPHON_WS/.deps/agent-build/MicroXRCEAgent}"
export TYPHON_WS PX4_DIR MICRO_XRCE_AGENT
export IGN_GAZEBO_RESOURCE_PATH="$TYPHON_WS/src/typhon_sim/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}"
export IGN_PARTITION="${IGN_PARTITION:-typhon}"

export IGN_IP="${IGN_IP:-127.0.0.1}"
