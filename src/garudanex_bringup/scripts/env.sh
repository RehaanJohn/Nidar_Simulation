#!/usr/bin/env bash
# Source from a checkout, not from a copied installed script.
if [ -z "${GARUDANEX_WS:-}" ]; then
  GARUDANEX_WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
  while [ ! -f "$GARUDANEX_WS/dependencies.lock.json" ]; do
    [ "$GARUDANEX_WS" != / ] || { echo 'Set GARUDANEX_WS to the checkout root' >&2; return 1; }
    GARUDANEX_WS="$(dirname "$GARUDANEX_WS")"
  done
fi
PX4_DIR="${PX4_DIR:-$GARUDANEX_WS/.deps/PX4-Autopilot}"
MICRO_XRCE_AGENT="${MICRO_XRCE_AGENT:-$GARUDANEX_WS/.deps/agent-build/MicroXRCEAgent}"
export GARUDANEX_WS PX4_DIR MICRO_XRCE_AGENT
export IGN_GAZEBO_RESOURCE_PATH="$GARUDANEX_WS/src/garudanex_sim/models:$PX4_DIR/Tools/simulation/gz/models:$PX4_DIR/Tools/simulation/gz/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}"
export IGN_PARTITION="${IGN_PARTITION:-garudanex}"

export IGN_IP="${IGN_IP:-127.0.0.1}"
