#!/usr/bin/env bash
# Link repository worlds into the isolated PX4 checkout, never the user's main checkout.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PX4="${1:-${PX4_DIR:-$ROOT/.deps/PX4-Autopilot}}"
[ -d "$PX4/Tools/simulation/gz/worlds" ] || { echo 'Run tools/bootstrap_fortress.sh first'; exit 1; }
for world in "$ROOT"/src/garudanex_sim/worlds/*.sdf; do
  ln -sfn "$world" "$PX4/Tools/simulation/gz/worlds/$(basename "$world")"
done
python3 "$ROOT/tools/prepare_fortress_model.py" "$PX4"
echo 'Worlds linked. Rebuild PX4 so its world targets are refreshed.'
