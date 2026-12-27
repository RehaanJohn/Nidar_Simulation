#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/env.sh"
set +u
source /opt/ros/humble/setup.bash
source "$GARUDANEX_WS/install/setup.bash"
set -u
exec python3 "$GARUDANEX_WS/tools/wait_ready.py" "${1:-flight}" --timeout "${2:-60}"
