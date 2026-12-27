#!/usr/bin/env bash
# Keep the pane's controlling terminal for the interactive PX4 console.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/env.sh"
cd "$GARUDANEX_WS"
name=$1
shift
mkdir -p "$GARUDANEX_WS/.runtime"
printf '%s\n' "$$" > "$GARUDANEX_WS/.runtime/$name.pid"
exec "$@"
