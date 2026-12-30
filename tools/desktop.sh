#!/usr/bin/env bash
set -e
export SAR_MODE=desktop
exec "$(dirname "$0")/airmouse.sh" "$@"
