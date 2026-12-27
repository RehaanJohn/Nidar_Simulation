#!/usr/bin/env bash
# Download pinned sources and build isolated PX4/Fortress and DDS Agent.
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GARUDANEX_WS="${GARUDANEX_WS:-$ROOT}"
export PX4_DIR="${PX4_DIR:-$GARUDANEX_WS/.deps/PX4-Autopilot}"
command -v ign >/dev/null || { echo 'Install ignition-fortress first'; exit 1; }
ign gazebo --versions | grep -q '^6\.' || { echo 'Fortress 6 required'; exit 1; }
python3 - "$GARUDANEX_WS" "$PX4_DIR" <<'PY'
import json,subprocess,sys
from pathlib import Path
root=Path(sys.argv[1]);px4=Path(sys.argv[2])
for name,spec in json.loads((root/'dependencies.lock.json').read_text()).items():
    dest=px4 if name=='PX4-Autopilot' else root/'.deps'/name
    if not dest.exists():
        subprocess.run(['git','clone',spec['url'],str(dest)],check=True)
        subprocess.run(['git','-C',str(dest),'checkout','--detach',spec['revision']],check=True)
    actual=subprocess.check_output(['git','-C',str(dest),'rev-parse','HEAD'],text=True).strip()
    if actual != spec['revision']:
        raise SystemExit(f'{dest}: expected {spec["revision"]}, found {actual}; refusing to alter existing checkout')
    subprocess.run(['git','-C',str(dest),'submodule','update','--init','--recursive'],check=True)
patch=root/'patches/px4-v1.14.0-fortress.patch'
cmd=['git','-C',str(px4),'apply']
if subprocess.run(cmd+['--reverse','--check',str(patch)],capture_output=True).returncode != 0:
    subprocess.run(cmd+['--check',str(patch)],check=True)
    subprocess.run(cmd+[str(patch)],check=True)
PY
bash "$GARUDANEX_WS/setup_px4.sh" "$PX4_DIR"
make -C "$PX4_DIR" px4_sitl_default -j"${BUILD_JOBS:-4}"
cmake -S "$GARUDANEX_WS/.deps/Micro-XRCE-DDS-Agent" -B "$GARUDANEX_WS/.deps/agent-build" \
  -DCMAKE_C_COMPILER=/usr/bin/gcc -DCMAKE_CXX_COMPILER=/usr/bin/g++ \
  -DUAGENT_BUILD_EXECUTABLE=ON
cmake --build "$GARUDANEX_WS/.deps/agent-build" -j"${BUILD_JOBS:-4}"
