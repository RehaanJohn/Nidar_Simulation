#!/usr/bin/env bash
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$HERE/env.sh"
python3 - "$GARUDANEX_WS" "$PX4_DIR" <<'PY'
import os,signal,sys,time
from pathlib import Path
root,px4=map(Path,sys.argv[1:])
parents={}
groups=set()
for entry in Path('/proc').iterdir():
    if entry.name.isdigit():
        try:
            # comm may contain spaces; fields after the closing ')' start at state.
            fields=(entry/'stat').read_text().rsplit(')',1)[1].split()
            parents[int(entry.name)]=int(fields[1])
        except (OSError,ValueError):pass
for record in (root/'.runtime').glob('*.pid'):
    try:
        pid=int(record.read_text())
        try:
            cwd=Path(os.readlink(f'/proc/{pid}/cwd'))
        except FileNotFoundError:
            # A failed PX4/make leader may already have exited. Recover only
            # its recorded session, with a surviving member in this workspace.
            for member in parents:
                try:
                    cwd=Path(os.readlink(f'/proc/{member}/cwd'))
                    if (os.getpgid(member) == pid and os.getsid(member) == pid
                            and any(cwd==base or base in cwd.parents for base in (root,px4))):
                        groups.add(pid)
                        os.killpg(pid, signal.SIGINT)
                        break
                except OSError:pass
            continue
        if not any(cwd==base or base in cwd.parents for base in (root,px4)):
            continue
        # tmux gives every pane its own session/process group. PX4's
        # startup shell reparents Gazebo, but it retains this group.
        if os.getpgid(pid) == pid and os.getsid(pid) == pid:
            groups.add(pid)
            os.killpg(pid, signal.SIGINT)
        descendants=[]
        def collect(parent):
            for child,ppid in parents.items():
                if ppid==parent:
                    collect(child);descendants.append(child)
        collect(pid)
        # SIGINT lets ROS recorders save their final summaries.
        for target in descendants+[pid]:
            try:os.kill(target,signal.SIGINT)
            except ProcessLookupError:pass
    except (OSError,ValueError):pass
    finally:record.unlink(missing_ok=True)
# Bound Ignition rendering shutdown within the verified pane groups.
for sig in (signal.SIGTERM, signal.SIGKILL):
    if groups:time.sleep(1)
    for group in groups:
        try:os.killpg(group,sig)
        except ProcessLookupError:pass
PY
if command -v tmux >/dev/null; then
  tmux -L garudanex kill-session -t garudanex 2>/dev/null || true
fi
