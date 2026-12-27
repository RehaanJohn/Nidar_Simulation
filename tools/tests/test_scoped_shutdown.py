"""Shutdown must remove an orphaned owned simulator and preserve other sessions."""
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class ScopedShutdown(unittest.TestCase):
    def test_orphaned_group_is_stopped_without_killing_unrelated_process(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            (workspace/'.runtime').mkdir()
            # Prevent this test from contacting the user's real tmux server.
            (workspace/'tmux').write_text('#!/bin/sh\nexit 0\n')
            (workspace/'tmux').chmod(0o755)
            leader = subprocess.Popen([
                sys.executable, '-c',
                'import subprocess,sys; p=subprocess.Popen([sys.executable,"-c",'
                '"import time; time.sleep(30)"],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL);'
                'print(p.pid,flush=True)'],
                cwd=workspace, start_new_session=True, stdout=subprocess.PIPE, text=True)
            orphan = int(leader.stdout.readline())
            leader.wait(timeout=5)
            leader.stdout.close()
            sentinel = subprocess.Popen([sys.executable, '-c', 'import time; time.sleep(30)'],
                                        cwd=workspace, start_new_session=True)
            try:
                (workspace/'.runtime/px4.pid').write_text(str(leader.pid))
                env = dict(os.environ, GARUDANEX_WS=str(workspace),
                           PX4_DIR=str(workspace/'.deps/PX4-Autopilot'),
                           PATH=str(workspace)+os.pathsep+os.environ['PATH'])
                subprocess.run(['bash', str(ROOT/'src/garudanex_bringup/scripts/stop.sh')],
                               env=env, check=True, timeout=10)
                self.assertIsNone(sentinel.poll())
                # An orphan may remain briefly as a zombie until its reaper runs.
                stat = Path(f'/proc/{orphan}/stat')
                self.assertTrue(not stat.exists() or stat.read_text().rsplit(')', 1)[1].split()[0] == 'Z')
                self.assertFalse((workspace/'.runtime/px4.pid').exists())
            finally:
                sentinel.terminate()
                sentinel.wait(timeout=5)
                try:os.killpg(leader.pid, signal.SIGKILL)
                except ProcessLookupError:pass


if __name__ == '__main__':
    unittest.main()
