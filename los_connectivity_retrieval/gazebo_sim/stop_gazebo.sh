#!/usr/bin/env bash
# Cleanly terminate all Gazebo / ROS / RViz processes bound to los_retrieval_gazebo (ports 11641/11642/11651-11672).
set -eo pipefail

python3 - <<'PY'
import os, signal, time
from pathlib import Path

my_pid = os.getpid()
target_pids = []
tokens = (
    b"11641", b"11642", b"11651", b"11652", b"11661", b"11662", b"11671", b"11672",
    b"los_retrieval_gazebo", b"gazebo_los_retrieval_node.py", b"spawn_team.py",
)

for proc_dir in Path("/proc").iterdir():
    if not proc_dir.name.isdigit():
        continue
    pid = int(proc_dir.name)
    if pid == my_pid:
        continue
    try:
        env_b = (proc_dir / "environ").read_bytes()
        cmd_b = (proc_dir / "cmdline").read_bytes()
    except Exception:
        continue
    if any(t in env_b or t in cmd_b for t in tokens):
        target_pids.append(pid)

for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGKILL):
    alive = []
    for pid in target_pids:
        try:
            os.kill(pid, sig)
            alive.append(pid)
        except ProcessLookupError:
            pass
        except Exception:
            pass
    if not alive:
        break
    time.sleep(0.6)

print(f"Cleaned up {len(target_pids)} simulation processes.")
PY
