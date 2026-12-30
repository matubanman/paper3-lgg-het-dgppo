#!/usr/bin/env python3
"""Parallel isolated Gazebo 11 + ROS Noetic multi-room benchmark runner.

Runs each Gazebo episode inside its own isolated process group (`setsid`),
isolated `ROS_MASTER_URI`, isolated `GAZEBO_MASTER_URI`, and isolated `ROS_LOG_DIR`
so concurrent episodes never interfere with one another or with any existing host
ROS/Gazebo processes.
"""

from __future__ import annotations

import argparse
import json
import os
from queue import Queue
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Tuple

GAZEBO_SIM_DIR = Path(__file__).resolve().parent
if str(GAZEBO_SIM_DIR) not in sys.path:
    sys.path.insert(0, str(GAZEBO_SIM_DIR))

from public_room_scenes import ensure_public_room_world_files  # noqa: E402

WORKER_SLOTS: List[Tuple[int, int]] = [
    (11651, 11652),
    (11661, 11662),
    (11671, 11672),
]


def run_single_gazebo_episode(
    scene: str,
    seed: int,
    controller_mode: str,
    ros_port: int,
    gz_port: int,
    output_dir: Path,
    timeout_wall_s: float = 420.0,
    skip_existing: bool = True,
) -> Dict:
    tag = f"gazebo_{scene}_seed{seed}_{controller_mode}"
    summary_path = output_dir / f"{tag}_summary.json"
    if skip_existing and summary_path.exists():
        data = json.loads(summary_path.read_text(encoding="utf-8"))
        print(f"[SKIP EXISTING] {tag}: discovered={data['discovered_count']}/{data['n_followers']}, "
              f"v0={data.get('mean_leader_travel_speed_mps', 0):.3f} m/s", flush=True)
        return data

    ros_log_dir = Path(f"/tmp/ros_los_bench_{ros_port}")
    ros_log_dir.mkdir(parents=True, exist_ok=True)
    ep_log = output_dir / f"{tag}_roslaunch.log"

    cmd_bash = (
        f"source /opt/ros/noetic/setup.bash && "
        f"source '{GAZEBO_SIM_DIR}/catkin_ws/devel/setup.bash' && "
        f"export GAZEBO_MODEL_DATABASE_URI='' && "
        f"export GAZEBO_MODEL_PATH='/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/hospital/models:/home/c216/shiyan/src/worlds/Dataset-of-Gazebo-Worlds-Models-and-Maps-master/worlds/bookstore/bookstore/models:/home/c216/shiyan/src/worlds/gazebo_maps-master/exploration_complex:/home/c216/XTDrone/sitl_config/models':\"${{GAZEBO_MODEL_PATH:-}}\" && "
        f"export ROS_MASTER_URI='http://127.0.0.1:{ros_port}' && "
        f"export GAZEBO_MASTER_URI='http://127.0.0.1:{gz_port}' && "
        f"export GAZEBO_IP='127.0.0.1' && "
        f"export IGN_PARTITION='los_retrieval_{gz_port}' && "
        f"export IGN_IP='127.0.0.1' && "
        f"export ROS_LOG_DIR='{ros_log_dir}' && "
        f"exec roslaunch -p {ros_port} los_retrieval_gazebo los_gazebo_sim.launch "
        f"scene:={scene} controller_mode:={controller_mode} seed:={seed} "
        f"gui:=false rviz:=false fast:=true auto_shutdown:=true control_dt:=0.05 "
        f"output_dir:='{output_dir}'"
    )

    t0 = time.time()
    prev_mtime = summary_path.stat().st_mtime_ns if summary_path.exists() else -1
    print(f"[START slot {ros_port}/{gz_port}] {tag} ...", flush=True)
    with open(ep_log, "w", encoding="utf-8") as lf:
        proc = subprocess.Popen(
            ["bash", "-lc", cmd_bash],
            stdout=lf,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        try:
            while proc.poll() is None:
                if (time.time() - t0) >= timeout_wall_s:
                    print(f"[TIMEOUT {timeout_wall_s:.0f}s] Terminating child group for {tag}...", flush=True)
                    break
                if summary_path.exists() and summary_path.stat().st_mtime_ns != prev_mtime and summary_path.stat().st_size > 64:
                    # Summary JSON flushed; allow 1.5s graceful ROS node exit before cleaning gzserver
                    time.sleep(1.5)
                    break
                time.sleep(0.5)
        finally:
            # Cleanly terminate strictly our own child process group (roscore + gzserver + nodes on this slot)
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            time.sleep(1.2)
            try:
                os.killpg(proc.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            time.sleep(0.8)
            try:
                os.killpg(proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass

    elapsed = time.time() - t0
    if not summary_path.exists():
        tail = ep_log.read_text(encoding="utf-8", errors="ignore")[-1800:] if ep_log.exists() else ""
        raise RuntimeError(f"Episode {tag} failed to produce {summary_path} after {elapsed:.1f}s.\nLog tail:\n{tail}")

    data = json.loads(summary_path.read_text(encoding="utf-8"))
    print(
        f"[DONE {elapsed:5.1f}s | slot {ros_port}] {tag}: "
        f"disc={data['discovered_count']}/{data['n_followers']} (t_arr={data.get('leader_arrival_time_s', 0):.1f}s) | "
        f"pat_conn={data['patrol_physical_los_connectivity_pct']:.1f}% "
        f"ret_conn={data['return_physical_los_connectivity_pct']:.1f}% | "
        f"v0={data['mean_leader_travel_speed_mps']:.3f}m/s "
        f"creep<0.10={data['leader_creeping_below_0p10_pct']:.1f}% "
        f"max_bout={data['longest_creeping_bout_below_0p10_s']:.1f}s | "
        f"|dw|={data['follower_cmd_omega_step_diff_mean_rad']:.3f} "
        f"bang={data['follower_bang_bang_omega_pct']:.1f}% | "
        f"wall={data['min_physical_hull_wall_clearance_m']:+.3f}m "
        f"rob={data['min_physical_hull_inter_robot_clearance_m']:+.3f}m",
        flush=True,
    )
    return data


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenes", nargs="+", required=True)
    parser.add_argument("--seeds", nargs="+", type=int, default=[0, 1, 2])
    parser.add_argument("--modes", nargs="+", default=["refined"])
    parser.add_argument("--workers", type=int, default=3)
    parser.add_argument("--timeout", type=float, default=420.0)
    parser.add_argument("--force", action="store_true")
    parser.add_argument(
        "--output_dir",
        type=str,
        default=str(GAZEBO_SIM_DIR / "results"),
    )
    args = parser.parse_args()

    ensure_public_room_world_files()
    out_dir = Path(args.output_dir)
    out_dir.mkdir(parents=True, exist_ok=True)

    jobs: List[Tuple[str, int, str]] = []
    for mode in args.modes:
        for sc in args.scenes:
            for sd in args.seeds:
                jobs.append((sc, sd, mode))

    slot_q: Queue = Queue()
    for slot in WORKER_SLOTS[: max(1, min(args.workers, len(WORKER_SLOTS)))]:
        slot_q.put(slot)

    results: List[Dict] = []
    errors: List[str] = []
    lock = threading.Lock()

    job_q: Queue = Queue()
    for jb in jobs:
        job_q.put(jb)

    def worker_loop() -> None:
        while True:
            try:
                sc, sd, md = job_q.get_nowait()
            except Exception:
                return
            ros_p, gz_p = slot_q.get()
            try:
                res = run_single_gazebo_episode(
                    scene=sc,
                    seed=sd,
                    controller_mode=md,
                    ros_port=ros_p,
                    gz_port=gz_p,
                    output_dir=out_dir,
                    timeout_wall_s=args.timeout,
                    skip_existing=not args.force,
                )
                with lock:
                    results.append(res)
            except Exception as exc:
                msg = f"ERROR in ({sc}, seed={sd}, mode={md}): {exc}"
                print(msg, flush=True)
                with lock:
                    errors.append(msg)
            finally:
                time.sleep(1.0)
                slot_q.put((ros_p, gz_p))
                job_q.task_done()

    n_threads = slot_q.qsize()
    threads = [threading.Thread(target=worker_loop, daemon=True) for _ in range(n_threads)]
    for th in threads:
        th.start()
    for th in threads:
        th.join()

    print(f"\nCompleted {len(results)}/{len(jobs)} Gazebo 11 episodes ({len(errors)} errors).", flush=True)
    if errors:
        for e in errors:
            print(e, flush=True)
        sys.exit(1)


if __name__ == "__main__":
    main()
