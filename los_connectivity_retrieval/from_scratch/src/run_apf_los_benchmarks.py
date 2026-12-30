"""Multi-seed evaluation runner for the classical APF-LOS external baseline across all 3 primary benchmarks.

Evaluates APF-LOS [1], [3], [4], [10] under the exact same frozen seeds, dt, horizons,
sensor noise draws, physical chassis dimensions, and leader patrol/return routes as Table II
and Table III of main.tex:
  1. Open-Region Benchmark: n = 20 seeds (seed = 0..19, N_f = 6, dt = 0.10 s, T = 90 s)
  2. Sparse Nonconvex Obstacle Stress Scene: n = 20 seeds (seed = 0..19, N_f = 6, dt = 0.10 s, T = 90 s)
  3. Full-Scale Mapped Office Building (30 m x 22 m): n = 10 seeds (seed = 0..9, N_f = 7, dt = 0.12 s, T = 400 s)

Saves separate non-destructive CSVs and a comprehensive JSON statistical summary
(sample mean, Bessel n-1 sample SD, min, max, and 95% Student-t confidence intervals).
"""

from __future__ import annotations

import csv
import json
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from typing import Dict, List, Tuple

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from apf_los_baseline import APFLOSParams, run_apf_los_episode
from connectivity_retrieval_sim import (
    Config,
    obstacle_retrieval_scene,
    open_retrieval_scene,
)
from mission_scene import office_retrieval_scene
from run_office_experiment import make_office_benchmark_config


def _make_open_or_obstacle_cfg() -> Config:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    return cfg


def _eval_worker(job: Tuple[str, int]) -> Tuple[str, Dict]:
    bench_name, seed = job
    apf_params = APFLOSParams()
    if bench_name == "open":
        cfg = _make_open_or_obstacle_cfg()
        scene = open_retrieval_scene()
        res = run_apf_los_episode(seed=seed, cfg=cfg, scene=scene, apf_cfg=apf_params)
        row = {
            "seed": seed,
            "controller": "apf_los",
            "dt": cfg.dt,
            "coverage_horizon": cfg.coverage_horizon,
            "total_horizon": cfg.total_horizon,
            "all_discovered": res["all_discovered"],
            "discovered_count": res["discovered_count"],
            "discovery_time_max": res["discovery_time_max"] if res["discovery_time_max"] is not None else float("nan"),
            "return_physical_connectivity_pct": res["return_root_pct"],
            "return_lgg_connectivity_pct": res["return_lgg_pct"],
            "min_los_clearance": res["min_los"],
            "min_obstacle_clearance": res["min_clearance"],
            "min_robot_clearance": res["min_robot_clearance"],
            "max_network_diameter": res["max_graph_diameter"],
            "final_recovery_max_dist": res["final_recovery_max_dist"],
            "leader_return_dist_to_start": res["leader_return_dist_to_start"],
            "qp_feasible_pct": 100.0,
            "max_qp_violation": 0.0,
            "max_observer_position_rmse": res["observer_position_rmse"],
            "max_observer_velocity_rmse": res["observer_velocity_rmse"],
            "mean_observer_velocity_rmse": res["observer_velocity_mean_rmse"],
        }
        return bench_name, row

    if bench_name == "obstacles":
        cfg = _make_open_or_obstacle_cfg()
        scene = obstacle_retrieval_scene()
        res = run_apf_los_episode(seed=seed, cfg=cfg, scene=scene, apf_cfg=apf_params)
        h = res["history"]
        patrol_mask = ~h["leader_phase"]
        patrol_conn = float(100.0 * np.mean(h["root_connected"][patrol_mask])) if np.any(patrol_mask) else 100.0
        min_body = float(res["min_clearance"] - cfg.body_radius - cfg.obstacle_buffer)
        row = {
            "seed": seed,
            "controller": "apf_los",
            "all_discovered": res["all_discovered"],
            "discovered_count": res["discovered_count"],
            "discovery_time_max": res["discovery_time_max"] if res["discovery_time_max"] is not None else float("nan"),
            "patrol_physical_connectivity_pct": patrol_conn,
            "return_physical_connectivity_pct": res["return_root_pct"],
            "return_lgg_connectivity_pct": res["return_lgg_pct"],
            "min_los_clearance": res["min_los"],
            "min_obstacle_clearance": res["min_clearance"],
            "min_body_clearance": min_body,
            "min_robot_clearance": res["min_robot_clearance"],
            "max_network_diameter": res["max_graph_diameter"],
            "final_recovery_max_dist": res["final_recovery_max_dist"],
            "leader_return_dist_to_start": res["leader_return_dist_to_start"],
            "qp_feasible_pct": 100.0,
            "max_qp_violation": 0.0,
            "max_observer_position_rmse": res["observer_position_rmse"],
            "max_observer_velocity_rmse": res["observer_velocity_rmse"],
            "mean_observer_velocity_rmse": res["observer_velocity_mean_rmse"],
        }
        return bench_name, row

    if bench_name == "office":
        cfg = make_office_benchmark_config()
        scene = office_retrieval_scene()
        res = run_apf_los_episode(seed=seed, cfg=cfg, scene=scene, apf_cfg=apf_params)
        h = res["history"]
        patrol_mask = ~h["leader_phase"]
        patrol_conn = float(100.0 * np.mean(h["root_connected"][patrol_mask])) if np.any(patrol_mask) else 100.0
        min_body = float(res["min_clearance"] - cfg.body_radius - cfg.obstacle_buffer)
        row = {
            "seed": seed,
            "controller": "apf_los",
            "scene": scene.name,
            "map_resolution": scene.map_resolution,
            "dt": cfg.dt,
            "sensing_range": cfg.sensing_range,
            "coverage_horizon": cfg.coverage_horizon,
            "total_horizon": cfg.total_horizon,
            "all_discovered": res["all_discovered"],
            "discovered_count": res["discovered_count"],
            "discovery_time_max": res["discovery_time_max"] if res["discovery_time_max"] is not None else float("nan"),
            "patrol_physical_connectivity_pct": patrol_conn,
            "return_physical_connectivity_pct": res["return_root_pct"],
            "return_lgg_connectivity_pct": res["return_lgg_pct"],
            "min_los_clearance": res["min_los"],
            "min_obstacle_clearance": res["min_clearance"],
            "min_body_clearance": min_body,
            "min_robot_clearance": res["min_robot_clearance"],
            "qp_feasible_pct": 100.0,
            "max_qp_violation": 0.0,
            "max_observer_position_rmse": res["observer_position_rmse"],
            "max_observer_velocity_rmse": res["observer_velocity_rmse"],
            "mean_observer_velocity_rmse": res["observer_velocity_mean_rmse"],
            "final_recovery_max_dist": res["final_recovery_max_dist"],
            "leader_return_dist_to_start": res["leader_return_dist_to_start"],
        }
        return bench_name, row

    raise ValueError(f"Unknown benchmark: {bench_name}")


_T_CRIT_975 = {
    4: 2.7764451051977987,
    9: 2.2621571627409915,
    19: 2.093024054408263,
}


def _stat_block(values: List[float]) -> Dict[str, float]:
    clean = [float(v) for v in values if math.isfinite(float(v))]
    n = len(clean)
    if n == 0:
        return {"mean": float("nan"), "sample_sd": float("nan"), "min": float("nan"), "max": float("nan")}
    mean_v = float(statistics.mean(clean))
    sd_v = float(statistics.stdev(clean)) if n > 1 else 0.0
    if n > 1 and sd_v > 0.0:
        t_crit = _T_CRIT_975.get(n - 1, 1.96)
        half_ci = t_crit * sd_v / math.sqrt(n)
    else:
        half_ci = 0.0
    return {
        "mean": mean_v,
        "sample_sd": sd_v,
        "min": float(min(clean)),
        "max": float(max(clean)),
        "ci95_low": mean_v - half_ci,
        "ci95_high": mean_v + half_ci,
    }


def _write_csv(path: Path, rows: List[Dict]) -> None:
    if not rows:
        return
    with path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    result_dir = root / "results"
    result_dir.mkdir(parents=True, exist_ok=True)

    jobs: List[Tuple[str, int]] = []
    for s in range(20):
        jobs.append(("open", s))
    for s in range(20):
        jobs.append(("obstacles", s))
    for s in range(10):
        jobs.append(("office", s))

    max_workers = min(16, os.cpu_count() or 8)
    grouped: Dict[str, List[Dict]] = {"open": [], "obstacles": [], "office": []}
    with ProcessPoolExecutor(max_workers=max_workers) as executor:
        for bench_name, row in executor.map(_eval_worker, jobs):
            grouped[bench_name].append(row)

    for k in grouped:
        grouped[k].sort(key=lambda r: int(r["seed"]))

    _write_csv(result_dir / "connectivity_apf_los_open_20seeds.csv", grouped["open"])
    _write_csv(result_dir / "connectivity_apf_los_obstacles_20seeds.csv", grouped["obstacles"])
    _write_csv(result_dir / "connectivity_apf_los_office_10seeds.csv", grouped["office"])

    summary = {}
    for bench_name, rows in grouped.items():
        keys = [
            k for k in rows[0].keys()
            if k not in ("seed", "controller", "scene", "all_discovered", "dt", "coverage_horizon", "total_horizon", "map_resolution", "sensing_range")
        ]
        summary[bench_name] = {
            "n": len(rows),
            "all_discovered_count": sum(1 for r in rows if bool(r["all_discovered"])),
            **{k: _stat_block([float(r[k]) for r in rows]) for k in keys},
        }

    out_json = result_dir / "connectivity_apf_los_summary.json"
    out_json.write_text(json.dumps(summary, indent=2), encoding="utf-8")
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
