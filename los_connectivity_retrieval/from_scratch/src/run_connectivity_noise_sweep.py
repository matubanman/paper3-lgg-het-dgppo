"""Run the local-observation noise-scale sweep and write CSV + JSON summary."""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


def _run_case(args):
    scale, seed = args
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    cfg.measurement_std = 0.004 * scale
    cfg.bearing_std = 0.006 * scale
    result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=open_retrieval_scene())
    return {
        "noise_scale": scale,
        "seed": seed,
        "measurement_std": cfg.measurement_std,
        "bearing_std": cfg.bearing_std,
        "all_discovered": result["all_discovered"],
        "discovered_count": result["discovered_count"],
        "discovery_time_max": result["discovery_time_max"],
        "return_physical_connectivity_pct": result["return_root_pct"],
        "return_lgg_connectivity_pct": result["return_lgg_pct"],
        "min_los_clearance": result["min_los"],
        "min_robot_clearance": result["min_robot_clearance"],
        "qp_feasible_pct": result["qp_feasible_pct"],
        "max_qp_violation": result["max_qp_violation"],
        "mean_observer_velocity_rmse": result["observer_velocity_mean_rmse"],
    }


def main() -> None:
    scales = (0.0, 1.0, 2.0, 3.0)
    cases = [(scale, seed) for scale in scales for seed in range(5)]
    workers = min(7, max(2, (os.cpu_count() or 4) - 1))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(_run_case, cases))

    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    target = os.path.join(result_dir, "connectivity_noise_sweep.csv")
    with open(target, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summary = {}
    for scale in scales:
        sub = [r for r in rows if float(r["noise_scale"]) == scale]
        key = str(scale)
        summary[key] = {}
        for metric in (
            "return_physical_connectivity_pct",
            "min_los_clearance",
            "min_robot_clearance",
            "qp_feasible_pct",
            "max_qp_violation",
            "mean_observer_velocity_rmse",
        ):
            vals = [float(r[metric]) for r in sub]
            summary[key][metric] = {
                "mean": float(statistics.mean(vals)),
                "std": float(statistics.stdev(vals)) if len(vals) > 1 else 0.0,
                "n": len(vals),
            }

    with open(os.path.join(result_dir, "connectivity_noise_sweep_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)
    print(target)


if __name__ == "__main__":
    main()
