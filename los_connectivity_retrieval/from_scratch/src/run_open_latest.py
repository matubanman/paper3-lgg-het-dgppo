"""Regenerate the high-rate (dt=0.04) 3-seed open-region diagnostic CSV and JSON."""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


def run_one_seed(seed: int) -> dict:
    cfg = Config()
    cfg.dt = 0.04
    cfg.coverage_horizon = 70.0
    cfg.total_horizon = 140.0
    result = run_episode(seed=seed, cfg=cfg, scene=open_retrieval_scene())
    return {
        "scene": result["scene_name"],
        "seed": result["seed"],
        "all_discovered": result["all_discovered"],
        "discovered_count": result["discovered_count"],
        "discovery_time_max": result["discovery_time_max"],
        "return_root_pct": result["return_root_pct"],
        "return_lgg_pct": result["return_lgg_pct"],
        "min_los": result["min_los"],
        "min_clearance": result["min_clearance"],
        "min_robot_clearance": result["min_robot_clearance"],
        "max_collision_violation": result["max_collision_violation"],
        "qp_feasible_pct": result["qp_feasible_pct"],
        "max_qp_violation": result["max_qp_violation"],
        "observer_position_rmse": result["observer_position_rmse"],
        "observer_velocity_rmse": result["observer_velocity_rmse"],
        "observer_velocity_mean_rmse": result["observer_velocity_mean_rmse"],
    }


def main() -> None:
    with ProcessPoolExecutor(max_workers=3) as pool:
        rows = list(pool.map(run_one_seed, range(3)))
    rows.sort(key=lambda row: row["seed"])
    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    for fname in ("connectivity_open_3seeds_latest.csv", "connectivity_open_3seeds.csv"):
        output = os.path.join(result_dir, fname)
        with open(output, "w", newline="", encoding="utf-8") as handle:
            writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    summary = {
        "n": len(rows),
        "dt": 0.04,
        "all_discovered_count": sum(bool(r["all_discovered"]) for r in rows),
        "return_root_pct_mean": float(statistics.mean(float(r["return_root_pct"]) for r in rows)),
        "return_lgg_pct_mean": float(statistics.mean(float(r["return_lgg_pct"]) for r in rows)),
        "min_robot_clearance_min": float(min(float(r["min_robot_clearance"]) for r in rows)),
        "qp_feasible_pct_mean": float(statistics.mean(float(r["qp_feasible_pct"]) for r in rows)),
        "qp_feasible_pct_sd": float(statistics.stdev(float(r["qp_feasible_pct"]) for r in rows)),
    }
    with open(os.path.join(result_dir, "connectivity_open_3seeds_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
