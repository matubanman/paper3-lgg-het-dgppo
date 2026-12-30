"""Run the 20-seed sparse nonconvex obstacle retrieval benchmark."""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, obstacle_retrieval_scene, run_episode


def run_case(seed: int):
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=obstacle_retrieval_scene())
    return seed, cfg, result


def main() -> None:
    workers = min(8, max(2, (os.cpu_count() or 4) - 1))
    with ProcessPoolExecutor(max_workers=workers) as executor:
        completed = list(executor.map(run_case, range(20)))

    rows = []
    for seed, cfg_case, result in completed:
        rows.append({
            "seed": seed,
            "all_discovered": result["all_discovered"],
            "discovered_count": result["discovered_count"],
            "discovery_time_max": result["discovery_time_max"],
            "return_physical_connectivity_pct": result["return_root_pct"],
            "return_lgg_connectivity_pct": result["return_lgg_pct"],
            "min_los_clearance": result["min_los"],
            "min_obstacle_clearance": result["min_clearance"],
            "min_body_clearance": result["min_clearance"] - cfg_case.body_radius - cfg_case.obstacle_buffer,
            "min_robot_clearance": result["min_robot_clearance"],
            "max_network_diameter": result["max_graph_diameter"],
            "final_recovery_max_dist": result["final_recovery_max_dist"],
            "qp_feasible_pct": result["qp_feasible_pct"],
            "max_qp_violation": result["max_qp_violation"],
            "max_observer_position_rmse": result["observer_position_rmse"],
            "max_observer_velocity_rmse": result["observer_velocity_rmse"],
            "mean_observer_velocity_rmse": result["observer_velocity_mean_rmse"],
        })

    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    out = os.path.join(result_dir, "connectivity_obstacles_20seeds.csv")
    with open(out, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    body_vals = [float(r["min_body_clearance"]) for r in rows]
    obs_vals = [float(r["min_obstacle_clearance"]) for r in rows]
    rob_vals = [float(r["min_robot_clearance"]) for r in rows]
    qp_vals = [float(r["qp_feasible_pct"]) for r in rows]
    viol_vals = [float(r["max_qp_violation"]) for r in rows]

    summary = {
        "n": len(rows),
        "all_discovered_count": sum(bool(r["all_discovered"]) for r in rows),
        "discovery_time_max_mean": float(statistics.mean(float(r["discovery_time_max"]) for r in rows)),
        "discovery_time_max_sd": float(statistics.stdev(float(r["discovery_time_max"]) for r in rows)),
        "return_physical_connectivity_pct_mean": float(statistics.mean(float(r["return_physical_connectivity_pct"]) for r in rows)),
        "return_physical_connectivity_pct_min": float(min(float(r["return_physical_connectivity_pct"]) for r in rows)),
        "return_lgg_connectivity_pct_mean": float(statistics.mean(float(r["return_lgg_connectivity_pct"]) for r in rows)),
        "min_los_clearance_min": float(min(float(r["min_los_clearance"]) for r in rows)),
        "min_obstacle_clearance_mean": float(statistics.mean(obs_vals)),
        "min_obstacle_clearance_sd": float(statistics.stdev(obs_vals)),
        "min_obstacle_clearance_min": float(min(obs_vals)),
        "min_obstacle_clearance_max": float(max(obs_vals)),
        "min_body_clearance_mean": float(statistics.mean(body_vals)),
        "min_body_clearance_sd": float(statistics.stdev(body_vals)),
        "min_body_clearance_min": float(min(body_vals)),
        "min_body_clearance_max": float(max(body_vals)),
        "min_robot_clearance_mean": float(statistics.mean(rob_vals)),
        "min_robot_clearance_min": float(min(rob_vals)),
        "qp_feasible_pct_mean": float(statistics.mean(qp_vals)),
        "qp_feasible_pct_sd": float(statistics.stdev(qp_vals)),
        "qp_feasible_pct_min": float(min(qp_vals)),
        "qp_feasible_pct_max": float(max(qp_vals)),
        "max_qp_violation_mean": float(statistics.mean(viol_vals)),
        "max_qp_violation_sd": float(statistics.stdev(viol_vals)),
        "max_qp_violation_max": float(max(viol_vals)),
        "max_observer_velocity_rmse_mean": float(statistics.mean(float(r["max_observer_velocity_rmse"]) for r in rows)),
        "mean_observer_velocity_rmse_mean": float(statistics.mean(float(r["mean_observer_velocity_rmse"]) for r in rows)),
    }
    with open(os.path.join(result_dir, "connectivity_obstacles_20seeds_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)
    print(out)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
