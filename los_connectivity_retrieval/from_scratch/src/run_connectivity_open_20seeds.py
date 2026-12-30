"""Run the expanded 20-seed open-region benchmark and write CSV + JSON summaries."""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


def _stats_block(values: list[float]) -> dict:
    return {
        "mean": float(statistics.mean(values)),
        "sample_sd": float(statistics.stdev(values)) if len(values) > 1 else 0.0,
        "min": float(min(values)),
        "max": float(max(values)),
    }


def run_case(args):
    seed, constrained = args
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    result = run_episode(
        seed=seed,
        constrained=constrained,
        cfg=cfg,
        scene=open_retrieval_scene(),
    )
    return seed, constrained, cfg, result


def main() -> None:
    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    output_csv = os.path.join(result_dir, "connectivity_open_20seeds.csv")

    cases = [(seed, constrained) for constrained in (False, True) for seed in range(20)]
    workers = min(8, max(2, (os.cpu_count() or 4) - 1))
    with ProcessPoolExecutor(max_workers=workers) as executor:
        completed = list(executor.map(run_case, cases))

    rows = []
    for seed, constrained, cfg, result in completed:
        label = "smooth_lgg_los_constrained" if constrained else "transport_only"
        rows.append({
            "seed": seed,
            "controller": label,
            "dt": cfg.dt,
            "coverage_horizon": cfg.coverage_horizon,
            "total_horizon": cfg.total_horizon,
            "all_discovered": result["all_discovered"],
            "discovered_count": result["discovered_count"],
            "discovery_time_max": result["discovery_time_max"],
            "return_physical_connectivity_pct": result["return_root_pct"],
            "return_lgg_connectivity_pct": result["return_lgg_pct"],
            "min_los_clearance": result["min_los"],
            "min_obstacle_clearance": result["min_clearance"],
            "min_robot_clearance": result["min_robot_clearance"],
            "max_network_diameter": result["max_graph_diameter"],
            "final_recovery_max_dist": result["final_recovery_max_dist"],
            "qp_feasible_pct": result["qp_feasible_pct"],
            "max_qp_violation": result["max_qp_violation"],
            "max_observer_position_rmse": result["observer_position_rmse"],
            "max_observer_velocity_rmse": result["observer_velocity_rmse"],
            "mean_observer_velocity_rmse": result["observer_velocity_mean_rmse"],
        })

    with open(output_csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    full_summary = {}
    for label in ("smooth_lgg_los_constrained", "transport_only"):
        sub = [r for r in rows if r["controller"] == label]
        full_summary[label] = {
            "n": len(sub),
            "all_discovered_count": sum(bool(r["all_discovered"]) for r in sub),
            "discovery_time_max": _stats_block([float(r["discovery_time_max"]) for r in sub]),
            "return_physical_connectivity_pct": _stats_block([float(r["return_physical_connectivity_pct"]) for r in sub]),
            "return_lgg_connectivity_pct": _stats_block([float(r["return_lgg_connectivity_pct"]) for r in sub]),
            "min_robot_clearance": _stats_block([float(r["min_robot_clearance"]) for r in sub]),
            "max_network_diameter": _stats_block([float(r["max_network_diameter"]) for r in sub]),
            "final_recovery_max_dist": _stats_block([float(r["final_recovery_max_dist"]) for r in sub]),
            "qp_feasible_pct": _stats_block([float(r["qp_feasible_pct"]) for r in sub]),
            "max_qp_violation": _stats_block([float(r["max_qp_violation"]) for r in sub]),
            "max_observer_position_rmse": _stats_block([float(r["max_observer_position_rmse"]) for r in sub]),
            "max_observer_velocity_rmse": _stats_block([float(r["max_observer_velocity_rmse"]) for r in sub]),
            "mean_observer_velocity_rmse": _stats_block([float(r["mean_observer_velocity_rmse"]) for r in sub]),
        }

    with open(os.path.join(result_dir, "connectivity_open_20seeds_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(full_summary, handle, indent=2)

    cfg_ref = Config()
    complete = [r for r in rows if r["controller"] == "smooth_lgg_los_constrained"]
    obs_summary = {
        "n_seeds": len(complete),
        "observer_kd1": cfg_ref.observer_kd1,
        "observer_kd2": cfg_ref.observer_kd2,
        "observer_mu": cfg_ref.observer_mu,
        "observer_sign_eps": cfg_ref.observer_sign_eps,
        "complete_all_discovered": sum(bool(r["all_discovered"]) for r in complete),
        "complete_max_observer_position_rmse_mean": float(statistics.mean(float(r["max_observer_position_rmse"]) for r in complete)),
        "complete_max_observer_velocity_rmse_mean": float(statistics.mean(float(r["max_observer_velocity_rmse"]) for r in complete)),
        "complete_mean_observer_velocity_rmse_mean": float(statistics.mean(float(r["mean_observer_velocity_rmse"]) for r in complete)),
    }
    with open(os.path.join(result_dir, "connectivity_open_20seeds_observer_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(obs_summary, handle, indent=2)

    print(output_csv)
    print(json.dumps(full_summary, indent=2))


if __name__ == "__main__":
    main()
