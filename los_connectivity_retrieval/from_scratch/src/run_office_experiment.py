"""Run the mapped Office multi-seed retrieval benchmark (complete vs unconstrained).

Leader uses the static occupancy map offline to plan the clearance-monotone
patrol and return polylines. Followers remain strictly map-free and
communication-free. Reports discovery, global physical/LGG connectivity,
obstacle/robot clearances, zero-slack QP feasibility, and recovery convergence
across 10 independent seeds.
"""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, run_episode
from mission_scene import office_retrieval_scene


def make_office_benchmark_config() -> Config:
    cfg = Config()
    cfg.dt = 0.12
    cfg.sensing_range = 2.80
    cfg.switch_range = 1.55
    cfg.max_speed = 0.84
    cfg.leader_speed = 0.54
    cfg.path_lookahead_points = 14
    cfg.path_progress_search_points = 28
    cfg.coverage_horizon = 255.0
    cfg.total_horizon = 400.0
    return cfg


def _stats(vals: list[float]) -> dict:
    return {
        "mean": float(statistics.mean(vals)),
        "sample_sd": float(statistics.stdev(vals)) if len(vals) > 1 else 0.0,
        "min": float(min(vals)),
        "max": float(max(vals)),
    }


def _run_one(args):
    seed, constrained = args
    cfg = make_office_benchmark_config()
    scene = office_retrieval_scene()
    res = run_episode(seed=seed, constrained=constrained, cfg=cfg, scene=scene)
    h = res["history"]
    cov_conn = float(100.0 * (sum(bool(x) for x in h["root_connected"][~h["leader_phase"]]) / max(1, sum(~h["leader_phase"]))))
    return {
        "seed": seed,
        "controller": "complete" if constrained else "transport_only",
        "scene": scene.name,
        "map_resolution": scene.map_resolution,
        "dt": cfg.dt,
        "sensing_range": cfg.sensing_range,
        "coverage_horizon": cfg.coverage_horizon,
        "total_horizon": cfg.total_horizon,
        "all_discovered": res["all_discovered"],
        "discovered_count": res["discovered_count"],
        "discovery_time_max": res["discovery_time_max"],
        "patrol_physical_connectivity_pct": cov_conn,
        "return_physical_connectivity_pct": res["return_root_pct"],
        "return_lgg_connectivity_pct": res["return_lgg_pct"],
        "min_los_clearance": res["min_los"],
        "min_obstacle_clearance": res["min_clearance"],
        "min_body_clearance": res["min_clearance"] - cfg.body_radius - cfg.obstacle_buffer,
        "min_robot_clearance": res["min_robot_clearance"],
        "qp_feasible_pct": res["qp_feasible_pct"],
        "max_qp_violation": res["max_qp_violation"],
        "max_observer_position_rmse": res["observer_position_rmse"],
        "max_observer_velocity_rmse": res["observer_velocity_rmse"],
        "mean_observer_velocity_rmse": res["observer_velocity_mean_rmse"],
        "final_recovery_max_dist": res["final_recovery_max_dist"],
        "leader_return_dist_to_start": res["leader_return_dist_to_start"],
    }


def main() -> None:
    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)

    cases = [(seed, constrained) for constrained in (True, False) for seed in range(10)]
    workers = min(8, max(2, (os.cpu_count() or 4) - 1))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(_run_one, cases))

    out_10 = os.path.join(result_dir, "connectivity_office_10seeds.csv")
    with open(out_10, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    # Also synchronize legacy 3-seed file for backwards compatibility.
    rows_3 = [r for r in rows if r["controller"] == "complete" and int(r["seed"]) < 3]
    out_3 = os.path.join(result_dir, "connectivity_office_3seeds.csv")
    with open(out_3, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows_3[0]))
        writer.writeheader()
        writer.writerows(rows_3)

    summary = {}
    for label in ("complete", "transport_only"):
        sub = [r for r in rows if r["controller"] == label]
        disc_times = [float(r["discovery_time_max"]) for r in sub if r["discovery_time_max"] is not None]
        summary[label] = {
            "n": len(sub),
            "all_discovered_count": sum(bool(r["all_discovered"]) for r in sub),
            "discovered_count": _stats([float(r["discovered_count"]) for r in sub]),
            "discovery_time_max": _stats(disc_times) if disc_times else None,
            "patrol_physical_connectivity_pct": _stats([float(r["patrol_physical_connectivity_pct"]) for r in sub]),
            "return_physical_connectivity_pct": _stats([float(r["return_physical_connectivity_pct"]) for r in sub]),
            "return_lgg_connectivity_pct": _stats([float(r["return_lgg_connectivity_pct"]) for r in sub]),
            "min_los_clearance": _stats([float(r["min_los_clearance"]) for r in sub]),
            "min_obstacle_clearance": _stats([float(r["min_obstacle_clearance"]) for r in sub]),
            "min_body_clearance": _stats([float(r["min_body_clearance"]) for r in sub]),
            "min_robot_clearance": _stats([float(r["min_robot_clearance"]) for r in sub]),
            "qp_feasible_pct": _stats([float(r["qp_feasible_pct"]) for r in sub]),
            "max_qp_violation": _stats([float(r["max_qp_violation"]) for r in sub]),
            "final_recovery_max_dist": _stats([float(r["final_recovery_max_dist"]) for r in sub]),
            "leader_return_dist_to_start": _stats([float(r["leader_return_dist_to_start"]) for r in sub]),
            "mean_observer_velocity_rmse": _stats([float(r["mean_observer_velocity_rmse"]) for r in sub]),
            "max_observer_velocity_rmse": _stats([float(r["max_observer_velocity_rmse"]) for r in sub]),
        }

    with open(os.path.join(result_dir, "connectivity_office_10seeds_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)

    print(out_10)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
