"""Reproducible development experiment runner for the revised controller."""

from __future__ import annotations

import csv
import os
import sys

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


def main() -> None:
    cfg = Config()
    # The development suite uses a fixed physical sampling period and mission
    # horizon. These values are recorded here rather than hidden in a shell
    # command so that every result row is reproducible.
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    target = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                          "connectivity_open_3seeds.csv")
    os.makedirs(os.path.dirname(target), exist_ok=True)
    rows = []
    for constrained in (False, True):
        for seed in range(3):
            result = run_episode(seed=seed, constrained=constrained, cfg=cfg, scene=scene)
            rows.append({
                "seed": seed,
                "controller": "smooth_lgg_los_constrained" if constrained else "transport_only",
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
                "max_network_diameter": result["max_graph_diameter"],
                "qp_feasible_pct": result["qp_feasible_pct"],
                "max_qp_violation": result["max_qp_violation"],
                "max_observer_position_rmse": result["observer_position_rmse"],
                "max_observer_velocity_rmse": result["observer_velocity_rmse"],
            })
    with open(target, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(target)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()
