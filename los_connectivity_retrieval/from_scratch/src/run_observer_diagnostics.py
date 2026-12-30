"""Regenerate all secondary diagnostics after adding the local URED observer."""

from __future__ import annotations

import csv
import os
import sys
from concurrent.futures import ProcessPoolExecutor

sys.path.insert(0, os.path.dirname(__file__))
from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode
from los_scene_sim import Scene


def make_cfg() -> Config:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    return cfg


def run_case(task):
    kind = task[0]
    seed = task[1]
    cfg = make_cfg()
    base = open_retrieval_scene()
    if kind == "noise":
        scale = float(task[2])
        cfg.measurement_std = 0.004 * scale
        cfg.bearing_std = 0.006 * scale
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=base)
        return kind, task, cfg, result
    if kind == "team":
        follower_count = int(task[2])
        scene = Scene(base.name + f"_{follower_count}", base.bounds,
                      base.obstacles.copy(), base.waypoints.copy(),
                      base.starts[:follower_count + 1].copy())
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=scene)
        return kind, task, cfg, result
    if kind == "topology":
        topology = task[2]
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=base,
                             topology=topology)
        return kind, task, cfg, result
    if kind == "dropout":
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=base,
                             forced_dropout=True, dropout_window=(50.0, 55.0))
        return kind, task, cfg, result
    raise ValueError(kind)


def write_csv(path, rows):
    with open(path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    tasks = []
    tasks += [("noise", seed, scale) for scale in (0.0, 1.0, 2.0, 3.0)
              for seed in range(3)]
    tasks += [("team", seed, count) for count in (2, 3, 4, 5, 6)
              for seed in range(3)]
    tasks += [("topology", seed, topology) for topology in ("smooth", "hard")
              for seed in range(3)]
    tasks += [("dropout", seed) for seed in range(10)]
    outputs = {"noise": [], "team": [], "topology": [], "dropout": []}
    with ProcessPoolExecutor(max_workers=4) as executor:
        completed = list(executor.map(run_case, tasks))
    for kind, task, cfg, result in completed:
        seed = task[1]
        common = {
            "all_discovered": result["all_discovered"],
            "discovered_count": result["discovered_count"],
            "discovery_time_max": result["discovery_time_max"],
            "return_physical_connectivity_pct": result["return_root_pct"],
            "return_lgg_connectivity_pct": result["return_lgg_pct"],
            "min_los_clearance": result["min_los"],
            "qp_feasible_pct": result["qp_feasible_pct"],
            "max_qp_violation": result["max_qp_violation"],
            "max_observer_position_rmse": result["observer_position_rmse"],
            "max_observer_velocity_rmse": result["observer_velocity_rmse"],
        }
        if kind == "noise":
            scale = float(task[2])
            outputs[kind].append({"noise_scale": scale, "seed": seed,
                                  "measurement_std": cfg.measurement_std,
                                  "bearing_std": cfg.bearing_std, **common})
        elif kind == "team":
            outputs[kind].append({"follower_count": int(task[2]), "seed": seed,
                                  "max_network_diameter": result["max_graph_diameter"],
                                  **common})
        elif kind == "topology":
            outputs[kind].append({"topology": task[2], "seed": seed,
                                  "max_network_diameter": result["max_graph_diameter"],
                                  **common})
        else:
            outputs[kind].append({"seed": seed,
                                  "dropout_window": "50.0-55.0",
                                  "dropout_edge": str(result["forced_dropout_edge"]),
                                  "dropout_applied": result["forced_dropout_seen"],
                                  **common})
    write_csv(os.path.join(result_dir, "connectivity_noise_sweep.csv"), outputs["noise"])
    write_csv(os.path.join(result_dir, "connectivity_team_size_sweep.csv"), outputs["team"])
    write_csv(os.path.join(result_dir, "connectivity_topology_ablation.csv"), outputs["topology"])
    write_csv(os.path.join(result_dir, "connectivity_edge_dropout_10seeds.csv"), outputs["dropout"])
    print("secondary observer diagnostics written")


if __name__ == "__main__":
    main()
