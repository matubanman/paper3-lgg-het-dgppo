"""Compare Smooth LoS-Gabriel vs Binary Hard LoS-Gabriel topology switching."""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import (
    Config,
    compute_hard_lgg_weights,
    compute_lgg_weights,
    obstacle_retrieval_scene,
    run_episode,
)
from los_scene_sim import information_graph


def main() -> None:
    rows = []
    ablation_rows = []
    scene = obstacle_retrieval_scene()
    for topology in ("smooth", "hard"):
        for seed in range(5):
            cfg = Config()
            cfg.dt = 0.10
            cfg.coverage_horizon = 45.0
            cfg.total_horizon = 90.0
            result = run_episode(
                seed=seed,
                constrained=True,
                cfg=cfg,
                scene=scene,
                topology=topology,
            )
            ablation_rows.append({
                "topology": topology,
                "seed": seed,
                "all_discovered": result["all_discovered"],
                "discovered_count": result["discovered_count"],
                "discovery_time_max": result["discovery_time_max"],
                "return_physical_connectivity_pct": result["return_root_pct"],
                "return_lgg_connectivity_pct": result["return_lgg_pct"],
                "min_los_clearance": result["min_los"],
                "min_robot_clearance": result["min_robot_clearance"],
                "qp_feasible_pct": result["qp_feasible_pct"],
                "max_qp_violation": result["max_qp_violation"],
                "max_network_diameter": result["max_graph_diameter"],
            })

            rng = np.random.default_rng(seed + 1000)
            graph_cfg = type("GraphCfg", (), {
                "sensing_range": cfg.sensing_range,
                "los_margin": cfg.los_margin,
            })()
            previous = None
            switch_events = 0
            switched_edges = 0
            history = result["history"]
            for pos, modes in zip(history["position"], history["mode"]):
                active = [int(m) == 1 for m in modes]
                adjacency, clearance, distance = information_graph(pos, scene, graph_cfg)
                noisy_dist = np.maximum(0.0, distance + rng.normal(0.0, cfg.measurement_std, size=distance.shape))
                noisy_clear = np.maximum(0.0, clearance + rng.normal(0.0, cfg.measurement_std, size=clearance.shape))
                observed = np.full((len(pos), len(pos), 2), np.nan)
                for i in range(len(pos)):
                    for j in np.flatnonzero(adjacency[i]):
                        observed[i, int(j)] = pos[int(j)] + rng.normal(0.0, cfg.measurement_std, size=2)
                if topology == "hard":
                    _, weights = compute_hard_lgg_weights(
                        adjacency, noisy_dist, noisy_clear, active, cfg,
                        observed_position=observed, scene=scene, observer_origins=pos,
                    )
                    edge_set = weights > 0.5
                else:
                    _, weights = compute_lgg_weights(
                        adjacency, noisy_dist, noisy_clear, active, cfg,
                        observed_position=observed, scene=scene, observer_origins=pos,
                    )
                    edge_set = weights > cfg.lgg_active_threshold
                if previous is not None:
                    changed = np.triu(edge_set != previous, 1)
                    n_changed = int(np.count_nonzero(changed))
                    switched_edges += n_changed
                    switch_events += int(n_changed > 0)
                previous = edge_set
            rows.append({
                "topology": topology,
                "seed": seed,
                "switch_events": switch_events,
                "switched_edge_transitions": switched_edges,
            })

    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    switch_csv = os.path.join(result_dir, "connectivity_topology_switch_counts.csv")
    with open(switch_csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    ablation_csv = os.path.join(result_dir, "connectivity_topology_ablation.csv")
    with open(ablation_csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(ablation_rows[0]))
        writer.writeheader()
        writer.writerows(ablation_rows)

    summary = {}
    for topology in ("smooth", "hard"):
        sub_s = [r for r in rows if r["topology"] == topology]
        sub_a = [r for r in ablation_rows if r["topology"] == topology]
        summary[topology] = {
            "n": len(sub_s),
            "switch_events_mean": float(statistics.mean(float(r["switch_events"]) for r in sub_s)),
            "switch_events_sd": float(statistics.stdev(float(r["switch_events"]) for r in sub_s)),
            "switched_edge_transitions_mean": float(statistics.mean(float(r["switched_edge_transitions"]) for r in sub_s)),
            "switched_edge_transitions_sd": float(statistics.stdev(float(r["switched_edge_transitions"]) for r in sub_s)),
            "qp_feasible_pct_mean": float(statistics.mean(float(r["qp_feasible_pct"]) for r in sub_a)),
            "return_physical_connectivity_pct_mean": float(statistics.mean(float(r["return_physical_connectivity_pct"]) for r in sub_a)),
        }
    with open(os.path.join(result_dir, "connectivity_topology_ablation_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)
    print(switch_csv)
    print(json.dumps(summary, indent=2))


if __name__ == "__main__":
    main()
