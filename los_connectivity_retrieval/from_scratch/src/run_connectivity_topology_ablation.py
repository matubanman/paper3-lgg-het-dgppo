import csv
import os
import sys
sys.path.insert(0, os.path.dirname(__file__))
from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode

rows = []
for topology in ("smooth", "hard"):
    for seed in range(3):
        cfg = Config()
        cfg.dt = 0.10
        cfg.coverage_horizon = 45.0
        cfg.total_horizon = 90.0
        result = run_episode(seed=seed, constrained=True, cfg=cfg,
                             scene=open_retrieval_scene(), topology=topology)
        rows.append({
            "topology": topology,
            "seed": seed,
            "all_discovered": result["all_discovered"],
            "discovered_count": result["discovered_count"],
            "discovery_time_max": result["discovery_time_max"],
            "return_physical_connectivity_pct": result["return_root_pct"],
            "return_lgg_connectivity_pct": result["return_lgg_pct"],
            "min_los_clearance": result["min_los"],
            "qp_feasible_pct": result["qp_feasible_pct"],
            "max_qp_violation": result["max_qp_violation"],
            "max_network_diameter": result["max_graph_diameter"],
        })
        print(topology, seed, rows[-1])
target = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                      "connectivity_topology_ablation.csv")
with open(target, "w", newline="", encoding="utf-8") as handle:
    writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
print(target)
