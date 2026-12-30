"""Exogenous redundant-LOS-edge dropout diagnostic.

The test removes one edge that is redundant at the start of a prescribed
window. It evaluates whether the remaining physical graph and the reconstructed
graph stay leader-connected. The test is descriptive and is not used to extend
the formal theorem beyond its maintained-edge assumptions.
"""

from __future__ import annotations

import csv
import os
import sys

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


def main() -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    rows = []
    for seed in range(10):
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=scene,
                             forced_dropout=True, dropout_window=(50.0, 55.0))
        rows.append({
            "seed": seed,
            "dropout_window": "50.0-55.0",
            "dropout_edge": str(result["forced_dropout_edge"]),
            "dropout_applied": result["forced_dropout_seen"],
            "all_discovered": result["all_discovered"],
            "return_physical_connectivity_pct": result["return_root_pct"],
            "return_lgg_connectivity_pct": result["return_lgg_pct"],
            "qp_feasible_pct": result["qp_feasible_pct"],
            "max_qp_violation": result["max_qp_violation"],
        })
    output = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                          "connectivity_edge_dropout_10seeds.csv")
    with open(output, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(output)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()
