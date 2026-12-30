"""Validate the component-equivalence diagnostic on recorded trajectories."""

from __future__ import annotations

import json
import os
import sys

import numpy as np

from connectivity_retrieval_sim import Config, compute_lgg_weights, open_retrieval_scene, run_episode
from los_scene_sim import information_graph


def connected(adjacency: np.ndarray, active: list[bool]) -> bool:
    indices = [i for i, flag in enumerate(active) if flag]
    if not indices or 0 not in indices:
        return False
    seen = {0}
    queue = [0]
    while queue:
        i = queue.pop(0)
        for j in np.flatnonzero(adjacency[i]):
            j = int(j)
            if j in indices and j not in seen:
                seen.add(j)
                queue.append(j)
    return len(seen) == len(indices)


def main() -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range,
                                      "los_margin": cfg.los_margin})()
    result = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    history = result["history"]
    checks = 0
    failures = 0
    for positions, modes in zip(history["position"], history["mode"]):
        active = [int(mode) == 1 for mode in modes]
        adjacency, clearance, distance = information_graph(positions, scene, graph_cfg)
        _, weights = compute_lgg_weights(adjacency, distance, clearance, active, cfg)
        physical = connected(adjacency, active)
        lgg = connected(weights > 1e-5, active)
        if physical:
            checks += 1
            failures += int(not lgg)
    report = {
        "trajectory": "connectivity_retrieval_open_seed0",
        "physical_connected_frames_checked": checks,
        "component_equivalence_failures": failures,
        "pass": failures == 0,
    }
    target = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                          "lgg_component_equivalence_report.json")
    with open(target, "w", encoding="utf-8") as handle:
        json.dump(report, handle, indent=2)
    print(json.dumps(report, indent=2))
    if failures:
        raise SystemExit(1)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()

