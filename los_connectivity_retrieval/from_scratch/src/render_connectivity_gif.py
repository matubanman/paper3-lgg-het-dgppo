"""Render a diagnostic GIF for the formation-free connectivity controller."""

from __future__ import annotations

import os
import sys

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import PillowWriter

from connectivity_retrieval_sim import Config, compute_lgg_weights, open_retrieval_scene, run_episode
from los_scene_sim import information_graph, polyline_sample


def main() -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    result = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    history = result["history"]
    positions = history["position"]
    modes = history["mode"]
    path = polyline_sample(scene.waypoints, spacing=0.025)
    return_path = polyline_sample(scene.waypoints[::-1], spacing=0.025)
    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range,
                                      "los_margin": cfg.los_margin})()

    output = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                          "connectivity_retrieval_open.gif")
    os.makedirs(os.path.dirname(output), exist_ok=True)
    fig, ax = plt.subplots(figsize=(7.2, 5.6), dpi=120)
    writer = PillowWriter(fps=10)
    with writer.saving(fig, output, dpi=120):
        for frame in range(0, len(positions), 5):
            ax.clear()
            ax.set_facecolor("#fbfdff")
            ax.plot(path[:, 0], path[:, 1], color="#94a3b8", lw=1.0,
                    ls="--", alpha=0.55, label="coverage path")
            ax.plot(return_path[:, 0], return_path[:, 1], color="#64748b", lw=1.0,
                    ls=":", alpha=0.55, label="return path")
            pos = positions[frame]
            active = [int(m) == 1 for m in modes[frame]]
            adjacency, clearance, distance = information_graph(pos, scene, graph_cfg)
            observed_position = np.full((len(pos), len(pos), 2), np.nan, dtype=float)
            for ii in range(len(pos)):
                for jj in np.flatnonzero(adjacency[ii]):
                    observed_position[ii, int(jj)] = pos[int(jj)]
            _, weights = compute_lgg_weights(
                adjacency, distance, clearance, active, cfg,
                observed_position=observed_position, scene=scene)
            for i in range(len(pos)):
                for j in range(i + 1, len(pos)):
                    if adjacency[i, j]:
                        ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                                color="#cbd5e1", lw=0.8, alpha=0.65, zorder=1)
                    if weights[i, j] > 1e-5:
                        ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                                color="#059669", lw=1.8, alpha=0.9, zorder=2)
            ax.scatter(pos[0, 0], pos[0, 1], s=95, c="#d97706", edgecolors="black",
                       linewidths=0.8, zorder=4, label="leader")
            if len(pos) > 1:
                wait = np.array([i for i in range(1, len(pos)) if not active[i]], dtype=int)
                act = np.array([i for i in range(1, len(pos)) if active[i]], dtype=int)
                if len(wait):
                    ax.scatter(pos[wait, 0], pos[wait, 1], s=50, c="#94a3b8",
                               edgecolors="white", linewidths=0.6, zorder=3, label="waiting")
                if len(act):
                    ax.scatter(pos[act, 0], pos[act, 1], s=55, c="#2563eb",
                               edgecolors="white", linewidths=0.6, zorder=3, label="active follower")
            phase = "return" if history["leader_phase"][frame] else "coverage"
            ax.set_title(f"Formation-free LOS connectivity with local URED observer  |  t={history['time'][frame]:.1f} s  |  {phase}")
            ax.set_xlim(scene.bounds[0], scene.bounds[1])
            ax.set_ylim(scene.bounds[2], scene.bounds[3])
            ax.set_aspect("equal", adjustable="box")
            ax.set_xlabel("x (m)")
            ax.set_ylabel("y (m)")
            ax.grid(alpha=0.18)
            handles, labels = ax.get_legend_handles_labels()
            by_label = dict(zip(labels, handles))
            ax.legend(by_label.values(), by_label.keys(), loc="upper right", fontsize=8,
                      frameon=True, framealpha=0.92)
            fig.tight_layout()
            writer.grab_frame()
    plt.close(fig)
    print(output)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()

