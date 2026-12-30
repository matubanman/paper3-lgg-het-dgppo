"""Create local vector figures for the revised connectivity manuscript."""

# Academic Figure Skill Asset Confirmation
# (a) architecture schematic -> cross-type inherit -> native local rendering
# (b) topology snapshots -> cross-type inherit -> native local rendering
# (c) quantitative diagnostics -> cross-type inherit -> native local rendering
# The project has no external figure asset directory. These figures are drawn
# from the recorded simulator outputs and exported as vector PDF masters with
# PNG previews.

from __future__ import annotations

import os
import sys

import matplotlib as mpl
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch
import numpy as np

from connectivity_retrieval_sim import Config, compute_lgg_weights, open_retrieval_scene, run_episode
from los_scene_sim import information_graph, polyline_sample


mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8,
    "axes.labelsize": 8,
    "axes.titlesize": 9,
    "legend.fontsize": 7,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
    "axes.spines.top": False,
    "axes.spines.right": False,
})


def save_both(fig: plt.Figure, stem: str) -> None:
    fig.savefig(stem + ".pdf", bbox_inches="tight")
    fig.savefig(stem + ".png", dpi=300, bbox_inches="tight")
    plt.close(fig)


def architecture(out_dir: str) -> None:
    fig, ax = plt.subplots(figsize=(10.5, 3.1))
    ax.set_xlim(0, 10.5)
    ax.set_ylim(0, 3.1)
    ax.axis("off")
    boxes = [
        (0.25, 1.05, 1.55, 1.0, "Local sensing\nrange, bearing,\nLOS clearance\n+ URED observer", "#dbeafe"),
        (2.15, 1.05, 1.75, 1.0, "Stress and\ntwo-hop witness\ncalculation", "#dcfce7"),
        (4.25, 1.05, 1.75, 1.0, "Smooth LoS-Gabriel\nactive subgraph\n(no parent tree)", "#fef3c7"),
        (6.35, 1.05, 1.75, 1.0, "Traditional network\ntransport and local\nLOS realization", "#fce7f3"),
        (8.45, 1.05, 1.75, 1.0, "Differential-drive\nvelocity and\nwheel commands", "#ede9fe"),
    ]
    for x, y, w, h, text, color in boxes:
        patch = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.04,rounding_size=0.08",
                               facecolor=color, edgecolor="#334155", linewidth=1.0)
        ax.add_patch(patch)
        ax.text(x + w / 2, y + h / 2, text, ha="center", va="center", color="#0f172a")
    for x in [1.8, 3.9, 6.0, 8.1]:
        ax.add_patch(FancyArrowPatch((x, 1.55), (x + 0.35, 1.55), arrowstyle="-|>",
                                     mutation_scale=12, linewidth=1.2, color="#475569"))
    ax.text(5.25, 2.72, "No communication  |  no prescribed formation  |  time-varying LOS topology",
            ha="center", va="center", fontsize=9, fontweight="bold", color="#0f172a")
    ax.text(5.25, 0.35, "physical LOS graph  →  connectivity-equivalent active subgraph  →  constrained traditional control",
            ha="center", va="center", fontsize=8, color="#475569")
    save_both(fig, os.path.join(out_dir, "connectivity_architecture"))


def topology_snapshots(out_dir: str) -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    result = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    h = result["history"]
    times = [0.0, 20.0, 45.0, 65.0]
    indices = [int(np.argmin(np.abs(h["time"] - t))) for t in times]
    fig, axes = plt.subplots(1, 4, figsize=(10.4, 2.8), sharex=True, sharey=True)
    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range,
                                      "los_margin": cfg.los_margin})()
    path = polyline_sample(scene.waypoints, spacing=0.025)
    for ax, idx, t in zip(axes, indices, times):
        pos = h["position"][idx]
        active = [int(m) == 1 for m in h["mode"][idx]]
        adjacency, clearance, distance = information_graph(pos, scene, graph_cfg)
        observed_position = np.full((len(pos), len(pos), 2), np.nan, dtype=float)
        for ii in range(len(pos)):
            for jj in np.flatnonzero(adjacency[ii]):
                observed_position[ii, int(jj)] = pos[int(jj)]
        _, weights = compute_lgg_weights(
            adjacency, distance, clearance, active, cfg,
            observed_position=observed_position, scene=scene)
        ax.plot(path[:, 0], path[:, 1], ls="--", lw=0.7, color="#94a3b8", alpha=0.6)
        for i in range(len(pos)):
            for j in range(i + 1, len(pos)):
                if adjacency[i, j]:
                    ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                            color="#cbd5e1", lw=0.6, zorder=1)
                if weights[i, j] > 1e-5:
                    ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                            color="#059669", lw=1.5, zorder=2)
        ax.scatter(pos[0, 0], pos[0, 1], s=48, c="#d97706", edgecolors="black", zorder=4)
        for i in range(1, len(pos)):
            ax.scatter(pos[i, 0], pos[i, 1], s=28,
                       c="#2563eb" if active[i] else "#94a3b8",
                       edgecolors="white", linewidths=0.4, zorder=3)
        ax.set_title(f"t = {t:.0f} s")
        ax.set_aspect("equal")
        ax.set_xlim(scene.bounds[0], scene.bounds[1])
        ax.set_ylim(scene.bounds[2], scene.bounds[3])
        ax.grid(alpha=0.15)
    axes[0].set_ylabel("y (m)")
    fig.supxlabel("x (m)", y=0.02)
    fig.suptitle("Physical LOS edges (gray) and Smooth LoS-Gabriel edges (green)", y=1.02, fontsize=10)
    save_both(fig, os.path.join(out_dir, "connectivity_topology_snapshots"))


def metrics(out_dir: str) -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    constrained = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)["history"]
    baseline = run_episode(seed=0, constrained=False, cfg=cfg, scene=scene)["history"]
    fig, axes = plt.subplots(1, 3, figsize=(9.0, 2.7), sharex=True)
    t = constrained["time"]
    colors = {"complete": "#059669", "transport only": "#64748b"}
    axes[0].plot(t, constrained["active_count"], color=colors["complete"], label="complete")
    axes[0].plot(t, baseline["active_count"], color=colors["transport only"], ls="--", label="transport only")
    axes[0].set_ylabel("active robots")
    axes[0].set_ylim(bottom=0)
    axes[0].legend(frameon=False, fontsize=7)
    axes[1].plot(t, 100.0 * constrained["root_connected"], color=colors["complete"], label="complete")
    axes[1].plot(t, 100.0 * baseline["root_connected"], color=colors["transport only"], ls="--", label="transport only")
    axes[1].set_ylabel("physical LOS connected (%)")
    axes[1].set_ylim(-5, 105)
    axes[2].plot(t, constrained["min_los"], color=colors["complete"], label="complete")
    axes[2].plot(t, baseline["min_los"], color=colors["transport only"], ls="--", label="transport only")
    axes[2].set_ylabel("minimum LOS clearance (m)")
    axes[2].set_xlabel("time (s)")
    for ax in axes:
        ax.axvline(cfg.coverage_horizon, color="#0f172a", lw=0.7, ls=":")
        ax.grid(alpha=0.15)
    fig.suptitle("Open-region development diagnostic", y=1.02, fontsize=10)
    save_both(fig, os.path.join(out_dir, "connectivity_metrics_open"))


def main() -> None:
    out_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(out_dir, exist_ok=True)
    architecture(out_dir)
    topology_snapshots(out_dir)
    metrics(out_dir)
    print(out_dir)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()

