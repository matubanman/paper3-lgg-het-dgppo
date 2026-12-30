"""Plot a convergence-oriented diagnostic from the independent simulator."""

from __future__ import annotations

import os
import sys

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np

from connectivity_retrieval_sim import Config, open_retrieval_scene, run_episode


mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8,
    "axes.labelsize": 8,
    "axes.titlesize": 9,
    "legend.fontsize": 7,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})


def error_norm(history: dict) -> np.ndarray:
    position = history["position"]
    mode = history["mode"]
    leader = position[:, 0, :][:, None, :]
    error = np.linalg.norm(position[:, 1:, :] - leader, axis=2)
    active = mode[:, 1:] == 1
    values = np.full(len(error), np.nan)
    for k in range(len(error)):
        if np.any(active[k]):
            values[k] = float(np.sqrt(np.mean(error[k, active[k]] ** 2)))
    return values


def main() -> None:
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = open_retrieval_scene()
    complete = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)["history"]
    baseline = run_episode(seed=0, constrained=False, cfg=cfg, scene=scene)["history"]
    t = complete["time"]
    fig, axes = plt.subplots(1, 2, figsize=(7.4, 2.8), sharex=True)
    axes[0].plot(t, error_norm(complete), color="#059669", label="complete")
    axes[0].plot(t, error_norm(baseline), color="#64748b", ls="--", label="transport only")
    axes[0].axvline(cfg.coverage_horizon, color="#0f172a", lw=0.7, ls=":")
    axes[0].set_ylabel("RMS follower-to-leader error (m)")
    axes[0].set_xlabel("time (s)")
    axes[0].legend(frameon=False)
    axes[0].grid(alpha=0.15)
    axes[1].plot(t, 100.0 * complete["root_connected"], color="#059669", label="complete")
    axes[1].plot(t, 100.0 * baseline["root_connected"], color="#64748b", ls="--", label="transport only")
    axes[1].axvline(cfg.coverage_horizon, color="#0f172a", lw=0.7, ls=":")
    axes[1].set_ylabel("physical LOS connected (%)")
    axes[1].set_xlabel("time (s)")
    axes[1].set_ylim(-5, 105)
    axes[1].grid(alpha=0.15)
    fig.suptitle("Transport-error and connectivity diagnostic", y=1.02)
    out_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    stem = os.path.join(out_dir, "connectivity_convergence_diagnostic")
    fig.savefig(stem + ".pdf", bbox_inches="tight")
    fig.savefig(stem + ".png", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(stem)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()
