"""Plot the independent twenty-seed sparse-obstacle diagnostic."""

from __future__ import annotations

import csv
import os
import statistics

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np

# Academic Figure Skill Asset Confirmation
# (a) obstacle-stress outcome panels -> cross-type inherit -> native local rendering
# All seed values are shown. Means use open black markers and error bars use
# sample standard deviations. The figure is descriptive and carries no safety
# certification.

mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8,
    "axes.labelsize": 8,
    "axes.titlesize": 9,
    "legend.fontsize": 7,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})


def main() -> None:
    root = os.path.dirname(os.path.dirname(__file__))
    result_dir = os.path.join(root, "results")
    path = os.path.join(result_dir, "connectivity_obstacles_20seeds.csv")
    with open(path, encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))

    metrics = [
        ("return_physical_connectivity_pct", "Return physical LOS connectivity (%)", "%"),
        ("min_body_clearance", "Minimum body clearance (m)", "m"),
        ("qp_feasible_pct", "Local realization feasibility (%)", "%"),
        ("max_qp_violation", "Maximum constraint residual", "simulator units"),
    ]
    colors = ["#059669", "#d97706", "#2563eb", "#dc2626"]
    fig, axes = plt.subplots(2, 2, figsize=(6.6, 4.8))
    x = np.arange(len(rows))
    for ax, (key, ylabel, unit), color in zip(axes.ravel(), metrics, colors):
        values = np.asarray([float(row[key]) for row in rows], dtype=float)
        mean = float(np.mean(values))
        sd = float(np.std(values, ddof=1)) if len(values) > 1 else 0.0
        ax.scatter(x, values, s=14, color=color, alpha=0.85,
                   edgecolor="white", linewidth=0.35, zorder=3)
        ax.axhline(mean, color="#111827", linewidth=1.0, linestyle="--",
                   label=f"mean = {mean:.3g}")
        ax.fill_between([-0.5, len(rows) - 0.5], mean - sd, mean + sd,
                        color="#111827", alpha=0.08, label=f"±SD = {sd:.3g}")
        ax.set_xlabel("seed")
        ax.set_ylabel(ylabel)
        ax.set_xlim(-0.8, len(rows) - 0.2)
        ax.grid(axis="y", alpha=0.15)
        ax.legend(frameon=False, loc="best")
    axes[0, 0].set_ylim(95, 101)
    axes[0, 1].set_ylim(-0.04, 0.11)
    axes[1, 0].set_ylim(94, 100.5)
    fig.suptitle("Sparse-obstacle stress benchmark, 20 independent seeds", y=0.995)
    fig.tight_layout()
    stem = os.path.join(result_dir, "connectivity_obstacles_20seeds_summary")
    fig.savefig(stem + ".pdf", bbox_inches="tight")
    fig.savefig(stem + ".png", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(stem)


if __name__ == "__main__":
    main()
