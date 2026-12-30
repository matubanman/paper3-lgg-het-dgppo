"""Plot the expanded twenty-seed open-region summary."""

# Academic Figure Skill Asset Confirmation
# (a) two-metric seed summary -> cross-type inherit -> native local rendering
# All 20 seed values are shown. Means use black open markers and error bars show
# sample standard deviations.

from __future__ import annotations

import csv
import os
import statistics
import sys

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np


mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8,
    "axes.labelsize": 8,
    "axes.titlesize": 9,
    "legend.fontsize": 7,
    "pdf.fonttype": 42,
    "ps.fonttype": 42,
})


def grouped(rows, controller, key):
    values = [float(row[key]) for row in rows if row["controller"] == controller]
    return statistics.mean(values), statistics.stdev(values)


def main() -> None:
    path = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results",
                        "connectivity_open_20seeds.csv")
    with open(path, encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    controllers = ["smooth_lgg_los_constrained", "transport_only"]
    labels = ["complete", "transport only"]
    colors = ["#059669", "#64748b"]
    metrics = [
        ("return_physical_connectivity_pct", "Return physical connectivity (%)"),
        ("max_network_diameter", "Maximum network diameter (m)"),
    ]
    fig, axes = plt.subplots(1, 2, figsize=(6.6, 2.8))
    x = np.arange(len(controllers))
    for ax, (key, ylabel) in zip(axes, metrics):
        means = []
        errors = []
        for controller in controllers:
            mean, sd = grouped(rows, controller, key)
            means.append(mean)
            errors.append(sd)
        for idx, controller in enumerate(controllers):
            values = np.asarray([float(row[key]) for row in rows
                                 if row["controller"] == controller], dtype=float)
            jitter = np.linspace(-0.12, 0.12, len(values))
            ax.scatter(np.full(values.shape, x[idx], dtype=float) + jitter, values,
                       s=14, color=colors[idx], edgecolor="white", linewidth=0.35,
                       alpha=0.9, zorder=3)
            ax.errorbar(x[idx], means[idx], yerr=errors[idx], fmt="o",
                        color="#111827", markerfacecolor="white",
                        markeredgecolor="#111827", markersize=5, capsize=3,
                        linewidth=1.0, zorder=4)
        ax.set_xticks(x, labels, rotation=12)
        ax.set_ylabel(ylabel)
        ax.grid(axis="y", alpha=0.15)
        if "connectivity" in key:
            ax.set_ylim(0, 110)
    fig.suptitle("Expanded open-region benchmark, 20 seeds", y=1.02)
    fig.tight_layout()
    out_dir = os.path.dirname(path)
    stem = os.path.join(out_dir, "connectivity_open_20seeds_summary")
    fig.savefig(stem + ".pdf", bbox_inches="tight")
    fig.savefig(stem + ".png", dpi=300, bbox_inches="tight")
    plt.close(fig)
    print(stem)


if __name__ == "__main__":
    sys.path.insert(0, os.path.dirname(__file__))
    main()
