"""Regenerate comparative IEEE publication vector figures for paper3 with the APF-LOS external baseline.

Preserves 100% of frozen Proposed Complete & Transport-Only multi-seed CSV data and Seed-0
trajectories (loaded from the frozen archive simulator) while adding the classical APF-LOS
external baseline [1], [3], [4], [10] to:
  - Fig. 3: connectivity_open_20seeds_summary.pdf (3.50 in single-column)
  - Fig. 4: connectivity_convergence_diagnostic.pdf (3.50 in single-column)
  - Fig. 5: connectivity_obstacles_20seeds_summary.pdf (3.50 in single-column)
  - Fig. 6: connectivity_office_retrieval_figure.pdf (7.16 in double-column)

Outputs vector PDFs (embedded Type 42 STIX fonts) directly to both:
  - /home/c216/lwa/rl/拓展/重构结构paper3/paper3/figure/
  - /home/c216/lwa/rl/拓展/LOS_Connectivity_Retrieval_Complete_Package/from_scratch/results/
"""

from __future__ import annotations

import csv
import os
import statistics
import sys
import types
import zipfile
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from apf_los_baseline import APFLOSParams, run_apf_los_episode
from los_scene_sim import information_graph
from mission_scene import office_retrieval_scene
from run_office_experiment import make_office_benchmark_config


IEEE_SINGLE_W = 3.50
IEEE_DOUBLE_W = 7.16

PALETTE = {
    "ours": "#0B4F8A",
    "apf": "#D97706",
    "baseline": "#C84B4B",
    "lgg": "#1E7B4F",
    "leader": "#D97706",
    "phys_edge": "#94A3B8",
    "wait": "#94A3B8",
    "obs_fill": "#DCE0E4",
    "obs_edge": "#64748B",
    "ink": "#111827",
}


def load_frozen_paper_sim():
    """Load the exact frozen 12-29 simulator from archive for Seed-0 Proposed trajectory fidelity."""
    pkg_zip = Path("/home/c216/lwa/rl/拓展/LOS_Connectivity_Retrieval_Complete_Package.zip")
    with zipfile.ZipFile(pkg_zip) as zf:
        code = zf.read("from_scratch/src/connectivity_retrieval_sim.py").decode("utf-8")
    mod = types.ModuleType("frozen_paper_sim")
    exec(code, mod.__dict__)
    return mod


def apply_ieee_rcparams() -> None:
    plt.rcParams.update({
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "font.family": "STIXGeneral",
        "mathtext.fontset": "stix",
        "font.size": 7.5,
        "axes.titlesize": 7.8,
        "axes.labelsize": 7.4,
        "xtick.labelsize": 6.7,
        "ytick.labelsize": 6.8,
        "legend.fontsize": 6.5,
        "axes.linewidth": 0.55,
        "grid.linewidth": 0.40,
        "path.simplify": False,
        "lines.solid_capstyle": "round",
        "axes.spines.top": False,
        "axes.spines.right": False,
    })


def save_targets(fig: plt.Figure, name: str, paper_fig_dir: Path, result_dir: Path) -> None:
    paper_fig_dir.mkdir(parents=True, exist_ok=True)
    result_dir.mkdir(parents=True, exist_ok=True)
    fig.savefig(str(paper_fig_dir / f"{name}.pdf"), dpi=300, metadata={"CreationDate": None})
    fig.savefig(str(result_dir / f"{name}.pdf"), dpi=300, metadata={"CreationDate": None})
    fig.savefig(str(result_dir / f"{name}.png"), dpi=300)
    plt.close(fig)


def read_csv_rows(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def make_fig3_open_summary(result_dir: Path, paper_fig_dir: Path) -> None:
    """Fig. 3: Single-column 3-controller Open 20-seed summary (Proposed, APF-LOS, Transport-Only)."""
    apply_ieee_rcparams()
    base_rows = read_csv_rows(result_dir / "connectivity_open_20seeds.csv")
    apf_rows = read_csv_rows(result_dir / "connectivity_apf_los_open_20seeds.csv")

    grouped = {
        "Proposed": [r for r in base_rows if r["controller"] == "smooth_lgg_los_constrained"],
        "APF-LOS": apf_rows,
        "Transp.": [r for r in base_rows if r["controller"] == "transport_only"],
    }

    fig_w, fig_h = IEEE_SINGLE_W, 2.42
    fig, axes = plt.subplots(1, 2, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.145, right=0.985, bottom=0.185, top=0.77, wspace=0.40)

    keys_order = ["Proposed", "APF-LOS", "Transp."]
    x_labels = ["Proposed", "APF-\nLOS", "Transp.\nOnly"]
    legend_labels = ["Proposed complete", "APF-LOS", "Transport only"]
    colors = [PALETTE["ours"], PALETTE["apf"], PALETTE["baseline"]]
    markers = ["o", "s", "^"]
    panels = [
        ("max_network_diameter", "Max Network Diameter (m)", "(a) Spread ($n=20$)"),
        ("final_recovery_max_dist", "Final Cluster Radius (m)", "(b) Cluster Radius ($n=20$)"),
    ]

    x = np.arange(3)
    legend_handles = []
    legend_texts = []

    for col_idx, (ax, (key, ylabel, title)) in enumerate(zip(axes, panels)):
        for idx, ctrl_key in enumerate(keys_order):
            vals = np.asarray([float(r[key]) for r in grouped[ctrl_key]], dtype=float)
            mean_v = float(np.mean(vals))
            sd_v = float(np.std(vals, ddof=1))
            jitter = np.linspace(-0.15, 0.15, len(vals))
            sc = ax.scatter(
                np.full(vals.shape, x[idx]) + jitter,
                vals,
                s=12,
                marker=markers[idx],
                color=colors[idx],
                edgecolors="white",
                linewidths=0.28,
                alpha=0.84,
                zorder=3,
            )
            eb = ax.errorbar(
                x[idx],
                mean_v,
                yerr=sd_v,
                fmt="D",
                color=PALETTE["ink"],
                markerfacecolor="white",
                markeredgecolor=PALETTE["ink"],
                markersize=3.5,
                capsize=2.3,
                linewidth=0.82,
                zorder=4,
            )
            if col_idx == 0:
                legend_handles.append(sc)
                legend_texts.append(legend_labels[idx])
                if idx == 2:
                    legend_handles.append(eb)
                    legend_texts.append("Mean $\\pm$ SD")

        ax.set_xticks(x)
        ax.set_xticklabels(x_labels)
        ax.set_xlim(-0.48, 2.48)
        ax.set_ylabel(ylabel, labelpad=2)
        ax.set_title(title, pad=4)
        ax.grid(axis="y", alpha=0.20)

    fig.legend(
        legend_handles,
        legend_texts,
        loc="upper center",
        bbox_to_anchor=(0.53, 0.995),
        ncol=2,
        frameon=False,
        columnspacing=1.2,
        handletextpad=0.35,
    )
    save_targets(fig, "connectivity_open_20seeds_summary", paper_fig_dir, result_dir)


def make_fig4_convergence_diagnostic(result_dir: Path, paper_fig_dir: Path, fsim) -> None:
    """Fig. 4: Extended 115 s time-domain Open diagnostics comparing Proposed, APF-LOS, Transport-Only."""
    apply_ieee_rcparams()
    cfg = fsim.Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 115.0
    scene = fsim.open_retrieval_scene()

    h_comp = fsim.run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)["history"]
    h_base = fsim.run_episode(seed=0, constrained=False, cfg=cfg, scene=scene)["history"]
    h_apf = run_apf_los_episode(seed=0, cfg=cfg, scene=scene, apf_cfg=APFLOSParams())["history"]
    t = h_comp["time"]

    def rms_leader_dist(hist: dict) -> np.ndarray:
        pos = hist["position"]
        mode = hist["mode"]
        err = np.linalg.norm(pos[:, 1:, :] - pos[:, 0:1, :], axis=2)
        act = mode[:, 1:] == 1
        out = np.full(len(t), np.nan)
        for k in range(len(t)):
            if np.any(act[k]):
                out[k] = float(np.sqrt(np.mean(err[k, act[k]] ** 2)))
        return out

    fig, axes = plt.subplots(1, 2, figsize=(IEEE_SINGLE_W, 2.45), dpi=300)
    fig.subplots_adjust(left=0.145, right=0.985, bottom=0.18, top=0.76, wspace=0.40)

    l1, = axes[0].plot(t, rms_leader_dist(h_comp), color=PALETTE["ours"], lw=1.15, label="Proposed complete")
    l2, = axes[0].plot(t, rms_leader_dist(h_apf), color=PALETTE["apf"], lw=1.05, ls="-.", label="APF-LOS")
    l3, = axes[0].plot(t, rms_leader_dist(h_base), color=PALETTE["baseline"], lw=1.0, ls="--", label="Transport only")
    axes[0].axvline(cfg.coverage_horizon, color=PALETTE["ink"], lw=0.65, ls=":")
    axes[0].axvline(95.7, color="#64748B", lw=0.65, ls="-.")
    axes[0].text(19.0, 3.45, "Patrol", fontsize=5.8, color=PALETTE["ink"], ha="center")
    axes[0].text(70.0, 3.45, "Return", fontsize=5.8, color=PALETTE["ink"], ha="center")
    axes[0].text(106.5, 3.45, "Dwell", fontsize=5.8, color="#475569", ha="center")
    axes[0].set_ylim(0.35, 3.75)
    axes[0].set_xlabel("Time (s)", labelpad=2)
    axes[0].set_ylabel("RMS Leader Dist. (m)", labelpad=2)
    axes[0].set_title("(a) Transport & Recovery", pad=4)
    axes[0].grid(alpha=0.20)

    l4, = axes[1].plot(t, h_comp["observer_velocity_error"], color=PALETTE["lgg"], lw=1.00, label="URED vel. RMSE")
    axes[1].axvline(cfg.coverage_horizon, color=PALETTE["ink"], lw=0.65, ls=":")
    axes[1].axvline(95.7, color="#64748B", lw=0.65, ls="-.")
    axes[1].set_xlabel("Time (s)", labelpad=2)
    axes[1].set_ylabel("Observer Vel. RMSE (m/s)", labelpad=2)
    axes[1].set_title("(b) Local URED Error", pad=4)
    axes[1].grid(alpha=0.20)

    fig.legend(
        [l1, l2, l3, l4],
        ["Proposed complete", "APF-LOS", "Transport only", "URED vel. RMSE"],
        loc="upper center",
        bbox_to_anchor=(0.53, 0.995),
        ncol=2,
        frameon=False,
        columnspacing=1.0,
        handlelength=1.5,
    )
    save_targets(fig, "connectivity_convergence_diagnostic", paper_fig_dir, result_dir)


def make_fig5_obstacles_summary(result_dir: Path, paper_fig_dir: Path) -> None:
    """Fig. 5: Single-column 2x2 grid for 20-seed nonconvex obstacle stress benchmark with APF-LOS."""
    apply_ieee_rcparams()
    prop_rows = read_csv_rows(result_dir / "connectivity_obstacles_20seeds.csv")
    apf_rows = read_csv_rows(result_dir / "connectivity_apf_los_obstacles_20seeds.csv")
    x = np.arange(len(prop_rows))

    fig_w, fig_h = IEEE_SINGLE_W, 3.22
    fig, axes = plt.subplots(2, 2, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.160, right=0.985, bottom=0.125, top=0.80, wspace=0.42, hspace=0.46)

    # Panel (a): Wall Safety Margin (Proposed vs APF-LOS)
    ax = axes[0, 0]
    p_wall = np.asarray([float(r["min_body_clearance"]) for r in prop_rows], dtype=float)
    a_wall = np.asarray([float(r["min_body_clearance"]) for r in apf_rows], dtype=float)
    h_prop = ax.scatter(x, p_wall, s=11, marker="o", color=PALETTE["ours"], edgecolors="white", linewidths=0.25, zorder=3)
    ax.axhline(float(np.mean(p_wall)), color=PALETTE["ours"], lw=0.75, ls="--", zorder=4)
    ax.fill_between([-0.6, 19.6], float(np.mean(p_wall) - np.std(p_wall, ddof=1)),
                    float(np.mean(p_wall) + np.std(p_wall, ddof=1)), color=PALETTE["ours"], alpha=0.13, zorder=2)
    h_apf = ax.scatter(x, a_wall, s=11, marker="s", color=PALETTE["apf"], edgecolors="white", linewidths=0.25, alpha=0.85, zorder=3)
    ax.axhline(float(np.mean(a_wall)), color=PALETTE["apf"], lw=0.75, ls="-.", zorder=4)
    h_floor = ax.axhline(0.0, color=PALETTE["baseline"], lw=0.7, ls=":", zorder=2)
    ax.set_ylim(-0.015, 0.205)
    ax.set_xlim(-0.8, 19.8)
    ax.set_ylabel("Min Body Margin (m)", labelpad=2)
    ax.set_title("(a) Wall Safety Margin", pad=3)
    ax.grid(axis="y", alpha=0.20)

    # Panel (b): Pairwise Robot Separation (Proposed vs APF-LOS)
    ax = axes[0, 1]
    p_rob = np.asarray([float(r["min_robot_clearance"]) for r in prop_rows], dtype=float)
    a_rob = np.asarray([float(r["min_robot_clearance"]) for r in apf_rows], dtype=float)
    ax.scatter(x, p_rob, s=11, marker="o", color=PALETTE["ours"], edgecolors="white", linewidths=0.25, zorder=3)
    ax.axhline(float(np.mean(p_rob)), color=PALETTE["ours"], lw=0.75, ls="--", zorder=4)
    ax.fill_between([-0.6, 19.6], float(np.mean(p_rob) - np.std(p_rob, ddof=1)),
                    float(np.mean(p_rob) + np.std(p_rob, ddof=1)), color=PALETTE["ours"], alpha=0.13, zorder=2)
    ax.scatter(x, a_rob, s=11, marker="s", color=PALETTE["apf"], edgecolors="white", linewidths=0.25, alpha=0.85, zorder=3)
    ax.axhline(float(np.mean(a_rob)), color=PALETTE["apf"], lw=0.75, ls="-.", zorder=4)
    ax.axhline(0.0, color=PALETTE["baseline"], lw=0.7, ls=":", zorder=2)
    ax.set_ylim(-0.015, 0.205)
    ax.set_xlim(-0.8, 19.8)
    ax.set_ylabel("Min Robot Margin (m)", labelpad=2)
    ax.set_title("(b) Pairwise Separation", pad=3)
    ax.grid(axis="y", alpha=0.20)

    # Panel (c): Proposed 2-D QP Feasibility
    ax = axes[1, 0]
    p_qp = np.asarray([float(r["qp_feasible_pct"]) for r in prop_rows], dtype=float)
    ax.scatter(x, p_qp, s=11, marker="o", color="#6A4C93", edgecolors="white", linewidths=0.25, zorder=3)
    h_mean = ax.axhline(float(np.mean(p_qp)), color=PALETTE["ink"], lw=0.75, ls="--", zorder=4)
    ax.fill_between([-0.6, 19.6], float(np.mean(p_qp) - np.std(p_qp, ddof=1)),
                    float(np.mean(p_qp) + np.std(p_qp, ddof=1)), color="#6A4C93", alpha=0.13, zorder=2)
    ax.set_ylim(97.2, 100.4)
    ax.set_xlim(-0.8, 19.8)
    ax.set_xlabel("Seed Index ($n=20$)", labelpad=2)
    ax.set_ylabel("Zero-Slack Feasible (%)", labelpad=2)
    ax.set_title("(c) 2-D QP Feasibility", pad=3)
    ax.grid(axis="y", alpha=0.20)

    # Panel (d): Proposed Peak QP Slack
    ax = axes[1, 1]
    p_slk = np.asarray([float(r["max_qp_violation"]) for r in prop_rows], dtype=float)
    ax.scatter(x, p_slk, s=11, marker="o", color=PALETTE["lgg"], edgecolors="white", linewidths=0.25, zorder=3)
    ax.axhline(float(np.mean(p_slk)), color=PALETTE["ink"], lw=0.75, ls="--", zorder=4)
    ax.fill_between([-0.6, 19.6], float(np.mean(p_slk) - np.std(p_slk, ddof=1)),
                    float(np.mean(p_slk) + np.std(p_slk, ddof=1)), color=PALETTE["lgg"], alpha=0.13, zorder=2)
    ax.set_xlim(-0.8, 19.8)
    ax.set_xlabel("Seed Index ($n=20$)", labelpad=2)
    ax.set_ylabel("Max Slack Residual (m/s)", labelpad=2)
    ax.set_title("(d) Peak QP Slack", pad=3)
    ax.grid(axis="y", alpha=0.20)

    fig.legend(
        [h_prop, h_apf, h_mean, h_floor],
        ["Proposed ($20/20$ disc.)", "APF-LOS ($17/20$ disc.)", "Sample mean", "Safety floor ($0\\,\\mathrm{m}$)"],
        loc="upper center",
        bbox_to_anchor=(0.53, 0.995),
        ncol=2,
        frameon=False,
        columnspacing=0.9,
        handletextpad=0.35,
    )
    save_targets(fig, "connectivity_obstacles_20seeds_summary", paper_fig_dir, result_dir)


def make_fig6_office_flagship(result_dir: Path, paper_fig_dir: Path, fsim) -> None:
    """Fig. 6: Double-column Mapped Office 10-seed trajectories & 3-controller comparative outcomes."""
    apply_ieee_rcparams()
    cfg = make_office_benchmark_config()
    scene = office_retrieval_scene()
    res = fsim.run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    h = res["history"]

    rows = read_csv_rows(result_dir / "connectivity_office_10seeds.csv")
    apf_rows = read_csv_rows(result_dir / "connectivity_apf_los_office_10seeds.csv")
    comp_rows = [r for r in rows if r["controller"] == "complete"]
    base_rows = [r for r in rows if r["controller"] == "transport_only"]

    fig_w, fig_h = IEEE_DOUBLE_W, 3.60
    fig = plt.figure(figsize=(fig_w, fig_h), dpi=300)
    ax_map = fig.add_axes([0.068, 0.125, 0.465, 0.795])
    ax_conn = fig.add_axes([0.605, 0.600, 0.375, 0.320])
    ax_safe = fig.add_axes([0.605, 0.125, 0.375, 0.330])

    # Panel (a): Mapped Office Spatial Trajectories & Final Multi-Hop Chain
    bg = np.where(scene.occupancy, 0.22, 0.985)
    extent = [scene.bounds[0], scene.bounds[1], scene.bounds[2], scene.bounds[3]]
    ax_map.imshow(bg, cmap="gray", vmin=0.0, vmax=1.0, extent=extent, origin="upper",
                  interpolation="nearest", zorder=0)
    ax_map.spines["top"].set_visible(True)
    ax_map.spines["right"].set_visible(True)

    full_ref = np.vstack([scene.waypoints, scene.return_waypoints[1:]])
    ax_map.plot(full_ref[:, 0], full_ref[:, 1], color="#94A3B8", lw=0.75, ls="--", zorder=1, label="Map patrol loop")

    pos = h["position"]
    follower_palette = ["#2563EB", "#0EA5E9", "#0D9488", "#7C3AED", "#DB2777", "#4F46E5", "#059669"]
    for i in range(1, pos.shape[1]):
        ax_map.plot(pos[:, i, 0], pos[:, i, 1], color=follower_palette[(i - 1) % len(follower_palette)],
                    lw=0.65, alpha=0.72, zorder=2)
    ax_map.plot(pos[:, 0, 0], pos[:, 0, 1], color=PALETTE["leader"], lw=1.25, zorder=3, label="Leader trajectory")

    end_pos = pos[-1]
    end_act = [int(m) == 1 for m in h["mode"][-1]]
    g_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
    adj_end, clear_end, dist_end = information_graph(end_pos, scene, g_cfg)
    _, w_end = fsim.compute_lgg_weights(adj_end, dist_end, clear_end, end_act, cfg)
    for i in range(len(end_pos)):
        for j in range(i + 1, len(end_pos)):
            if end_act[i] and end_act[j] and w_end[i, j] > cfg.lgg_active_threshold:
                ax_map.plot([end_pos[i, 0], end_pos[j, 0]], [end_pos[i, 1], end_pos[j, 1]],
                            color=PALETTE["lgg"], lw=1.35, zorder=5)

    ax_map.scatter(scene.starts[1:, 0], scene.starts[1:, 1], s=22, marker="s", c="#2563EB",
                   edgecolors="white", linewidths=0.4, zorder=5, label="Follower starts (7)")
    ax_map.scatter(end_pos[1:, 0], end_pos[1:, 1], s=26, marker="^", c=PALETTE["lgg"],
                   edgecolors="white", linewidths=0.4, zorder=6, label="Retrieved followers")
    ax_map.scatter(end_pos[0, 0], end_pos[0, 1], s=44, marker="D", c=PALETTE["leader"],
                   edgecolors=PALETTE["ink"], linewidths=0.6, zorder=7, label="Leader at recovery")

    # Bottleneck callout matching original paper3 visual annotation
    ax_map.annotate(
        "0.52 m doorway\nbottleneck",
        xy=(5.6, -6.2),
        xytext=(1.6, -9.8),
        fontsize=6.1,
        fontweight="bold",
        color="#B91C1C",
        ha="center",
        va="center",
        bbox=dict(boxstyle="round,pad=0.26", facecolor="white", edgecolor="#DC2626", lw=0.75, alpha=0.95),
        arrowprops=dict(arrowstyle="->", color="#DC2626", lw=0.85, shrinkA=2, shrinkB=2),
        zorder=8,
    )

    ax_map.set_xlim(-14.6, 15.4)
    ax_map.set_ylim(-11.5, 10.6)
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_xlabel("$x$ (m)", labelpad=2)
    ax_map.set_ylabel("$y$ (m)", labelpad=2)
    ax_map.set_title("(a) Mapped Office Multi-Hop Retrieval ($30\\,\\mathrm{m}\\times 22\\,\\mathrm{m}$, Seed 0)", pad=4)
    ax_map.legend(loc="lower right", frameon=True, framealpha=0.93, fontsize=5.9, handlelength=1.3)

    # Panel (b): 10-Seed Comparative Connectivity & Discovery (Proposed vs APF-LOS vs Transport-Only)
    categories = ["Discovery", "Patrol LOS", "Return LOS", "QP Feas."]
    comp_means = [
        100.0 * statistics.mean(float(r["discovered_count"]) / 7.0 for r in comp_rows),
        statistics.mean(float(r["patrol_physical_connectivity_pct"]) for r in comp_rows),
        statistics.mean(float(r["return_physical_connectivity_pct"]) for r in comp_rows),
        statistics.mean(float(r["qp_feasible_pct"]) for r in comp_rows),
    ]
    comp_sds = [
        100.0 * statistics.stdev(float(r["discovered_count"]) / 7.0 for r in comp_rows),
        statistics.stdev(float(r["patrol_physical_connectivity_pct"]) for r in comp_rows),
        statistics.stdev(float(r["return_physical_connectivity_pct"]) for r in comp_rows),
        statistics.stdev(float(r["qp_feasible_pct"]) for r in comp_rows),
    ]
    apf_means = [
        100.0 * statistics.mean(float(r["discovered_count"]) / 7.0 for r in apf_rows),
        statistics.mean(float(r["patrol_physical_connectivity_pct"]) for r in apf_rows),
        statistics.mean(float(r["return_physical_connectivity_pct"]) for r in apf_rows),
    ]
    apf_sds = [
        100.0 * statistics.stdev(float(r["discovered_count"]) / 7.0 for r in apf_rows),
        statistics.stdev(float(r["patrol_physical_connectivity_pct"]) for r in apf_rows),
        statistics.stdev(float(r["return_physical_connectivity_pct"]) for r in apf_rows),
    ]
    base_means = [
        100.0 * statistics.mean(float(r["discovered_count"]) / 7.0 for r in base_rows),
        statistics.mean(float(r["patrol_physical_connectivity_pct"]) for r in base_rows),
        statistics.mean(float(r["return_physical_connectivity_pct"]) for r in base_rows),
    ]
    base_sds = [
        100.0 * statistics.stdev(float(r["discovered_count"]) / 7.0 for r in base_rows),
        statistics.stdev(float(r["patrol_physical_connectivity_pct"]) for r in base_rows),
        statistics.stdev(float(r["return_physical_connectivity_pct"]) for r in base_rows),
    ]

    xb = np.arange(len(categories))
    bw = 0.25
    ax_conn.bar(xb[:3] - bw, comp_means[:3], width=bw, yerr=comp_sds[:3], color=PALETTE["ours"],
                edgecolor=PALETTE["ink"], linewidth=0.45, capsize=1.8, label="Proposed ($n=10$)")
    ax_conn.bar(xb[3:4], comp_means[3:4], width=bw * 1.15, yerr=comp_sds[3:4], color=PALETTE["ours"],
                edgecolor=PALETTE["ink"], linewidth=0.45, capsize=1.8)
    ax_conn.bar(xb[:3], apf_means, width=bw, yerr=apf_sds, color=PALETTE["apf"],
                edgecolor=PALETTE["ink"], linewidth=0.45, hatch="..", capsize=1.8, label="APF-LOS ($n=10$)")
    ax_conn.bar(xb[:3] + bw, base_means, width=bw, yerr=base_sds, color=PALETTE["baseline"],
                edgecolor=PALETTE["ink"], linewidth=0.45, hatch="//", capsize=1.8, label="Transport only ($n=10$)")

    for k in range(3):
        ax_conn.text(xb[k] - bw, comp_means[k] + 3.0, f"{comp_means[k]:.0f}%", ha="center", va="bottom",
                     fontsize=5.3, fontweight="bold", color=PALETTE["ours"])
        apf_txt = f"{apf_means[k]:.0f}%" if apf_means[k] in (0.0, 100.0) else f"{apf_means[k]:.1f}%"
        ax_conn.text(xb[k], apf_means[k] + 3.0, apf_txt, ha="center", va="bottom",
                     fontsize=5.3, fontweight="bold", color="#9A3412")
        base_txt = f"{base_means[k]:.0f}%" if base_means[k] in (0.0, 100.0) else f"{base_means[k]:.1f}%"
        ax_conn.text(xb[k] + bw, base_means[k] + 3.0, base_txt, ha="center", va="bottom",
                     fontsize=5.3, fontweight="bold", color="#991B1B")
    ax_conn.text(xb[3], comp_means[3] + 3.5, f"{comp_means[3]:.1f}%", ha="center", va="bottom",
                 fontsize=5.5, fontweight="bold", color=PALETTE["ours"])

    ax_conn.set_xticks(xb)
    ax_conn.set_xticklabels(categories, fontsize=6.4)
    ax_conn.set_ylim(0, 134)
    ax_conn.set_ylabel("Percentage (%)", labelpad=2)
    ax_conn.set_title("(b) Office 10-Seed Task & Connectivity Summary", pad=4)
    ax_conn.legend(loc="upper right", frameon=True, framealpha=0.92, fontsize=5.6, ncol=3,
                   columnspacing=0.6, handletextpad=0.3, handlelength=1.2)
    ax_conn.grid(axis="y", alpha=0.20)

    # Panel (c): 10-Seed Minimum Safety Margins Across Office Seeds (Proposed vs APF-LOS Robot Separation)
    seed_x = np.arange(len(comp_rows))
    wall_c = [float(r["min_body_clearance"]) for r in comp_rows]
    rob_c = [float(r["min_robot_clearance"]) for r in comp_rows]
    apf_rob_c = [float(r["min_robot_clearance"]) for r in apf_rows]

    ax_safe.plot(seed_x, wall_c, "o-", color=PALETTE["ours"], lw=0.95, ms=3.2, label="Proposed wall $h^{\\mathrm{obs}}_{\\min}$")
    ax_safe.plot(seed_x, rob_c, "s--", color=PALETTE["lgg"], lw=0.95, ms=3.2, label="Proposed robot $h^{\\mathrm{col}}_{\\min}$")
    ax_safe.plot(seed_x, apf_rob_c, "d-.", color=PALETTE["apf"], lw=0.95, ms=3.3, label="APF-LOS robot $h^{\\mathrm{col}}_{\\min}$")
    ax_safe.axhline(0.0, color=PALETTE["baseline"], lw=0.75, ls=":")
    ax_safe.set_xticks(seed_x)
    ax_safe.set_xlabel("Seed Index ($n=10$)", labelpad=2)
    ax_safe.set_ylabel("Safety Margin (m)", labelpad=2)
    ax_safe.set_title("(c) Per-Seed Safety Margins vs. APF-LOS Doorway Jamming", pad=4)
    ax_safe.set_ylim(-0.108, 0.135)
    ax_safe.legend(loc="lower right", frameon=True, framealpha=0.92, ncol=3, fontsize=5.4,
                   columnspacing=0.55, handletextpad=0.28, handlelength=1.25)
    ax_safe.grid(alpha=0.20)

    save_targets(fig, "connectivity_office_retrieval_figure", paper_fig_dir, result_dir)


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    result_dir = root / "results"
    paper_fig_dir = Path("/home/c216/lwa/rl/拓展/重构结构paper3/paper3/figure")
    fsim = load_frozen_paper_sim()

    make_fig3_open_summary(result_dir, paper_fig_dir)
    make_fig4_convergence_diagnostic(result_dir, paper_fig_dir, fsim)
    make_fig5_obstacles_summary(result_dir, paper_fig_dir)
    make_fig6_office_flagship(result_dir, paper_fig_dir, fsim)
    print("Successfully updated Figs. 3, 4, 5, and 6 in", paper_fig_dir)


if __name__ == "__main__":
    main()
