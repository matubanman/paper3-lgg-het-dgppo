"""Generate IEEE Transactions publication-grade figures (Type 42 fonts, 1:1 dimensions).

Follows ieee-paper-plotting and scientific-visualization skills:
- Exact IEEE physical widths: 3.50 in (252.0 pt) single-column, 7.16 in (515.5 pt) double-column.
- Embedded TrueType Type 42 fonts (STIXGeneral + STIX math), zero Type 3 bitmap fonts.
- Analytical subplot margins (no bbox_inches='tight' canvas distortion).
- Colorblind-safe Okabe-Ito / high-contrast academic palette with redundant encodings.
- Explicit sample sizes (n), units, denominators, raw seed distributions, and mean +- SD.
"""

from __future__ import annotations

import csv
import json
import os
import statistics
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import (
    Config,
    compute_lgg_weights,
    obstacle_retrieval_scene,
    open_retrieval_scene,
    run_episode,
)
from los_scene_sim import information_graph, polyline_sample
from mission_scene import office_retrieval_scene
from run_office_experiment import make_office_benchmark_config


IEEE_SINGLE_W = 3.50
IEEE_DOUBLE_W = 7.16

PALETTE = {
    "ours": "#0B4F8A",
    "baseline": "#C84B4B",
    "lgg": "#1E7B4F",
    "leader": "#D97706",
    "phys_edge": "#94A3B8",
    "wait": "#94A3B8",
    "obs_fill": "#DCE0E4",
    "obs_edge": "#64748B",
    "ink": "#111827",
}


def apply_ieee_rcparams() -> None:
    plt.rcParams.update({
        "pdf.fonttype": 42,
        "ps.fonttype": 42,
        "font.family": "STIXGeneral",
        "mathtext.fontset": "stix",
        "font.size": 7.5,
        "axes.titlesize": 7.8,
        "axes.labelsize": 7.4,
        "xtick.labelsize": 6.8,
        "ytick.labelsize": 6.8,
        "legend.fontsize": 6.8,
        "axes.linewidth": 0.55,
        "grid.linewidth": 0.40,
        "path.simplify": False,
        "lines.solid_capstyle": "round",
        "axes.spines.top": False,
        "axes.spines.right": False,
    })


def save_ieee_figure(fig: plt.Figure, stem: Path, aliases: list[Path] | None = None) -> None:
    targets = [stem] + (aliases or [])
    for target in targets:
        fig.savefig(str(target) + ".pdf", dpi=300, metadata={"CreationDate": None})
        fig.savefig(str(target) + ".png", dpi=300)
    plt.close(fig)


def read_csv_rows(path: Path) -> list[dict]:
    with path.open("r", encoding="utf-8", newline="") as handle:
        return list(csv.DictReader(handle))


def make_topology_snapshots(result_dir: Path) -> None:
    """Fig. 2: Double-column 1x4 nonconvex obstacle topology evolution snapshots."""
    apply_ieee_rcparams()
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 90.0
    scene = obstacle_retrieval_scene()
    res = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    h = res["history"]

    times = [4.0, 22.0, 45.0, 74.0]
    titles = [
        "(a) $t = 4\\,\\mathrm{s}$ (Initial Discovery)",
        "(b) $t = 22\\,\\mathrm{s}$ (Corner Relay)",
        "(c) $t = 45\\,\\mathrm{s}$ (Patrol Turnaround)",
        "(d) $t = 74\\,\\mathrm{s}$ (Return Transport)",
    ]
    indices = [int(np.argmin(np.abs(h["time"] - t))) for t in times]
    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
    path = polyline_sample(scene.waypoints, spacing=0.03)

    fig_w, fig_h = IEEE_DOUBLE_W, 2.15
    fig, axes = plt.subplots(1, 4, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.055, right=0.992, bottom=0.175, top=0.805, wspace=0.10)

    for col, (ax, idx, title) in enumerate(zip(axes, indices, titles)):
        pos = h["position"][idx]
        active = [int(m) == 1 for m in h["mode"][idx]]
        adj, clear, dist = information_graph(pos, scene, graph_cfg)
        _, weights = compute_lgg_weights(adj, dist, clear, active, cfg)

        for obs in scene.obstacles:
            ox0, ox1, oy0, oy1 = map(float, obs)
            ax.add_patch(Rectangle(
                (ox0, oy0), ox1 - ox0, oy1 - oy0,
                facecolor=PALETTE["obs_fill"], edgecolor=PALETTE["obs_edge"],
                linewidth=0.55, zorder=1,
            ))

        ax.plot(path[:, 0], path[:, 1], ls="--", lw=0.65, color="#94A3B8", alpha=0.75, zorder=1,
                label="Leader reference" if col == 0 else None)

        phys_labeled = False
        lgg_labeled = False
        for i in range(len(pos)):
            if not active[i]:
                continue
            for j in range(i + 1, len(pos)):
                if not active[j]:
                    continue
                if adj[i, j]:
                    ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                            color="#CBD5E1", lw=0.75, ls=":", zorder=2,
                            label="Physical LOS chord" if (col == 0 and not phys_labeled) else None)
                    phys_labeled = True
                if weights[i, j] > cfg.lgg_active_threshold:
                    ax.plot([pos[i, 0], pos[j, 0]], [pos[i, 1], pos[j, 1]],
                            color=PALETTE["lgg"], lw=1.35, zorder=3,
                            label="Retained Smooth LGG" if (col == 0 and not lgg_labeled) else None)
                    lgg_labeled = True

        ax.scatter(pos[0, 0], pos[0, 1], s=34, marker="D", c=PALETTE["leader"],
                   edgecolors=PALETTE["ink"], linewidths=0.55, zorder=5,
                   label="Leader ($i=0$)" if col == 0 else None)
        act_idx = [i for i in range(1, len(pos)) if active[i]]
        wait_idx = [i for i in range(1, len(pos)) if not active[i]]
        if act_idx:
            ax.scatter(pos[act_idx, 0], pos[act_idx, 1], s=22, marker="o", c=PALETTE["ours"],
                       edgecolors="white", linewidths=0.35, zorder=4,
                       label="Active follower" if col == 0 else None)
        if wait_idx:
            ax.scatter(pos[wait_idx, 0], pos[wait_idx, 1], s=20, marker="s", c=PALETTE["wait"],
                       edgecolors="white", linewidths=0.35, zorder=3,
                       label="Waiting follower" if col == 0 else None)

        ax.set_title(title, pad=4)
        ax.set_xlim(scene.bounds[0], scene.bounds[1])
        ax.set_ylim(scene.bounds[2], scene.bounds[3])
        ax.set_aspect("equal", adjustable="box")
        ax.set_xlabel("$x$ (m)", labelpad=2)
        if col == 0:
            ax.set_ylabel("$y$ (m)", labelpad=2)
        else:
            ax.set_yticklabels([])
        ax.grid(alpha=0.18)

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.52, 0.995),
               ncol=6, frameon=False, columnspacing=1.1, handletextpad=0.4)
    save_ieee_figure(fig, result_dir / "connectivity_topology_snapshots")


def make_open_and_convergence_figures(result_dir: Path) -> None:
    """Fig. 3 & Companion: Single-column 3.50 in Open 20-seed distribution & time-domain error."""
    apply_ieee_rcparams()
    rows = read_csv_rows(result_dir / "connectivity_open_20seeds.csv")

    # --- Open 20-seed summary (3.50 x 2.30 in) ---
    fig_w, fig_h = IEEE_SINGLE_W, 2.30
    fig, axes = plt.subplots(1, 2, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.145, right=0.985, bottom=0.20, top=0.84, wspace=0.38)

    controllers = ["smooth_lgg_los_constrained", "transport_only"]
    x_labels = ["Proposed\nComplete", "Transport\nOnly"]
    colors = [PALETTE["ours"], PALETTE["baseline"]]
    markers = ["o", "^"]
    panels = [
        ("max_network_diameter", "Max Network Diameter (m)", "(a) Spread ($n=20$)"),
        ("final_recovery_max_dist", "Final Recovery Radius (m)", "(b) Recovery ($n=20$)"),
    ]

    x = np.arange(2)
    for ax, (key, ylabel, title) in zip(axes, panels):
        for idx, ctrl in enumerate(controllers):
            vals = np.asarray([float(r[key]) for r in rows if r["controller"] == ctrl], dtype=float)
            mean_v = float(np.mean(vals))
            sd_v = float(np.std(vals, ddof=1))
            jitter = np.linspace(-0.14, 0.14, len(vals))
            ax.scatter(
                np.full(vals.shape, x[idx]) + jitter, vals,
                s=13, marker=markers[idx], color=colors[idx],
                edgecolors="white", linewidths=0.3, alpha=0.82, zorder=3,
            )
            ax.errorbar(
                x[idx], mean_v, yerr=sd_v, fmt="D",
                color=PALETTE["ink"], markerfacecolor="white",
                markeredgecolor=PALETTE["ink"], markersize=3.8,
                capsize=2.5, linewidth=0.85, zorder=4,
                label="Mean $\\pm$ SD" if idx == 0 else None,
            )
        ax.set_xticks(x, x_labels)
        ax.set_xlim(-0.48, 1.48)
        ax.set_ylabel(ylabel, labelpad=2)
        ax.set_title(title, pad=4)
        ax.grid(axis="y", alpha=0.20)

    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper right", bbox_to_anchor=(0.98, 0.99), frameon=False)
    save_ieee_figure(fig, result_dir / "connectivity_open_20seeds_summary")

    # --- Sibling Time-Domain Convergence & URED Observer Diagnostic (3.50 x 2.35 in) ---
    cfg = Config()
    cfg.dt = 0.10
    cfg.coverage_horizon = 45.0
    cfg.total_horizon = 115.0
    scene = open_retrieval_scene()
    h_comp = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)["history"]
    h_base = run_episode(seed=0, constrained=False, cfg=cfg, scene=scene)["history"]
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

    fig2, axes2 = plt.subplots(1, 2, figsize=(fig_w, 2.35), dpi=300)
    fig2.subplots_adjust(left=0.145, right=0.985, bottom=0.19, top=0.80, wspace=0.40)

    axes2[0].plot(t, rms_leader_dist(h_comp), color=PALETTE["ours"], lw=1.15, label="Proposed complete")
    axes2[0].plot(t, rms_leader_dist(h_base), color=PALETTE["baseline"], lw=1.0, ls="--", label="Transport only")
    axes2[0].axvline(cfg.coverage_horizon, color=PALETTE["ink"], lw=0.65, ls=":")
    axes2[0].axvline(87.0, color="#64748B", lw=0.65, ls="-.")
    axes2[0].set_xlabel("Time (s)", labelpad=2)
    axes2[0].set_ylabel("RMS Leader Dist. (m)", labelpad=2)
    axes2[0].set_title("(a) Transport & Recovery", pad=4)
    axes2[0].grid(alpha=0.20)

    axes2[1].plot(t, h_comp["observer_velocity_error"], color=PALETTE["lgg"], lw=1.00, label="URED vel. RMSE")
    axes2[1].axvline(cfg.coverage_horizon, color=PALETTE["ink"], lw=0.65, ls=":")
    axes2[1].set_xlabel("Time (s)", labelpad=2)
    axes2[1].set_ylabel("Observer Vel. RMSE (m/s)", labelpad=2)
    axes2[1].set_title("(b) Local URED Error", pad=4)
    axes2[1].grid(alpha=0.20)

    h1, l1 = axes2[0].get_legend_handles_labels()
    h2, l2 = axes2[1].get_legend_handles_labels()
    fig2.legend(h1 + h2, l1 + l2, loc="upper center", bbox_to_anchor=(0.54, 0.99),
                ncol=3, frameon=False, columnspacing=0.8, handlelength=1.5)
    save_ieee_figure(
        fig2,
        result_dir / "connectivity_convergence_diagnostic",
        aliases=[result_dir / "connectivity_metrics_open"],
    )


def make_obstacle_20seeds_figure(result_dir: Path) -> None:
    """Fig. 4: Single-column 2x2 grid for 20-seed nonconvex obstacle stress benchmark."""
    apply_ieee_rcparams()
    rows = read_csv_rows(result_dir / "connectivity_obstacles_20seeds.csv")
    x = np.arange(len(rows))

    fig_w, fig_h = IEEE_SINGLE_W, 3.05
    fig, axes = plt.subplots(2, 2, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.155, right=0.985, bottom=0.13, top=0.91, wspace=0.40, hspace=0.44)

    specs = [
        ("min_body_clearance", "Min Body Clearance (m)", "(a) Wall Safety Margin", PALETTE["ours"], 0.0),
        ("min_robot_clearance", "Min Robot Margin (m)", "(b) Pairwise Separation", PALETTE["lgg"], 0.0),
        ("qp_feasible_pct", "Zero-Slack Feasible (%)", "(c) 2-D QP Feasibility", "#6A4C93", None),
        ("max_qp_violation", "Max Slack Residual (m/s)", "(d) Peak QP Slack", PALETTE["leader"], None),
    ]

    for idx, (ax, (key, ylabel, title, color, ref_zero)) in enumerate(zip(axes.ravel(), specs)):
        vals = np.asarray([float(r[key]) for r in rows], dtype=float)
        mean_v = float(np.mean(vals))
        sd_v = float(np.std(vals, ddof=1))
        ax.scatter(x, vals, s=12, color=color, edgecolors="white", linewidths=0.3, alpha=0.88, zorder=3)
        ax.axhline(mean_v, color=PALETTE["ink"], lw=0.8, ls="--", zorder=4)
        ax.fill_between([-0.6, len(rows) - 0.4], mean_v - sd_v, mean_v + sd_v,
                        color=color, alpha=0.13, zorder=2)
        if ref_zero is not None:
            ax.axhline(ref_zero, color=PALETTE["baseline"], lw=0.7, ls=":", zorder=2)
            ymin = min(0.0, float(np.min(vals))) - 0.015
            ymax = float(np.max(vals)) + 0.025
            ax.set_ylim(ymin, ymax)
        elif key == "qp_feasible_pct":
            ax.set_ylim(max(85.0, float(np.min(vals)) - 2.0), 100.6)
        ax.set_xlim(-0.8, len(rows) - 0.2)
        if idx >= 2:
            ax.set_xlabel("Seed Index ($n=20$)", labelpad=2)
        ax.set_ylabel(ylabel, labelpad=2)
        ax.set_title(title, pad=3)
        ax.grid(axis="y", alpha=0.20)

    save_ieee_figure(fig, result_dir / "connectivity_obstacles_20seeds_summary")


def make_office_flagship_figure(result_dir: Path) -> None:
    """Fig. 5: Double-column Mapped Office 10-seed trajectories & comparative outcomes."""
    apply_ieee_rcparams()
    cfg = make_office_benchmark_config()
    scene = office_retrieval_scene()
    res = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)
    h = res["history"]
    rows = read_csv_rows(result_dir / "connectivity_office_10seeds.csv")

    fig_w, fig_h = IEEE_DOUBLE_W, 3.55
    fig = plt.figure(figsize=(fig_w, fig_h), dpi=300)
    ax_map = fig.add_axes([0.070, 0.125, 0.465, 0.795])
    ax_conn = fig.add_axes([0.608, 0.605, 0.370, 0.315])
    ax_safe = fig.add_axes([0.608, 0.125, 0.370, 0.330])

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

    # Draw final Smooth LGG edges at t = T_end
    end_pos = pos[-1]
    end_act = [int(m) == 1 for m in h["mode"][-1]]
    g_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
    adj_end, clear_end, dist_end = information_graph(end_pos, scene, g_cfg)
    _, w_end = compute_lgg_weights(adj_end, dist_end, clear_end, end_act, cfg)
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

    ax_map.set_xlim(-14.6, 15.4)
    ax_map.set_ylim(-11.5, 10.6)
    ax_map.set_aspect("equal", adjustable="box")
    ax_map.set_xlabel("$x$ (m)", labelpad=2)
    ax_map.set_ylabel("$y$ (m)", labelpad=2)
    ax_map.set_title("(a) Mapped Office Multi-Hop Retrieval ($30\\,\\mathrm{m}\\times 22\\,\\mathrm{m}$, Seed 0)", pad=4)
    ax_map.legend(loc="lower right", frameon=True, framealpha=0.92, fontsize=6.1, handlelength=1.3)

    # Panel (b): 10-Seed Comparative Connectivity & Discovery (Complete vs Transport-Only)
    comp_rows = [r for r in rows if r["controller"] == "complete"]
    base_rows = [r for r in rows if r["controller"] == "transport_only"]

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
    base_means = [
        100.0 * statistics.mean(float(r["discovered_count"]) / 7.0 for r in base_rows),
        statistics.mean(float(r["patrol_physical_connectivity_pct"]) for r in base_rows),
        statistics.mean(float(r["return_physical_connectivity_pct"]) for r in base_rows),
        0.0,
    ]
    base_sds = [
        100.0 * statistics.stdev(float(r["discovered_count"]) / 7.0 for r in base_rows),
        statistics.stdev(float(r["patrol_physical_connectivity_pct"]) for r in base_rows),
        statistics.stdev(float(r["return_physical_connectivity_pct"]) for r in base_rows),
        0.0,
    ]

    xb = np.arange(len(categories))
    bw = 0.34
    ax_conn.bar(xb - bw / 2, comp_means, width=bw, yerr=comp_sds, color=PALETTE["ours"],
                edgecolor=PALETTE["ink"], linewidth=0.45, capsize=2, label="Proposed complete ($n=10$)")
    ax_conn.bar(xb[:3] + bw / 2, base_means[:3], width=bw, yerr=base_sds[:3], color=PALETTE["baseline"],
                edgecolor=PALETTE["ink"], linewidth=0.45, hatch="//", capsize=2, label="Transport only ($n=10$)")
    ax_conn.set_xticks(xb, categories, fontsize=6.4)
    ax_conn.set_ylim(0, 128)
    ax_conn.set_ylabel("Percentage (%)", labelpad=2)
    ax_conn.set_title("(b) Office 10-Seed Task & Connectivity Summary", pad=4)
    ax_conn.legend(loc="upper right", frameon=True, framealpha=0.92, fontsize=6.0, ncol=1)
    ax_conn.grid(axis="y", alpha=0.20)

    # Panel (c): 10-Seed Safety Margins Across Seeds (Wall Body, Robot Separation, LOS Clearance)
    seed_x = np.arange(len(comp_rows))
    wall_c = [float(r["min_body_clearance"]) for r in comp_rows]
    rob_c = [float(r["min_robot_clearance"]) for r in comp_rows]
    los_c = [float(r["min_los_clearance"]) - cfg.los_margin for r in comp_rows]

    ax_safe.plot(seed_x, wall_c, "o-", color=PALETTE["ours"], lw=0.95, ms=3.4, label="Wall body $h^{\\mathrm{obs}}_{\\min}$")
    ax_safe.plot(seed_x, rob_c, "s--", color=PALETTE["lgg"], lw=0.95, ms=3.4, label="Robot sep. $h^{\\mathrm{col}}_{\\min}$")
    ax_safe.plot(seed_x, los_c, "^-.", color=PALETTE["leader"], lw=0.95, ms=3.4, label="LOS excess $c_{\\min}-0.08$")
    ax_safe.axhline(0.0, color=PALETTE["baseline"], lw=0.75, ls=":")
    ax_safe.set_xticks(seed_x)
    ax_safe.set_xlabel("Seed Index ($n=10$)", labelpad=2)
    ax_safe.set_ylabel("Safety Margin (m)", labelpad=2)
    ax_safe.set_title("(c) Minimum Certified Margins Across Office Seeds", pad=4)
    ax_safe.set_ylim(-0.015, 0.145)
    ax_safe.legend(loc="upper center", frameon=False, ncol=3, fontsize=5.8, columnspacing=0.6, handletextpad=0.3)
    ax_safe.grid(alpha=0.20)

    save_ieee_figure(fig, result_dir / "connectivity_office_retrieval_figure")


def make_sensitivity_sweep_figures(result_dir: Path) -> None:
    """Fig. 6: Single-column aligned sensitivity panels (no deceptive dual y-axes)."""
    apply_ieee_rcparams()
    noise_rows = read_csv_rows(result_dir / "connectivity_noise_sweep.csv")
    team_rows = read_csv_rows(result_dir / "connectivity_team_size_sweep.csv")

    # Combined 2x2 single-column sensitivity figure (3.50 x 3.15 in)
    fig_w, fig_h = IEEE_SINGLE_W, 3.15
    fig, axes = plt.subplots(2, 2, figsize=(fig_w, fig_h), dpi=300)
    fig.subplots_adjust(left=0.155, right=0.985, bottom=0.135, top=0.915, wspace=0.42, hspace=0.60)

    scales = sorted({float(r["noise_scale"]) for r in noise_rows})
    n_feas_m = [statistics.mean(float(r["qp_feasible_pct"]) for r in noise_rows if float(r["noise_scale"]) == s) for s in scales]
    n_feas_sd = [statistics.stdev(float(r["qp_feasible_pct"]) for r in noise_rows if float(r["noise_scale"]) == s) for s in scales]
    n_vel_m = [statistics.mean(float(r["mean_observer_velocity_rmse"]) for r in noise_rows if float(r["noise_scale"]) == s) for s in scales]
    n_vel_sd = [statistics.stdev(float(r["mean_observer_velocity_rmse"]) for r in noise_rows if float(r["noise_scale"]) == s) for s in scales]

    axes[0, 0].errorbar(scales, n_feas_m, yerr=n_feas_sd, fmt="o-", color=PALETTE["ours"],
                        lw=1.0, ms=3.8, capsize=2.5)
    axes[0, 0].set_xlabel("Noise Scale $\\kappa_{\\epsilon}$", labelpad=2)
    axes[0, 0].set_ylabel("QP Feasible (%)", labelpad=2)
    axes[0, 0].set_ylim(95.0, 100.5)
    axes[0, 0].set_title("(a) Noise vs. Feasibility", pad=3)
    axes[0, 0].grid(alpha=0.20)

    axes[0, 1].errorbar(scales, n_vel_m, yerr=n_vel_sd, fmt="s--", color=PALETTE["lgg"],
                        lw=1.0, ms=3.8, capsize=2.5)
    axes[0, 1].set_xlabel("Noise Scale $\\kappa_{\\epsilon}$", labelpad=2)
    axes[0, 1].set_ylabel("URED RMSE (m/s)", labelpad=2)
    axes[0, 1].set_title("(b) Noise vs. URED Error", pad=3)
    axes[0, 1].grid(alpha=0.20)

    counts = sorted({int(r["follower_count"]) for r in team_rows})
    t_disc_m = [statistics.mean(float(r["discovery_time_max"]) for r in team_rows if int(r["follower_count"]) == c) for c in counts]
    t_diam_m = [statistics.mean(float(r["max_network_diameter"]) for r in team_rows if int(r["follower_count"]) == c) for c in counts]
    t_diam_sd = [statistics.stdev(float(r["max_network_diameter"]) for r in team_rows if int(r["follower_count"]) == c) for c in counts]

    axes[1, 0].plot(counts, t_disc_m, "D-", color="#6A4C93", lw=1.0, ms=3.8)
    axes[1, 0].set_xticks(counts)
    axes[1, 0].set_xlabel("Followers $N_f$", labelpad=2)
    axes[1, 0].set_ylabel("Max Discovery (s)", labelpad=2)
    axes[1, 0].set_title("(c) Team Size vs. Discovery", pad=3)
    axes[1, 0].grid(alpha=0.20)

    axes[1, 1].errorbar(counts, t_diam_m, yerr=t_diam_sd, fmt="^-.", color=PALETTE["leader"],
                        lw=1.0, ms=3.8, capsize=2.5)
    axes[1, 1].set_xticks(counts)
    axes[1, 1].set_xlabel("Followers $N_f$", labelpad=2)
    axes[1, 1].set_ylabel("Max Diameter (m)", labelpad=2)
    axes[1, 1].set_title("(d) Team Size vs. Spread", pad=3)
    axes[1, 1].grid(alpha=0.20)

    save_ieee_figure(
        fig,
        result_dir / "connectivity_sweeps_combined",
        aliases=[
            result_dir / "connectivity_noise_sweep",
            result_dir / "connectivity_team_size_sweep",
        ],
    )


def main() -> None:
    root = Path(__file__).resolve().parents[1]
    result_dir = root / "results"
    make_topology_snapshots(result_dir)
    make_open_and_convergence_figures(result_dir)
    make_obstacle_20seeds_figure(result_dir)
    make_office_flagship_figure(result_dir)
    make_sensitivity_sweep_figures(result_dir)
    print("Generated all IEEE publication vector figures in", result_dir)


if __name__ == "__main__":
    main()
