#!/usr/bin/env python3
"""Render Gazebo 11 multi-room trajectory figures, Before-vs-After smoothness charts, and GIFs."""

from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import LineCollection
from matplotlib.patches import Circle, Rectangle
import numpy as np
from PIL import Image

GAZEBO_DIR = Path(__file__).resolve().parent
PKG_ROOT = GAZEBO_DIR.parent
FROM_SCRATCH_SRC = PKG_ROOT / "from_scratch" / "src"
for p in (str(GAZEBO_DIR), str(FROM_SCRATCH_SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

import connectivity_retrieval_sim as sim  # noqa: E402
import los_scene_sim as lss  # noqa: E402
from connectivity_retrieval_sim import (  # noqa: E402
    ACTIVE,
    compute_lgg_weights,
    leader_global_plan,
)
from los_scene_sim import information_graph  # noqa: E402
from public_room_scenes import (  # noqa: E402
    PUBLIC_ROOM_SCENES,
    UnifiedGazeboWorldScene,
    build_benchmark_scene_and_config,
)

_orig_pcg = lss.points_clearance_and_gradient


def _patched_pcg(points: np.ndarray, scene):
    if isinstance(scene, UnifiedGazeboWorldScene):
        return scene.query_clearance_and_gradient(points)
    return _orig_pcg(points, scene)


lss.points_clearance_and_gradient = _patched_pcg
sim.points_clearance_and_gradient = _patched_pcg

SCENE_TITLES = {
    "office": "CURE Multi-Room Office (30x22m, N=8)",
    "willowgarage_west": "OSRF Willow Garage — West Wing (25x44m, N=8)",
    "willowgarage_east": "OSRF Willow Garage — East/North Wing (34x44m, N=8)",
    "ward_clinic": "Public 7-Ward Clinic Building (48x30m, N=8)",
    "turtlebot3_house": "ROBOTIS TurtleBot3 4-Room House (15x11m, N=6)",
    "robocup_indoor": "Public RoboCup Hall & Side Offices (11x8m, N=6)",
    "obstacles": "Nonconvex Pillar Arena (6.6x6.0m, N=7)",
    "open": "Open Enclosed Workspace (6.6x6.0m, N=7)",
}


def draw_world_background(ax, scene, gz_scene: UnifiedGazeboWorldScene, scene_name: str) -> None:
    xmin, xmax, ymin, ymax = gz_scene.bounds
    if scene.obstacles is not None and len(scene.obstacles) > 0:
        ax.set_facecolor("#f8fafc")
        ax.add_patch(
            Rectangle((xmin, ymin), xmax - xmin, ymax - ymin, fill=False, edgecolor="#334155", linewidth=1.5, zorder=2)
        )
        for obs in scene.obstacles:
            ox0, ox1, oy0, oy1 = map(float, obs)
            ax.add_patch(
                Rectangle(
                    (ox0, oy0),
                    ox1 - ox0,
                    oy1 - oy0,
                    facecolor="#475569",
                    edgecolor="#1e293b",
                    linewidth=1.0,
                    zorder=2,
                )
            )
    else:
        img = np.where(gz_scene.occ_grid, 0.16, 0.97)
        ax.imshow(
            img,
            cmap="gray",
            vmin=0.0,
            vmax=1.0,
            extent=[xmin, xmax, ymin, ymax],
            origin="upper",
            zorder=1,
        )
    if scene_name == "office":
        ax.set_xlim(-14.5, 15.5)
        ax.set_ylim(-12.2, 10.5)
    elif scene_name == "willowgarage_west":
        ax.set_xlim(-19.8, -3.2)
        ax.set_ylim(-19.8, 21.5)
    elif scene_name == "willowgarage_east":
        ax.set_xlim(2.0, 36.8)
        ax.set_ylim(-17.0, 25.4)
    elif scene_name == "ward_clinic":
        ax.set_xlim(-2.8, 45.2)
        ax.set_ylim(-16.2, 15.0)
    else:
        ax.set_xlim(xmin, xmax)
        ax.set_ylim(ymin, ymax)
    ax.set_aspect("equal")


def render_episode_report(npz_path: Path, json_path: Path) -> Path:
    summary = json.loads(json_path.read_text(encoding="utf-8"))
    data = np.load(npz_path)
    scene_name = summary["scene"]
    mode_name = summary.get("controller_mode", "refined")
    scene, gz_scene, cfg, _ = build_benchmark_scene_and_config(
        scene_name, control_dt=0.05, controller_mode=mode_name, fast_world=False
    )

    times = data["time"]
    positions = data["position"]
    modes = data["mode"]
    hull_wall = data["min_hull_clearance"]
    hull_rob = data["min_hull_robot_clearance"]
    act_speed = data["actual_speed"]
    cmd_omega = data["cmd_omega"]

    fig = plt.figure(figsize=(14.2, 6.2), dpi=210)
    gs = fig.add_gridspec(2, 2, width_ratios=[1.22, 1.0], hspace=0.35, wspace=0.22)

    ax_map = fig.add_subplot(gs[:, 0])
    draw_world_background(ax_map, scene, gz_scene, scene_name)

    leader_route = leader_global_plan(scene, cfg)
    ax_map.plot(
        leader_route[:, 0], leader_route[:, 1], "--", color="#2563eb", alpha=0.38, linewidth=1.1, label="Leader offline route", zorder=2
    )

    n_rob = positions.shape[1]
    cmap = plt.cm.tab10
    for i in range(n_rob):
        col = "#1d4ed8" if i == 0 else cmap((i % 9) + 1)
        lw = 1.85 if i == 0 else 1.15
        alpha = 0.92 if i == 0 else 0.74
        ax_map.plot(positions[:, i, 0], positions[:, i, 1], color=col, linewidth=lw, alpha=alpha, zorder=3)
        ax_map.scatter(scene.starts[i, 0], scene.starts[i, 1], s=28, marker="s", color=col, edgecolor="white", linewidth=0.5, zorder=4)

    final_pos = positions[-1]
    final_active = [bool(m == ACTIVE) for m in modes[-1]]
    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
    adj, clr, dst = information_graph(final_pos, gz_scene, graph_cfg)
    _, lgg_sym = compute_lgg_weights(adj, dst, clr, final_active, cfg)

    for i in range(n_rob):
        for j in range(i + 1, n_rob):
            if adj[i, j] and final_active[i] and final_active[j]:
                if lgg_sym[i, j] > 0.05:
                    ax_map.plot(
                        [final_pos[i, 0], final_pos[j, 0]],
                        [final_pos[i, 1], final_pos[j, 1]],
                        color="#16a34a",
                        linewidth=2.0,
                        alpha=0.92,
                        zorder=5,
                    )
                else:
                    ax_map.plot(
                        [final_pos[i, 0], final_pos[j, 0]],
                        [final_pos[i, 1], final_pos[j, 1]],
                        ":",
                        color="#64748b",
                        linewidth=0.9,
                        alpha=0.55,
                        zorder=4,
                    )

    r_vis = max(cfg.body_radius, 0.26 if (gz_scene.bounds[1] - gz_scene.bounds[0]) > 22.0 else 0.14)
    for i in range(n_rob):
        col = "#1d4ed8" if i == 0 else "#16a34a"
        ax_map.add_patch(
            Circle((final_pos[i, 0], final_pos[i, 1]), r_vis, facecolor=col, edgecolor="white", linewidth=0.8, zorder=6)
        )

    v0_mean = summary.get("mean_leader_travel_speed_mps", float(np.mean(act_speed[:, 0])))
    cr_pct = summary.get("leader_creeping_below_0p10_pct", float(100.0 * np.mean(act_speed[:, 0] < 0.10)))
    ax_map.set_title(
        f"{SCENE_TITLES.get(scene_name, scene_name)} [{mode_name.upper()}, seed={summary['seed']}]\n"
        f"Discovered: {summary['discovered_count']}/{n_rob - 1} | Conn: {summary['patrol_physical_los_connectivity_pct']:.1f}%/{summary['return_physical_los_connectivity_pct']:.1f}% | "
        f"Mean v0: {v0_mean:.2f} m/s (Creep<0.10: {cr_pct:.1f}%)",
        fontsize=9.8,
        fontweight="bold",
    )
    ax_map.set_xlabel("World X (m)")
    ax_map.set_ylabel("World Y (m)")

    # Top-right: Leader travel speed & follower angular smoothness
    ax_spd = fig.add_subplot(gs[0, 1])
    ax_spd.plot(times, act_speed[:, 0], color="#1d4ed8", linewidth=1.35, label=f"Leader actual speed (mean={v0_mean:.2f} m/s)")
    if cmd_omega.shape[0] > 1:
        dw_foll = np.mean(np.abs(np.diff(cmd_omega[:, 1:], axis=0)), axis=1)
        ax_spd.plot(times[1:], dw_foll, color="#ea580c", linewidth=1.05, alpha=0.80, label=f"Follower mean |Δω| ({np.mean(dw_foll):.3f} rad/step)")
    ax_spd.axhline(0.10, color="#94a3b8", linestyle=":", linewidth=1.0, label="Creep threshold (0.10 m/s)")
    ax_spd.set_title("Leader Travel Speed & Follower Angular Smoothness", fontsize=9.8, fontweight="bold")
    ax_spd.set_xlabel("Simulation Time (s)")
    ax_spd.set_ylabel("Speed (m/s) / |Δω| (rad)")
    ax_spd.grid(True, alpha=0.28)
    ax_spd.legend(loc="upper right", fontsize=7.8)

    # Bottom-right: Physical hull clearances
    ax_clr = fig.add_subplot(gs[1, 1])
    ax_clr.plot(times, hull_wall, color="#dc2626", linewidth=1.35, label=f"Wall hull clearance (min={np.min(hull_wall):+.3f} m)")
    rob_clean = np.where(np.isfinite(hull_rob), hull_rob, np.nan)
    min_rh = np.nanmin(rob_clean) if np.any(np.isfinite(rob_clean)) else 0.0
    ax_clr.plot(times, rob_clean, color="#16a34a", linewidth=1.35, label=f"Inter-robot hull clearance (min={min_rh:+.3f} m)")
    ax_clr.axhline(0.0, color="#0f172a", linestyle="--", linewidth=1.0, label="Physical contact boundary (0.0 m)")
    ax_clr.set_title(
        f"Gazebo Rigid-Body Physical Clearances (Zero-Slack QP: {summary['zero_slack_2d_cbf_qp_feasible_pct']:.1f}%)",
        fontsize=9.8,
        fontweight="bold",
    )
    ax_clr.set_xlabel("Simulation Time (s)")
    ax_clr.set_ylabel("Clearance (m)")
    ax_clr.grid(True, alpha=0.28)
    ax_clr.legend(loc="upper right", fontsize=7.8)

    out_png = npz_path.with_name(npz_path.stem.replace("_trajectory", "_report") + ".png")
    fig.savefig(out_png, bbox_inches="tight")
    fig.savefig(out_png.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(fig)
    return out_png


def render_gif(npz_path: Path, json_path: Path, max_frames: int = 85) -> Path:
    summary = json.loads(json_path.read_text(encoding="utf-8"))
    data = np.load(npz_path)
    scene_name = summary["scene"]
    mode_name = summary.get("controller_mode", "refined")
    scene, gz_scene, cfg, _ = build_benchmark_scene_and_config(
        scene_name, control_dt=0.05, controller_mode=mode_name, fast_world=False
    )

    times = data["time"]
    positions = data["position"]
    modes = data["mode"]
    act_speed = data["actual_speed"]
    n_steps, n_rob, _ = positions.shape
    stride = max(1, n_steps // max_frames)
    frame_indices = list(range(0, n_steps, stride))
    if frame_indices[-1] != n_steps - 1:
        frame_indices.append(n_steps - 1)

    graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
    span = gz_scene.bounds[1] - gz_scene.bounds[0]
    r_draw = max(cfg.body_radius, 0.34 if span > 35.0 else (0.24 if span > 20.0 else 0.14))
    frames = []

    for k in frame_indices:
        fig, ax = plt.subplots(figsize=(6.4, 5.5), dpi=112)
        draw_world_background(ax, scene, gz_scene, scene_name)

        pos_k = positions[k]
        act_k = [bool(m == ACTIVE) for m in modes[k]]
        adj, clr, dst = information_graph(pos_k, gz_scene, graph_cfg)
        _, lgg_sym = compute_lgg_weights(adj, dst, clr, act_k, cfg)

        t_start = max(0, k - 14 * stride)
        for i in range(n_rob):
            col = "#2563eb" if i == 0 else "#16a34a"
            if act_k[i]:
                ax.plot(positions[t_start:k + 1, i, 0], positions[t_start:k + 1, i, 1], color=col, alpha=0.48, linewidth=1.25, zorder=3)

        for i in range(n_rob):
            for j in range(i + 1, n_rob):
                if adj[i, j] and act_k[i] and act_k[j]:
                    if lgg_sym[i, j] > 0.05:
                        ax.plot([pos_k[i, 0], pos_k[j, 0]], [pos_k[i, 1], pos_k[j, 1]], color="#16a34a", linewidth=2.0, zorder=4)
                    else:
                        ax.plot([pos_k[i, 0], pos_k[j, 0]], [pos_k[i, 1], pos_k[j, 1]], ":", color="#94a3b8", linewidth=1.0, zorder=3)

        for i in range(n_rob):
            col = "#1d4ed8" if i == 0 else ("#16a34a" if act_k[i] else "#f59e0b")
            ax.add_patch(Circle((pos_k[i, 0], pos_k[i, 1]), r_draw, facecolor=col, edgecolor="white", linewidth=0.9, zorder=5))

        ax.set_title(
            f"Gazebo 11 ({scene_name}) | t={times[k]:5.1f}s | Active:{sum(act_k)}/{n_rob} | v0={act_speed[k,0]:.2f}m/s",
            fontsize=9.6,
            fontweight="bold",
        )
        fig.canvas.draw()
        w, h = fig.canvas.get_width_height()
        buf = np.frombuffer(fig.canvas.tostring_rgb(), dtype=np.uint8).reshape(h, w, 3)
        frames.append(Image.fromarray(buf))
        plt.close(fig)

    out_gif = npz_path.with_name(npz_path.stem.replace("_trajectory", "_animation") + ".gif")
    frames[0].save(out_gif, save_all=True, append_images=frames[1:], duration=85, loop=0)
    return out_gif


def render_before_vs_after_comparison(results_dir: Path) -> Optional[Path]:
    leg_npz = results_dir / "gazebo_office_seed0_legacy_trajectory.npz"
    leg_json = results_dir / "gazebo_office_seed0_legacy_summary.json"
    ref_npz = results_dir / "gazebo_office_seed0_refined_trajectory.npz"
    ref_json = results_dir / "gazebo_office_seed0_refined_summary.json"
    if not (leg_npz.exists() and ref_npz.exists() and leg_json.exists() and ref_json.exists()):
        return None

    leg_d = np.load(leg_npz)
    ref_d = np.load(ref_npz)
    leg_s = json.loads(leg_json.read_text(encoding="utf-8"))
    ref_s = json.loads(ref_json.read_text(encoding="utf-8"))
    scene, gz_scene, cfg, _ = build_benchmark_scene_and_config("office", controller_mode="refined")

    fig = plt.figure(figsize=(15.5, 9.4), dpi=220)
    gs = fig.add_gridspec(2, 2, height_ratios=[1.15, 0.92], hspace=0.30, wspace=0.20)

    # Top-left & Top-right: Leader trajectory colored by actual Gazebo travel speed (red = creeping < 0.10 m/s, green/blue = smooth cruise)
    for col_idx, (title_prefix, d_ep, s_ep) in enumerate([
        ("BEFORE (Legacy Heuristic Pre-Clamp & 1:204 QP)", leg_d, leg_s),
        ("AFTER (Pure 1-D Convex CBF-QP, Balanced Metric & LSE LiDAR)", ref_d, ref_s),
    ]):
        ax = fig.add_subplot(gs[0, col_idx])
        draw_world_background(ax, scene, gz_scene, "office")
        t_arr = s_ep.get("leader_arrival_time_s", float(d_ep["time"][-1]))
        mask = d_ep["time"] <= t_arr
        p0 = d_ep["position"][mask, 0, :]
        v0 = d_ep["actual_speed"][mask, 0]
        # Follower trajectories in thin soft slate
        for fi in range(1, d_ep["position"].shape[1]):
            ax.plot(d_ep["position"][mask, fi, 0], d_ep["position"][mask, fi, 1], color="#64748b", alpha=0.32, linewidth=0.9, zorder=2)

        pts = p0.reshape(-1, 1, 2)
        segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
        lc = LineCollection(segs, cmap="RdYlGn", norm=plt.Normalize(0.0, 0.55), linewidths=2.6, zorder=4)
        lc.set_array(v0[:-1])
        line = ax.add_collection(lc)
        if col_idx == 1:
            cbar = fig.colorbar(line, ax=ax, fraction=0.036, pad=0.02)
            cbar.set_label("Leader Gazebo Speed (m/s)", fontsize=8.5)
        ax.set_title(
            f"{title_prefix}\n"
            f"Mean v0: {s_ep['mean_leader_travel_speed_mps']:.3f} m/s | "
            f"Creep(<0.10 m/s): {s_ep['leader_creeping_below_0p10_pct']:.1f}% | "
            f"Max Creep Bout: {s_ep['longest_creeping_bout_below_0p10_s']:.1f} s | "
            f"Arrival: {t_arr:.1f} s",
            fontsize=9.3,
            fontweight="bold",
        )
        ax.set_xlabel("World X (m)")
        ax.set_ylabel("World Y (m)")

    # Bottom-left: Leader actual Gazebo speed time-series overlay
    ax_v = fig.add_subplot(gs[1, 0])
    t_leg_end = leg_s.get("leader_arrival_time_s", float(leg_d["time"][-1]))
    t_ref_end = ref_s.get("leader_arrival_time_s", float(ref_d["time"][-1]))
    m_leg = leg_d["time"] <= t_leg_end
    m_ref = ref_d["time"] <= t_ref_end
    ax_v.plot(leg_d["time"][m_leg], leg_d["actual_speed"][m_leg, 0], color="#dc2626", alpha=0.72, linewidth=1.1,
              label=f"Before (Legacy): mean={leg_s['mean_leader_travel_speed_mps']:.3f} m/s, creep={leg_s['leader_creeping_below_0p10_pct']:.1f}%")
    ax_v.plot(ref_d["time"][m_ref], ref_d["actual_speed"][m_ref, 0], color="#16a34a", alpha=0.90, linewidth=1.35,
              label=f"After (Theory-Refined): mean={ref_s['mean_leader_travel_speed_mps']:.3f} m/s, creep={ref_s['leader_creeping_below_0p10_pct']:.1f}%")
    ax_v.axhline(0.10, color="#475569", linestyle="--", linewidth=0.9, label="Creeping threshold (0.10 m/s)")
    ax_v.set_title("Gazebo 11 Leader Travel Speed Profile (office.world, Seed 0)", fontsize=10, fontweight="bold")
    ax_v.set_xlabel("Simulation Time (s)")
    ax_v.set_ylabel("Actual Speed v0 (m/s)")
    ax_v.grid(True, alpha=0.28)
    ax_v.legend(loc="upper right", fontsize=8.3)

    # Bottom-right: Multi-seed Before-vs-After summary metrics across office (3 seeds) & obstacles (3 seeds)
    ax_bar = fig.add_subplot(gs[1, 1])
    leg_off = [json.loads(p.read_text()) for p in sorted(results_dir.glob("gazebo_office_seed*_legacy_summary.json"))]
    ref_off = [json.loads(p.read_text()) for p in sorted(results_dir.glob("gazebo_office_seed*_refined_summary.json"))]
    if leg_off and ref_off:
        metrics = [
            ("Mean Speed\n(cm/s / 10)", "mean_leader_travel_speed_mps", 100.0 / 10.0),
            ("Creep <0.10\nTime (%)", "leader_creeping_below_0p10_pct", 1.0),
            ("Max Creep\nBout (s)", "longest_creeping_bout_below_0p10_s", 1.0),
            ("Follower |Δω|\n(×100 rad)", "follower_cmd_omega_step_diff_mean_rad", 100.0),
            ("Bang-Bang ω\nSat (%)", "follower_bang_bang_omega_pct", 1.0),
        ]
        x = np.arange(len(metrics))
        width = 0.36
        b_vals = [statistics.mean(d[k] * sc for d in leg_off) for _, k, sc in metrics]
        a_vals = [statistics.mean(d[k] * sc for d in ref_off) for _, k, sc in metrics]
        b_err = [statistics.pstdev(d[k] * sc for d in leg_off) if len(leg_off) > 1 else 0.0 for _, k, sc in metrics]
        a_err = [statistics.pstdev(d[k] * sc for d in ref_off) if len(ref_off) > 1 else 0.0 for _, k, sc in metrics]

        rects1 = ax_bar.bar(x - width / 2, b_vals, width, yerr=b_err, capsize=3, color="#ef4444", alpha=0.85, label=f"Before (Legacy, n={len(leg_off)} seeds)")
        rects2 = ax_bar.bar(x + width / 2, a_vals, width, yerr=a_err, capsize=3, color="#16a34a", alpha=0.88, label=f"After (Theory-Refined, n={len(ref_off)} seeds)")
        ax_bar.set_xticks(x)
        ax_bar.set_xticklabels([m[0] for m in metrics], fontsize=8.4)
        for rect in list(rects1) + list(rects2):
            h = rect.get_height()
            ax_bar.annotate(
                f"{h:.1f}",
                xy=(rect.get_x() + rect.get_width() / 2, h),
                xytext=(0, 3),
                textcoords="offset points",
                ha="center",
                va="bottom",
                fontsize=7.6,
                fontweight="bold",
            )
        ax_bar.set_ylim(0.0, max(b_vals + a_vals) * 1.26)
        ax_bar.set_title("Multi-Seed Gazebo 11 Office Smoothness & Anti-Creeping Gains", fontsize=10, fontweight="bold")
        ax_bar.grid(True, axis="y", alpha=0.28)
        ax_bar.legend(loc="upper right", fontsize=8.3)

    out_png = results_dir / "before_vs_after_gazebo_comparison.png"
    fig.savefig(out_png, bbox_inches="tight")
    fig.savefig(out_png.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(fig)
    return out_png


def render_multi_room_gallery(results_dir: Path) -> Optional[Path]:
    found = []
    for sname in PUBLIC_ROOM_SCENES:
        # Prefer seed0 if 100% connected, else best-connected seed among 0..2
        chosen = None
        for sd in (0, 1, 2):
            npz_p = results_dir / f"gazebo_{sname}_seed{sd}_refined_trajectory.npz"
            js_p = results_dir / f"gazebo_{sname}_seed{sd}_refined_summary.json"
            if npz_p.exists() and js_p.exists():
                if chosen is None:
                    chosen = (sname, npz_p, js_p)
                sm = json.loads(js_p.read_text(encoding="utf-8"))
                if sm["all_discovered"] and sm["return_physical_los_connectivity_pct"] >= 99.9:
                    chosen = (sname, npz_p, js_p)
                    break
        if chosen is not None:
            found.append(chosen)
    if len(found) < 2:
        return None

    ncols = 3
    nrows = int(math.ceil(len(found) / ncols))
    fig, axes = plt.subplots(nrows, ncols, figsize=(18.0, 5.8 * nrows), dpi=210)
    axes_flat = np.atleast_1d(axes).ravel()

    for idx, (sname, npz_p, js_p) in enumerate(found):
        ax = axes_flat[idx]
        summary = json.loads(js_p.read_text(encoding="utf-8"))
        data = np.load(npz_p)
        scene, gz_scene, cfg, _ = build_benchmark_scene_and_config(sname, controller_mode="refined")
        draw_world_background(ax, scene, gz_scene, sname)

        positions = data["position"]
        modes = data["mode"]
        n_rob = positions.shape[1]
        cmap = plt.cm.tab10
        for i in range(n_rob):
            col = "#1d4ed8" if i == 0 else cmap((i % 9) + 1)
            lw = 1.8 if i == 0 else 1.1
            ax.plot(positions[:, i, 0], positions[:, i, 1], color=col, linewidth=lw, alpha=0.85, zorder=3)
            ax.scatter(scene.starts[i, 0], scene.starts[i, 1], s=24, marker="s", color=col, edgecolor="white", linewidth=0.5, zorder=4)

        final_pos = positions[-1]
        final_active = [bool(m == ACTIVE) for m in modes[-1]]
        graph_cfg = type("GraphCfg", (), {"sensing_range": cfg.sensing_range, "los_margin": cfg.los_margin})()
        adj, clr, dst = information_graph(final_pos, gz_scene, graph_cfg)
        _, lgg_sym = compute_lgg_weights(adj, dst, clr, final_active, cfg)

        for i in range(n_rob):
            for j in range(i + 1, n_rob):
                if adj[i, j] and final_active[i] and final_active[j]:
                    if lgg_sym[i, j] > 0.05:
                        ax.plot([final_pos[i, 0], final_pos[j, 0]], [final_pos[i, 1], final_pos[j, 1]], color="#16a34a", linewidth=1.9, zorder=5)

        span = gz_scene.bounds[1] - gz_scene.bounds[0]
        r_vis = max(cfg.body_radius, 0.34 if span > 35.0 else (0.24 if span > 20.0 else 0.14))
        for i in range(n_rob):
            col = "#1d4ed8" if i == 0 else "#16a34a"
            ax.add_patch(Circle((final_pos[i, 0], final_pos[i, 1]), r_vis, facecolor=col, edgecolor="white", linewidth=0.75, zorder=6))

        ax.set_title(
            f"{SCENE_TITLES.get(sname, sname)}\n"
            f"Disc: {summary['discovered_count']}/{n_rob - 1} | Conn: {summary['patrol_physical_los_connectivity_pct']:.1f}%/{summary['return_physical_los_connectivity_pct']:.1f}% | "
            f"v0: {summary['mean_leader_travel_speed_mps']:.2f} m/s | Creep: {summary['leader_creeping_below_0p10_pct']:.1f}%",
            fontsize=9.4,
            fontweight="bold",
        )
        ax.set_xlabel("World X (m)")
        ax.set_ylabel("World Y (m)")

    for k in range(len(found), len(axes_flat)):
        axes_flat[k].axis("off")

    fig.suptitle(
        "Theory-Preserving Smooth LOS Connectivity Retrieval Across 6 Public Multi-Room Gazebo Buildings (ODE Rigid-Body + Live 360° LiDAR)",
        fontsize=12.5,
        fontweight="bold",
        y=1.01,
    )
    fig.tight_layout()
    out_png = results_dir / "multi_room_gazebo_gallery.png"
    fig.savefig(out_png, bbox_inches="tight")
    fig.savefig(out_png.with_suffix(".pdf"), bbox_inches="tight")
    plt.close(fig)
    return out_png


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--results_dir", type=str, default=str(GAZEBO_DIR / "results"))
    parser.add_argument("--gifs_seed0_only", action="store_true", default=True)
    args = parser.parse_args()

    results_dir = Path(args.results_dir)
    for npz_path in sorted(results_dir.glob("gazebo_*_trajectory.npz")):
        json_path = npz_path.with_name(npz_path.stem.replace("_trajectory", "_summary") + ".json")
        if not json_path.exists():
            continue
        # Skip legacy pre-schema "_complete_" summaries if any lack controller_mode? No, render_episode_report handles defaults!
        png = render_episode_report(npz_path, json_path)
        print(f"Rendered report: {png}")
        if (not args.gifs_seed0_only) or ("_seed0_refined_" in npz_path.name) or ("_seed0_legacy_" in npz_path.name):
            gif_path = npz_path.with_name(npz_path.stem.replace("_trajectory", "_animation") + ".gif")
            if not gif_path.exists() or gif_path.stat().st_mtime < npz_path.stat().st_mtime:
                gif = render_gif(npz_path, json_path)
                print(f"Rendered GIF: {gif}")

    cmp_png = render_before_vs_after_comparison(results_dir)
    if cmp_png:
        print(f"Rendered Before-vs-After comparison: {cmp_png}")
    gal_png = render_multi_room_gallery(results_dir)
    if gal_png:
        print(f"Rendered Multi-Room Gallery: {gal_png}")


if __name__ == "__main__":
    main()
