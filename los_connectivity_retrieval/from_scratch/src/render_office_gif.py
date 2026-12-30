"""Render an animated visualization GIF for the mapped Office retrieval scene."""

from __future__ import annotations

import json
import os
import sys
from typing import Tuple

import matplotlib as mpl
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.animation import PillowWriter

sys.path.insert(0, os.path.dirname(__file__))

from connectivity_retrieval_sim import Config, compute_lgg_weights, run_episode
from los_scene_sim import information_graph, polyline_sample
from mission_scene import office_retrieval_scene


mpl.rcParams.update({
    "font.family": "DejaVu Sans",
    "font.size": 8.5,
})


def make_office_config() -> Config:
    cfg = Config()
    cfg.dt = 0.12
    cfg.sensing_range = 2.80
    cfg.switch_range = 1.55
    cfg.max_speed = 0.84
    cfg.leader_speed = 0.54
    cfg.path_lookahead_points = 14
    cfg.path_progress_search_points = 28
    cfg.coverage_horizon = 255.0
    cfg.total_horizon = 400.0
    return cfg


def render_office_gif(
    result: dict | None = None,
    scene=None,
    cfg: Config | None = None,
    output_gif: str | None = None,
    frame_stride: int = 24,
    fps: int = 12,
) -> Tuple[str, dict]:
    cfg = cfg or make_office_config()
    scene = scene or office_retrieval_scene()
    if result is None:
        result = run_episode(seed=0, constrained=True, cfg=cfg, scene=scene)

    out_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(out_dir, exist_ok=True)
    if output_gif is None:
        output_gif = os.path.join(out_dir, "connectivity_retrieval_office.gif")

    history = result["history"]
    positions = history["position"]
    modes = history["mode"]
    times = history["time"]
    phases = history["leader_phase"]
    root_conn = history["root_connected"]

    full_route = (
        np.vstack([scene.waypoints, scene.return_waypoints[1:]])
        if scene.return_waypoints is not None
        else scene.waypoints
    )
    path = polyline_sample(full_route, spacing=0.08)
    graph_cfg = type("GraphCfg", (), {
        "sensing_range": cfg.sensing_range,
        "los_margin": cfg.los_margin,
    })()

    # Pre-render static grayscale office background array once.
    bg = np.where(scene.occupancy, 0.18, 0.985)
    extent = [scene.bounds[0], scene.bounds[1], scene.bounds[2], scene.bounds[3]]

    fig, ax = plt.subplots(figsize=(7.6, 6.4), dpi=115)
    writer = PillowWriter(fps=fps)

    frame_indices = list(range(0, len(positions), max(1, frame_stride)))
    if frame_indices[-1] != len(positions) - 1:
        frame_indices.append(len(positions) - 1)

    with writer.saving(fig, output_gif, dpi=115):
        for frame in frame_indices:
            ax.clear()
            ax.imshow(
                bg,
                cmap="gray",
                vmin=0.0,
                vmax=1.0,
                extent=extent,
                origin="upper",
                interpolation="nearest",
                zorder=0,
            )
            ax.plot(
                path[:, 0],
                path[:, 1],
                color="#94a3b8",
                lw=0.95,
                ls="--",
                alpha=0.65,
                zorder=1,
                label="leader map route",
            )

            pos = positions[frame]
            active = [int(m) == 1 for m in modes[frame]]
            adjacency, clearance, distance = information_graph(pos, scene, graph_cfg)
            _, weights = compute_lgg_weights(adjacency, distance, clearance, active, cfg)

            # Plot recent motion trails (last ~18 s) for active robots.
            trail_start = max(0, frame - int(18.0 / cfg.dt))
            ax.plot(
                positions[trail_start:frame + 1, 0, 0],
                positions[trail_start:frame + 1, 0, 1],
                color="#f59e0b",
                lw=1.3,
                alpha=0.65,
                zorder=2,
            )
            for idx_r in range(1, len(pos)):
                if active[idx_r]:
                    ax.plot(
                        positions[trail_start:frame + 1, idx_r, 0],
                        positions[trail_start:frame + 1, idx_r, 1],
                        color="#60a5fa",
                        lw=0.85,
                        alpha=0.45,
                        zorder=2,
                    )

            # Plot physical LOS edges (slate gray) and Smooth LGG edges (emerald).
            for i in range(len(pos)):
                if not active[i]:
                    continue
                for j in range(i + 1, len(pos)):
                    if not active[j]:
                        continue
                    if adjacency[i, j]:
                        ax.plot(
                            [pos[i, 0], pos[j, 0]],
                            [pos[i, 1], pos[j, 1]],
                            color="#94a3b8",
                            lw=0.8,
                            alpha=0.55,
                            zorder=3,
                        )
                    if weights[i, j] > cfg.lgg_active_threshold:
                        lw = 1.1 + 1.3 * float(np.clip(weights[i, j], 0.0, 1.0))
                        ax.plot(
                            [pos[i, 0], pos[j, 0]],
                            [pos[i, 1], pos[j, 1]],
                            color="#059669",
                            lw=lw,
                            alpha=0.92,
                            zorder=4,
                        )

            # Recovery start marker.
            ax.scatter(
                scene.starts[0, 0],
                scene.starts[0, 1],
                s=130,
                facecolors="none",
                edgecolors="#d97706",
                linewidths=1.4,
                ls="--",
                zorder=4,
                label="recovery zone",
            )

            # Leader & followers.
            ax.scatter(
                pos[0, 0],
                pos[0, 1],
                s=95,
                c="#d97706",
                edgecolors="#0f172a",
                linewidths=0.9,
                zorder=6,
                label="leader (has map)",
            )
            wait_idx = [i for i in range(1, len(pos)) if not active[i]]
            act_idx = [i for i in range(1, len(pos)) if active[i]]
            if wait_idx:
                ax.scatter(
                    pos[wait_idx, 0],
                    pos[wait_idx, 1],
                    s=48,
                    c="#64748b",
                    edgecolors="white",
                    linewidths=0.6,
                    zorder=5,
                    label="waiting follower",
                )
            if act_idx:
                ax.scatter(
                    pos[act_idx, 0],
                    pos[act_idx, 1],
                    s=56,
                    c="#2563eb",
                    edgecolors="white",
                    linewidths=0.65,
                    zorder=5,
                    label="active follower (map-free)",
                )

            phase_str = "RETURN" if bool(phases[frame]) else "PATROL"
            conn_str = "CONNECTED" if bool(root_conn[frame]) else "BROKEN"
            n_disc = sum(active[1:])
            ax.set_title(
                f"Mapped Office Communication-Free Retrieval  |  t = {times[frame]:5.1f} s ({phase_str})\n"
                f"Discovered: {n_disc}/{len(pos) - 1}  |  Global LOS: {conn_str}",
                fontsize=9.5,
                fontweight="bold",
                color="#0f172a",
            )
            ax.set_xlim(-14.8, 15.6)
            ax.set_ylim(-11.8, 10.8)
            ax.set_aspect("equal", adjustable="box")
            ax.set_xlabel("x (m)")
            ax.set_ylabel("y (m)")
            handles, labels = ax.get_legend_handles_labels()
            by_label = dict(zip(labels, handles))
            ax.legend(
                by_label.values(),
                by_label.keys(),
                loc="lower right",
                fontsize=7.5,
                frameon=True,
                framealpha=0.92,
            )
            fig.tight_layout()
            writer.grab_frame()

    plt.close(fig)
    summary = {
        "all_discovered": bool(result["all_discovered"]),
        "discovered_count": int(result["discovered_count"]),
        "discovery_time_max": result["discovery_time_max"],
        "return_root_pct": float(result["return_root_pct"]),
        "return_lgg_pct": float(result["return_lgg_pct"]),
        "min_los": float(result["min_los"]),
        "min_clearance": float(result["min_clearance"]),
        "min_robot_clearance": float(result["min_robot_clearance"]),
        "qp_feasible_pct": float(result["qp_feasible_pct"]),
        "max_qp_violation": float(result["max_qp_violation"]),
        "final_recovery_max_dist": float(result["final_recovery_max_dist"]),
        "leader_return_dist_to_start": float(result["leader_return_dist_to_start"]),
    }
    return output_gif, summary


if __name__ == "__main__":
    gif_path, stats = render_office_gif()
    print(gif_path)
    print(json.dumps(stats, indent=2))
