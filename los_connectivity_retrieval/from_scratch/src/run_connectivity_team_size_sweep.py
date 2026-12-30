"""Run the follower team-size scaling diagnostic and write CSV + JSON summary."""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import statistics
import sys
from concurrent.futures import ProcessPoolExecutor

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))

from apf_los_baseline import run_apf_los_episode
from connectivity_retrieval_sim import (
    Config,
    obstacle_retrieval_scene,
    open_retrieval_scene,
    run_episode,
)
from los_scene_sim import Scene, points_clearance_and_gradient, polyline_sample, segment_clearance
from mission_scene import office_retrieval_scene
from run_office_experiment import make_office_benchmark_config


def _resize_2d_scene(base: Scene, cfg: Config, follower_count: int) -> Scene:
    n_target = int(follower_count) + 1
    n_default = int(base.starts.shape[0])
    if n_target <= n_default:
        new_starts = base.starts[:n_target].copy()
    else:
        placed = [base.starts[k].copy() for k in range(n_default)]
        path_cov = polyline_sample(base.waypoints, spacing=0.08)
        disc_max = max(0.50, float(cfg.sensing_range - cfg.distance_buffer - cfg.lookahead - 0.14))
        radii = [r for r in (0.45, 0.70, 0.95, 1.20, 1.50) if r <= disc_max] or [0.5 * disc_max]
        angles = np.linspace(0.0, 2.0 * math.pi, 16, endpoint=False)
        min_wall = float(cfg.body_radius + cfg.obstacle_buffer + 0.14)
        min_los = float(cfg.los_margin + cfg.clearance_buffer + cfg.lookahead + 0.04)
        xmin, xmax, ymin, ymax = map(float, base.bounds)
        for min_sep in (0.65, 0.45, 0.34):
            if len(placed) >= n_target:
                break
            for a_idx in np.linspace(2, len(path_cov) - 3, max((n_target - n_default) * 6, 20)).astype(int):
                if len(placed) >= n_target:
                    break
                anchor = path_cov[int(a_idx)]
                done_here = False
                for rad in radii:
                    if done_here:
                        break
                    for ang in angles:
                        cand = anchor + rad * np.array([math.cos(float(ang)), math.sin(float(ang))])
                        if not (xmin + min_wall <= cand[0] <= xmax - min_wall and ymin + min_wall <= cand[1] <= ymax - min_wall):
                            continue
                        if any(float(np.linalg.norm(cand - p)) < min_sep for p in placed):
                            continue
                        if float(points_clearance_and_gradient(cand[None, :], base)[0][0]) < min_wall:
                            continue
                        if segment_clearance(anchor, cand, base) < min_los:
                            continue
                        placed.append(cand)
                        done_here = True
                        break
        new_starts = np.asarray(placed[:n_target], dtype=float)
    return Scene(
        f"{base.name}_{follower_count}",
        base.bounds,
        base.obstacles.copy(),
        base.waypoints.copy(),
        new_starts,
        return_waypoints=base.return_waypoints.copy() if base.return_waypoints is not None else None,
        occupancy=base.occupancy,
        map_resolution=base.map_resolution,
        map_origin=base.map_origin,
        signed_clearance=base.signed_clearance,
    )


def _run_case(args):
    follower_count, seed, scene_kind, controller = args
    if scene_kind == "office":
        base = office_retrieval_scene()
        cfg = make_office_benchmark_config()
    elif scene_kind == "obstacles":
        base = obstacle_retrieval_scene()
        cfg = Config()
        cfg.dt = 0.10
        cfg.coverage_horizon = 45.0
        cfg.total_horizon = 90.0
    else:
        base = open_retrieval_scene()
        cfg = Config()
        cfg.dt = 0.10
        cfg.coverage_horizon = 45.0
        cfg.total_horizon = 90.0

    scene = _resize_2d_scene(base, cfg, int(follower_count))
    if controller == "apf_los":
        result = run_apf_los_episode(seed=seed, cfg=cfg, scene=scene)
    elif controller == "transport_only":
        result = run_episode(seed=seed, constrained=False, cfg=cfg, scene=scene)
    else:
        result = run_episode(seed=seed, constrained=True, cfg=cfg, scene=scene)
    return {
        "total_robots": int(follower_count) + 1,
        "follower_count": int(follower_count),
        "controller": controller,
        "scene": scene_kind,
        "seed": seed,
        "all_discovered": result["all_discovered"],
        "discovered_count": result["discovered_count"],
        "discovery_time_max": result["discovery_time_max"],
        "return_physical_connectivity_pct": result["return_root_pct"],
        "return_lgg_connectivity_pct": result["return_lgg_pct"],
        "min_los_clearance": result["min_los"],
        "min_robot_clearance": result["min_robot_clearance"],
        "qp_feasible_pct": result["qp_feasible_pct"],
        "max_network_diameter": result["max_graph_diameter"],
    }


def main() -> None:
    parser = argparse.ArgumentParser(description="2D LOS retrieval team-size sweep runner.")
    parser.add_argument(
        "--num-robots",
        type=int,
        nargs="+",
        default=None,
        help="Total robot counts (including 1 Leader), e.g. --num-robots 4 6 8 10",
    )
    parser.add_argument(
        "--followers",
        type=int,
        nargs="+",
        default=None,
        help="Follower counts N_f (excluding Leader), default: 2 3 4 5 6",
    )
    parser.add_argument("--seeds", type=int, default=5, help="Number of seeds per team size (default: 5)")
    parser.add_argument(
        "--scene",
        choices=("open", "obstacles", "office"),
        default="open",
        help="2D benchmark scene (default: open)",
    )
    parser.add_argument(
        "--controller",
        choices=("proposed", "apf_los", "transport_only"),
        default="proposed",
        help="Controller to evaluate (default: proposed)",
    )
    cli = parser.parse_args()

    if cli.num_robots is not None:
        counts = tuple(max(1, int(n) - 1) for n in cli.num_robots)
    elif cli.followers is not None:
        counts = tuple(max(1, int(nf)) for nf in cli.followers)
    else:
        counts = (2, 3, 4, 5, 6)

    cases = [(c, seed, cli.scene, cli.controller) for c in counts for seed in range(int(cli.seeds))]
    workers = min(7, max(2, (os.cpu_count() or 4) - 1))
    with ProcessPoolExecutor(max_workers=workers) as pool:
        rows = list(pool.map(_run_case, cases))

    result_dir = os.path.join(os.path.dirname(os.path.dirname(__file__)), "results")
    os.makedirs(result_dir, exist_ok=True)
    is_default = (
        cli.num_robots is None
        and cli.followers is None
        and cli.scene == "open"
        and cli.controller == "proposed"
        and int(cli.seeds) == 5
    )
    stem = "connectivity_team_size_sweep" if is_default else f"connectivity_team_size_{cli.scene}_{cli.controller}"
    target = os.path.join(result_dir, f"{stem}.csv")
    with open(target, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)

    summary = {}
    for c in counts:
        sub = [r for r in rows if int(r["follower_count"]) == c]
        summary[str(c)] = {}
        for metric in (
            "discovery_time_max",
            "return_physical_connectivity_pct",
            "min_los_clearance",
            "min_robot_clearance",
            "qp_feasible_pct",
            "max_network_diameter",
        ):
            vals = [float(r[metric]) for r in sub if r[metric] is not None]
            summary[str(c)][metric] = {
                "mean": float(statistics.mean(vals)) if vals else float("nan"),
                "std": float(statistics.stdev(vals)) if len(vals) > 1 else 0.0,
                "n": len(vals),
            }

    with open(os.path.join(result_dir, f"{stem}_summary.json"), "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2)
    print(target)


if __name__ == "__main__":
    main()
