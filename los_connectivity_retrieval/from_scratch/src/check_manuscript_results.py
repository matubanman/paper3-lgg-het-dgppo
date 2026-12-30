"""Deterministic cross-check of all manuscript-reported benchmark diagnostics."""

from __future__ import annotations

import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"


def read_csv(name: str) -> list[dict]:
    with (RESULTS / name).open(newline="", encoding="utf-8") as handle:
        return list(csv.DictReader(handle))


def approx(a: float, b: float, tol: float = 1e-4) -> bool:
    return abs(float(a) - float(b)) <= tol


def main() -> None:
    # 1. Trajectory component equivalence
    eq = json.loads((RESULTS / "lgg_component_equivalence_report.json").read_text(encoding="utf-8"))
    assert eq["pass"] is True and eq["component_equivalence_failures"] == 0
    assert eq["physical_connected_frames_checked"] == 900

    # 2. 20-seed Open benchmark
    open_sum = json.loads((RESULTS / "connectivity_open_20seeds_summary.json").read_text(encoding="utf-8"))
    comp = open_sum["smooth_lgg_los_constrained"]
    base = open_sum["transport_only"]
    assert comp["n"] == 20 and base["n"] == 20
    assert comp["all_discovered_count"] == 20 and base["all_discovered_count"] == 20
    assert approx(comp["return_physical_connectivity_pct"]["mean"], 100.0)
    assert approx(comp["return_lgg_connectivity_pct"]["mean"], 100.0)
    assert approx(comp["qp_feasible_pct"]["mean"], 100.0)
    assert approx(comp["min_robot_clearance"]["mean"], 0.17146131, tol=1e-4)
    assert approx(base["min_robot_clearance"]["mean"], 0.11853984, tol=1e-4)
    assert approx(comp["max_network_diameter"]["mean"], 4.17338256, tol=1e-4)
    assert approx(comp["final_recovery_max_dist"]["mean"], 3.81910047, tol=1e-4)
    assert approx(base["final_recovery_max_dist"]["mean"], 4.25388980, tol=1e-4)
    assert approx(comp["mean_observer_velocity_rmse"]["mean"], 0.09874608, tol=1e-4)

    # 3. 20-seed Sparse Nonconvex Obstacles benchmark
    obs = read_csv("connectivity_obstacles_20seeds.csv")
    obs_sum = json.loads((RESULTS / "connectivity_obstacles_20seeds_summary.json").read_text(encoding="utf-8"))
    assert len(obs) == 20 and obs_sum["all_discovered_count"] == 20
    assert approx(obs_sum["return_physical_connectivity_pct_mean"], 100.0)
    assert approx(obs_sum["return_lgg_connectivity_pct_mean"], 100.0)
    assert obs_sum["min_body_clearance_min"] > 0.060
    assert obs_sum["min_robot_clearance_min"] > 0.075
    assert approx(obs_sum["min_body_clearance_mean"], 0.06313395, tol=1e-4)
    assert approx(obs_sum["qp_feasible_pct_mean"], 98.96666667, tol=1e-4)
    assert approx(obs_sum["max_qp_violation_mean"], 0.06480213, tol=1e-4)

    # 4. 10-seed Full-Scale Mapped Office benchmark
    off_rows = read_csv("connectivity_office_10seeds.csv")
    off_sum = json.loads((RESULTS / "connectivity_office_10seeds_summary.json").read_text(encoding="utf-8"))
    assert len(off_rows) == 20
    off_c = off_sum["complete"]
    off_b = off_sum["transport_only"]
    assert off_c["n"] == 10 and off_c["all_discovered_count"] == 10
    assert approx(off_c["patrol_physical_connectivity_pct"]["mean"], 100.0)
    assert approx(off_c["return_physical_connectivity_pct"]["mean"], 100.0)
    assert approx(off_c["return_lgg_connectivity_pct"]["mean"], 100.0)
    assert off_c["min_body_clearance"]["min"] > 0.008
    assert off_c["min_robot_clearance"]["min"] > 0.025
    assert approx(off_c["min_body_clearance"]["mean"], 0.04957566, tol=1e-4)
    assert approx(off_c["min_robot_clearance"]["mean"], 0.05068927, tol=1e-4)
    assert approx(off_c["qp_feasible_pct"]["mean"], 86.03960396, tol=1e-4)
    assert approx(off_c["final_recovery_max_dist"]["mean"], 4.76668284, tol=1e-4)
    assert approx(off_b["patrol_physical_connectivity_pct"]["mean"], 23.26588235, tol=1e-4)
    assert approx(off_b["return_physical_connectivity_pct"]["mean"], 0.0)
    assert off_b["min_body_clearance"]["mean"] < -0.08
    assert off_b["min_robot_clearance"]["mean"] < -0.19
    assert approx(off_b["final_recovery_max_dist"]["mean"], 23.49533782, tol=1e-4)

    # 5. Sweeps & Ablations
    noise = read_csv("connectivity_noise_sweep.csv")
    assert len(noise) == 20 and all(approx(r["return_physical_connectivity_pct"], 100.0) for r in noise)
    assert all(approx(r["qp_feasible_pct"], 100.0) for r in noise)

    team = read_csv("connectivity_team_size_sweep.csv")
    assert len(team) == 25 and all(approx(r["return_physical_connectivity_pct"], 100.0) for r in team)

    topo = json.loads((RESULTS / "connectivity_topology_ablation_summary.json").read_text(encoding="utf-8"))
    assert approx(topo["smooth"]["return_physical_connectivity_pct_mean"], 100.0)
    assert approx(topo["hard"]["return_physical_connectivity_pct_mean"], 100.0)

    dropout = read_csv("connectivity_edge_dropout_10seeds.csv")
    assert len(dropout) == 10 and all(r["dropout_applied"] == "True" for r in dropout)
    assert all(approx(r["return_physical_connectivity_pct"], 100.0) for r in dropout)
    assert all(approx(r["qp_feasible_pct"], 100.0) for r in dropout)

    print("all manuscript numeric consistency checks passed (Open n=20, Obstacles n=20, Office n=10, Sweeps & Ablations)")


if __name__ == "__main__":
    main()
