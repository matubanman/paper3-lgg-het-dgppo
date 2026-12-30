"""Formation-free, communication-free LOS connectivity retrieval simulator.

Upgraded four-module traditional control architecture:
1. Noise-matched semi-implicit relative-motion observer (URED-type).
2. Stateless C^1 Smooth LoS-Gabriel (LGG) reconstruction with witness-relaxed
   topology-coupled Control Barrier Functions (CBFs).
3. Stateless Visibility-Pivot geodesic transport around nonconvex corners.
4. Near-identity diffeomorphism (look-ahead offset point) unified 2-D convex
   (v, omega) CBF-QP realization for differential-drive robots.

Information boundary:
- Leader (index 0) calls ``leader_global_plan(scene, cfg)`` once to obtain its
  map-derived patrol and return route, guarded by ``Config.leader_has_global_map``.
- Followers (indices 1..N-1) remain strictly map-free and communication-free:
  each follower receives only its own odometry, noisy body-frame relative LOS
  position measurements to visible robots, and local range/LOS-clearance scans
  bounded within its local sensing radius.
"""

from __future__ import annotations

import csv
import math
import os
from itertools import combinations
from typing import Dict, Iterable, List, Sequence, Tuple

import numpy as np

from los_scene_sim import (
    Scene,
    information_graph,
    local_obstacle_measurement,
    point_clearance,
    points_clearance_and_gradient,
    polyline_sample,
    rotation,
    segment_clearance,
    smooth_segment_geometry,
    unit,
)
from mission_scene import retrieval_scene


WAIT, ACTIVE = range(2)


class Config:
    dt = 0.04
    coverage_horizon = 65.0
    total_horizon = 135.0
    sensing_range = 1.55
    los_margin = 0.08
    distance_buffer = 0.06
    clearance_buffer = 0.02
    max_speed = 0.58
    min_reverse_speed = -0.22
    max_omega = 1.5
    heading_gain = 2.4
    # Look-ahead offset l for near-identity diffeomorphism q_i = p_i + l * t_i.
    lookahead = 0.07
    leader_speed = 0.38
    path_lookahead_points = 20
    # Bound forward path-index advance per step (~0.9 m at 0.025 m sample spacing)
    # so out-and-back room patrol spurs are never short-circuited across branches.
    path_progress_search_points = 36
    leader_has_global_map = True
    follower_obstacle_sensing_radius = 0.65

    # Leader local LGG-critical pacing margins (evaluated strictly on retained
    # local LGG edges w_0j, never locking on released redundant chords).
    leader_follow_distance = 1.45
    leader_los_gate_clearance = 0.11
    leader_los_slowdown_margin = 0.36
    leader_range_slowdown_margin = 0.38

    # Smooth LoS-Gabriel stress & two-hop witness parameters.
    switch_range = 0.85
    stress_clearance_ref = 0.36
    stress_distance_tie = 0.15
    stress_sharpness = 18.0
    witness_margin = 0.05
    witness_transition = 0.10
    witness_safe_stress = 1.25
    witness_distance_buffer = 0.04
    witness_clearance_buffer = 0.015
    lgg_active_threshold = 1.0e-4

    # Witness-relaxed CBF relaxation constants: hdot + gamma*h >= -M*(1 - w_ij).
    range_gamma = 2.2
    los_gamma = 2.0
    witness_relax_range = 1.20
    witness_relax_los = 1.00
    clearance_sharpness = 75.0
    los_cbf_activation = 0.55

    # Stateless Visibility-Pivot geodesic transport parameters.
    kp = 0.92
    kv = 0.70
    leader_pinning_gain = 2.0
    cohesion_free_radius = 0.44
    pivot_trigger_clearance = 0.42
    pivot_protrusion_min = 0.06
    pivot_transition_clearance = 0.18
    pivot_offset = 0.30
    pivot_tangent_offset = 0.32
    pivot_tau_min = 0.08
    pivot_tau_transition = 0.10

    # Local robot-to-robot and obstacle physical safety margins.
    body_radius = 0.10
    obstacle_buffer = 0.04
    obstacle_probe = 0.42
    obstacle_soft_probe = 0.48
    obstacle_soft_gain = 0.24
    obstacle_gamma = 2.4
    collision_buffer = 0.035
    collision_gamma = 3.2
    collision_barrier_activation = 0.16
    collision_soft_range = 0.82
    collision_soft_gain = 0.48

    # 2-D CBF-QP slack penalties (used only when zero-slack polygon is empty).
    qp_rho_safety = 1.0e5
    qp_rho_connectivity = 2.5e3
    qp_rho_tube = 600.0
    qp_rho_widen = 160.0
    max_q_speed = 0.70

    # Zero-communication Cooperative Visibility-Widening & Doorway-Clearing parameters.
    coop_widen_gain = 0.25
    coop_widen_trigger_clearance = 0.44
    coop_widen_transition = 0.16
    coop_clear_gain = 0.32
    coop_door_clearance = 0.38
    coop_clear_asymmetry_min = 0.07
    coop_clear_distance = 0.90
    coop_clear_radial_weight = 0.65
    coop_clear_tangent_weight = 0.75
    coop_asymmetry_ref = 0.18
    coop_free_clearance_min = 0.36
    coop_open_sigma = 0.15
    coop_chirality_bias = 0.04
    coop_los_buffer = 0.055
    leader_tube_max_radius = 0.34
    leader_tube_min_radius = 0.07
    leader_tube_margin = 0.03
    leader_widen_gain = 0.28
    leader_tube_gamma = 2.4

    # Sensor noise and wheel geometry.
    measurement_std = 0.004
    bearing_std = 0.006
    wheel_radius = 0.055
    axle_length = 0.30

    # Noise-matched semi-implicit URED relative-motion observer parameters.
    observer_kd1 = 2.6
    observer_kd2 = 2.4
    observer_mu = 0.15
    observer_sign_eps = 0.022


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def smooth_max(a: float, b: float, sharpness: float = 18.0) -> float:
    largest = max(float(a), float(b))
    return largest + math.log(
        math.exp(sharpness * (float(a) - largest))
        + math.exp(sharpness * (float(b) - largest))
    ) / sharpness


def smooth_step(value: float) -> float:
    clipped = float(np.clip(value, 0.0, 1.0))
    return clipped * clipped * (3.0 - 2.0 * clipped)


def open_retrieval_scene() -> Scene:
    """Open-space benchmark isolating discovery, LGG topology, and transport."""
    base = retrieval_scene()
    return Scene(
        base.name + "_open",
        base.bounds,
        np.zeros((0, 4), dtype=float),
        base.waypoints.copy(),
        base.starts.copy(),
    )


def obstacle_retrieval_scene() -> Scene:
    """Sparse local-obstacle stress scene with nonconvex occlusion corners."""
    base = open_retrieval_scene()
    obstacles = np.asarray([
        (0.05, 0.35, -1.05, -0.65),
        (-0.85, -0.55, 0.78, 1.08),
        (1.42, 1.78, 1.62, 1.98),
    ], dtype=float)
    return Scene(
        base.name.replace("_open", "_obstacles"),
        base.bounds,
        obstacles,
        base.waypoints.copy(),
        base.starts.copy(),
    )


def leader_global_plan(scene: Scene, cfg: Config) -> np.ndarray:
    """Explicit information boundary: only the leader accesses the map route."""
    if not bool(cfg.leader_has_global_map):
        raise RuntimeError(
            "The retrieval mission requires the leader to own the global map "
            "and its precomputed coverage route."
        )
    route = np.asarray(scene.waypoints, dtype=float)
    if route.ndim != 2 or route.shape[0] < 2 or route.shape[1] != 2:
        raise ValueError("The leader global map planner must provide at least two 2-D waypoints.")
    return route.copy()


def leader_velocity(
    position: np.ndarray,
    heading: float,
    path: np.ndarray,
    cfg: Config,
    progress_index: int = 0,
    scene: Scene | None = None,
) -> Tuple[float, float, np.ndarray, int]:
    """Compute nominal leader mission velocity along a monotone path window."""
    index = int(np.clip(progress_index, 0, len(path) - 1))
    search_end = min(
        len(path),
        index + max(int(cfg.path_progress_search_points), int(cfg.path_lookahead_points) + 1),
    )
    forward_distances = np.linalg.norm(path[index:search_end] - position[None, :], axis=1)
    nearest_ahead = index + int(np.argmin(forward_distances))
    # Allow lateral outer-lane tube excursion without stalling monotone path progress.
    advance_radius = max(0.82, float(getattr(cfg, "leader_tube_max_radius", 0.34)) + 0.48)
    if float(forward_distances[nearest_ahead - index]) <= advance_radius:
        index = max(index, nearest_ahead)
    target_index = min(index + int(cfg.path_lookahead_points), len(path) - 1)
    if scene is not None and scene.occupancy is not None:
        while target_index > index + 2:
            if segment_clearance(position, path[target_index], scene, sample_spacing=0.08) >= cfg.body_radius:
                break
            target_index -= 2
    target = path[target_index]
    dist_to_end = float(np.linalg.norm(path[-1] - position))
    if target_index == len(path) - 1 and dist_to_end < 0.08:
        return 0.0, 0.0, np.zeros(2, dtype=float), len(path) - 1

    if target_index < len(path) - 1:
        tangent = unit(path[target_index + 1] - path[target_index])
    elif target_index > 0:
        tangent = unit(path[target_index] - path[target_index - 1])
    else:
        tangent = np.array([1.0, 0.0])
    desired = unit(target - position, tangent)
    target_heading = math.atan2(float(desired[1]), float(desired[0]))
    error = wrap_angle(target_heading - heading)
    leader_cap = min(cfg.max_speed * 0.72, cfg.leader_speed * 1.12)
    speed = min(leader_cap, cfg.leader_speed + 0.25 * float(np.linalg.norm(target - position)))
    speed *= max(0.0, math.cos(error))
    if target_index == len(path) - 1:
        speed = min(speed, 1.5 * dist_to_end)
    omega = float(np.clip(cfg.heading_gain * error, -cfg.max_omega, cfg.max_omega))
    velocity = speed * desired
    return speed, omega, velocity, index


def relative_measurement(
    observer: int,
    target: int,
    position: np.ndarray,
    heading: np.ndarray,
    rng: np.random.Generator,
    cfg: Config,
) -> np.ndarray:
    """Synthesize a noisy relative-position measurement via local range/bearing."""
    relative = position[target] - position[observer]
    relative_body = rotation(-heading[observer]) @ relative
    rho = max(1e-6, float(np.linalg.norm(relative_body)) + float(rng.normal(0.0, cfg.measurement_std)))
    beta = math.atan2(float(relative_body[1]), float(relative_body[0])) + float(rng.normal(0.0, cfg.bearing_std))
    measured_body = rho * np.array([math.cos(beta), math.sin(beta)], dtype=float)
    return rotation(heading[observer]) @ measured_body


def ured_phi1(error: np.ndarray, mu: float, sign_eps: float) -> np.ndarray:
    """Noise-regularized URED first nonlinear term."""
    magnitude = np.abs(error)
    sat = error / np.sqrt(error * error + sign_eps * sign_eps)
    return (np.sqrt(magnitude + sign_eps) - math.sqrt(sign_eps) + mu * magnitude ** 1.5) * sat + (
        error / math.sqrt(sign_eps)
    ) * (sign_eps / (magnitude + sign_eps))


def ured_phi2(error: np.ndarray, mu: float, sign_eps: float) -> np.ndarray:
    """Noise-regularized URED second nonlinear term."""
    magnitude = np.abs(error)
    sat = error / np.sqrt(error * error + sign_eps * sign_eps)
    return 0.5 * sat + 2.0 * mu * error + 1.5 * mu * mu * magnitude * magnitude * sat


def update_relative_observer(
    observer_position: np.ndarray,
    observer_velocity: np.ndarray,
    measured_relative: np.ndarray,
    dt: float,
    cfg: Config,
) -> Tuple[np.ndarray, np.ndarray]:
    """Semi-implicit (symplectic) discrete update for the edge-local URED observer."""
    innovation = observer_position - measured_relative
    phi1 = ured_phi1(innovation, cfg.observer_mu, cfg.observer_sign_eps)
    phi2 = ured_phi2(innovation, cfg.observer_mu, cfg.observer_sign_eps)
    next_velocity = observer_velocity - dt * cfg.observer_kd2 * phi2
    v_limit = 2.0 * cfg.max_speed + 0.25
    v_norm = float(np.linalg.norm(next_velocity))
    if v_norm > v_limit:
        next_velocity = next_velocity * (v_limit / v_norm)
    next_position = observer_position + dt * (-cfg.observer_kd1 * phi1 + next_velocity)
    return next_position, next_velocity


def _edge_stress(distance_val: float, clearance_val: float, cfg: Config) -> float:
    r_ref = max(cfg.sensing_range - cfg.distance_buffer, 1e-6)
    d_term = float(distance_val) / r_ref
    c_ref = float(cfg.stress_clearance_ref)
    c_term = max(0.0, (c_ref - float(clearance_val)) / max(c_ref - cfg.los_margin, 1e-6))
    return smooth_max(d_term, c_term, cfg.stress_sharpness) + cfg.stress_distance_tie * d_term


def _local_bridge_clearance(
    observer_pos: np.ndarray,
    p_m: np.ndarray,
    p_j: np.ndarray,
    scene: Scene,
    cfg: Config,
) -> float:
    """Evaluate two-hop witness clearance strictly inside observer's local scan."""
    sample_sp = 0.07 if scene.occupancy is not None else 0.04
    _, c_min_local, _, _, _, _, _ = smooth_segment_geometry(
        p_m,
        p_j,
        scene,
        sharpness=cfg.clearance_sharpness,
        sample_spacing=sample_sp,
        sensing_origin=observer_pos,
        sensing_radius=cfg.sensing_range + cfg.obstacle_probe,
    )
    return c_min_local


def compute_lgg_weights(
    adjacency: np.ndarray,
    distance: np.ndarray,
    clearance: np.ndarray,
    active: Sequence[bool],
    cfg: Config,
    observed_position: np.ndarray | None = None,
    scene: Scene | None = None,
    observer_origins: np.ndarray | None = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Compute stateless C^1 Smooth LoS-Gabriel weights without parent pointers.

    Because smax_kappa(s_im, s_mj) >= s_im >= s_i,j* for the minimum-stress
    active neighbor j*, phi_{i,j*,m} = 0 identically; thus j* naturally retains
    unit weight without any discontinuous argmin override.
    """
    n = adjacency.shape[0]
    stress = np.full((n, n), np.inf, dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        for j in range(n):
            if i == j or not adjacency[i, j] or not active[j]:
                continue
            stress[i, j] = _edge_stress(float(distance[i, j]), float(clearance[i, j]), cfg)

    directed = np.zeros((n, n), dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        neighbors = [j for j in range(n) if j != i and adjacency[i, j] and active[j]]
        bridge_cache: Dict[Tuple[int, int], float] = {}
        for j in neighbors:
            # Smooth boundary observation gate chi_ij = 1 on certified interior.
            chi_r = smooth_step((cfg.sensing_range - float(distance[i, j])) / max(cfg.distance_buffer, 1e-4))
            chi_l = smooth_step((float(clearance[i, j]) - cfg.los_margin) / max(cfg.clearance_buffer, 1e-4))
            weight = max(1e-3, chi_r * chi_l)
            for m in neighbors:
                if m == j or stress[i, m] + cfg.witness_margin >= stress[i, j]:
                    continue
                if observed_position is not None and scene is not None:
                    pair_key = (m, j) if m < j else (j, m)
                    if pair_key not in bridge_cache:
                        p_m = observed_position[i, m]
                        p_j = observed_position[i, j]
                        if not (np.all(np.isfinite(p_m)) and np.all(np.isfinite(p_j))):
                            bridge_cache[pair_key] = np.inf
                        else:
                            b_dist = float(np.linalg.norm(p_m - p_j))
                            if b_dist > cfg.sensing_range - cfg.witness_distance_buffer:
                                bridge_cache[pair_key] = np.inf
                            else:
                                origin_i = observer_origins[i] if observer_origins is not None else 0.5 * (p_m + p_j)
                                b_clear = _local_bridge_clearance(origin_i, p_m, p_j, scene, cfg)
                                if b_clear < cfg.los_margin + cfg.witness_clearance_buffer:
                                    bridge_cache[pair_key] = np.inf
                                else:
                                    bridge_cache[pair_key] = _edge_stress(b_dist, b_clear, cfg)
                    bridge_edge_stress = bridge_cache[pair_key]
                    if not math.isfinite(bridge_edge_stress):
                        continue
                else:
                    if not adjacency[m, j]:
                        continue
                    bridge_edge_stress = stress[m, j]
                bridge = smooth_max(stress[i, m], bridge_edge_stress, cfg.stress_sharpness)
                phi = smooth_step((stress[i, j] - bridge - cfg.witness_margin) / cfg.witness_transition)
                phi *= smooth_step((cfg.witness_safe_stress - bridge) / cfg.witness_transition)
                weight *= (1.0 - phi)
            directed[i, j] = weight
    sym = 0.5 * (directed + directed.T)
    return directed, sym


def compute_hard_lgg_weights(
    adjacency: np.ndarray,
    distance: np.ndarray,
    clearance: np.ndarray,
    active: Sequence[bool],
    cfg: Config,
    observed_position: np.ndarray | None = None,
    scene: Scene | None = None,
    observer_origins: np.ndarray | None = None,
) -> Tuple[np.ndarray, np.ndarray]:
    """Binary LoS-Gabriel comparator using the exact same local witness inputs."""
    n = adjacency.shape[0]
    stress = np.full((n, n), np.inf, dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        for j in range(n):
            if i == j or not adjacency[i, j] or not active[j]:
                continue
            stress[i, j] = _edge_stress(float(distance[i, j]), float(clearance[i, j]), cfg)

    directed = np.zeros((n, n), dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        neighbors = [j for j in range(n) if j != i and adjacency[i, j] and active[j]]
        bridge_cache: Dict[Tuple[int, int], float] = {}
        for j in neighbors:
            keep = True
            for m in neighbors:
                if m == j or stress[i, m] + cfg.witness_margin >= stress[i, j]:
                    continue
                if observed_position is not None and scene is not None:
                    pair_key = (m, j) if m < j else (j, m)
                    if pair_key not in bridge_cache:
                        p_m = observed_position[i, m]
                        p_j = observed_position[i, j]
                        if not (np.all(np.isfinite(p_m)) and np.all(np.isfinite(p_j))):
                            bridge_cache[pair_key] = np.inf
                        else:
                            b_dist = float(np.linalg.norm(p_m - p_j))
                            if b_dist > cfg.sensing_range - cfg.witness_distance_buffer:
                                bridge_cache[pair_key] = np.inf
                            else:
                                origin_i = observer_origins[i] if observer_origins is not None else 0.5 * (p_m + p_j)
                                b_clear = _local_bridge_clearance(origin_i, p_m, p_j, scene, cfg)
                                if b_clear < cfg.los_margin + cfg.witness_clearance_buffer:
                                    bridge_cache[pair_key] = np.inf
                                else:
                                    bridge_cache[pair_key] = _edge_stress(b_dist, b_clear, cfg)
                    bridge_edge_stress = bridge_cache[pair_key]
                    if not math.isfinite(bridge_edge_stress):
                        continue
                else:
                    if not adjacency[m, j]:
                        continue
                    bridge_edge_stress = stress[m, j]
                bridge = smooth_max(stress[i, m], bridge_edge_stress, cfg.stress_sharpness)
                if bridge + cfg.witness_margin < stress[i, j] and bridge < cfg.witness_safe_stress:
                    keep = False
                    break
            directed[i, j] = 1.0 if keep else 0.0
    sym = 0.5 * (directed + directed.T)
    return directed, sym


def project_halfspaces(
    u_nom: np.ndarray,
    constraints: Sequence[Tuple[np.ndarray, float]],
    max_norm: float,
) -> Tuple[np.ndarray, bool, float]:
    """Exact active-set projection onto a 2-D half-space intersection."""
    u0 = np.asarray(u_nom, dtype=float)
    if not constraints:
        norm = float(np.linalg.norm(u0))
        return (u0 if norm <= max_norm else u0 * max_norm / max(norm, 1e-12), True, 0.0)
    A_all = np.asarray([c[0] for c in constraints], dtype=float)
    b_all = np.asarray([c[1] for c in constraints], dtype=float)

    def max_viol(u: np.ndarray) -> float:
        return float(max(0.0, float(np.max(b_all - A_all @ u))))

    if max_viol(u0) <= 1e-8 and float(np.linalg.norm(u0)) <= max_norm + 1e-8:
        return u0, True, 0.0

    candidates = [u0]
    m = len(constraints)
    for k in range(m):
        ak = A_all[k]
        denom = float(ak @ ak)
        if denom > 1e-12:
            candidates.append(u0 + ((b_all[k] - float(ak @ u0)) / denom) * ak)
    for i, j in combinations(range(m), 2):
        A2 = A_all[[i, j]]
        det = float(A2[0, 0] * A2[1, 1] - A2[0, 1] * A2[1, 0])
        if abs(det) > 1e-10:
            b2 = b_all[[i, j]]
            candidates.append(np.linalg.solve(A2, b2))

    feasible = [u for u in candidates if max_viol(u) <= 1e-7]
    if feasible:
        best = min(feasible, key=lambda u: float(np.sum((u - u0) ** 2)))
        norm = float(np.linalg.norm(best))
        if norm > max_norm:
            best = best * (max_norm / norm)
        return best, max_viol(best) <= 1e-6, max_viol(best)
    best = min(candidates, key=max_viol)
    norm = float(np.linalg.norm(best))
    if norm > max_norm:
        best = best * (max_norm / norm)
    return best, False, max_viol(best)


def solve_offset_unicycle_cbf_qp(
    v_nom: float,
    omega_nom: float,
    heading: float,
    cbf_constraints: Sequence[Tuple[np.ndarray, float, float]],
    cfg: Config,
    v_min_override: float | None = None,
    v_max_override: float | None = None,
) -> Tuple[float, float, np.ndarray, bool, float]:
    """Solve the unified 2-D offset-point (v, omega) convex CBF-QP.

    Decision variable in body-rate coordinates is u_b = (v, u_lat) where
    u_lat = l * omega in [-l * omega_max, +l * omega_max], and
    q_dot = mu = v * t + u_lat * n_perp. Because {t, n_perp} is orthonormal,
    ||mu - mu_nom||^2 == (v - v_nom)^2 + (u_lat - l * omega_nom)^2.

    1. First checks exact zero-slack feasibility over all constraints (hard +
       cooperative pre-widening) via 2-D polygon active-set enumeration.
    2. If soft cooperative widening touches an opposite wall while hard safety
       & connectivity constraints remain feasible, selects the cooperative-optimal
       vertex inside the hard zero-slack polygon (preserving 100% hard invariance).
    3. Only if the hard zero-slack polygon is empty, solves the strongly convex
       piecewise-quadratic slack relaxation on the actuator box.
    """
    ell = float(cfg.lookahead)
    t_vec = np.array([math.cos(heading), math.sin(heading)], dtype=float)
    n_perp = np.array([-math.sin(heading), math.cos(heading)], dtype=float)

    v_min = float(cfg.min_reverse_speed if v_min_override is None else v_min_override)
    v_max = float(cfg.max_speed if v_max_override is None else v_max_override)
    ulat_max = ell * float(cfg.max_omega)

    ub_nom = np.array([
        float(np.clip(v_nom, v_min, v_max)),
        float(np.clip(ell * omega_nom, -ulat_max, ulat_max)),
    ], dtype=float)

    if not cbf_constraints:
        v_star = float(ub_nom[0])
        omega_star = float(ub_nom[1] / max(ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, True, 0.0

    # Transform 2-D world half-spaces a^T mu >= b into body-rate coordinates
    # alpha_v * v + alpha_lat * u_lat >= b.
    a_body = np.asarray(
        [[float(a @ t_vec), float(a @ n_perp)] for a, _, _ in cbf_constraints],
        dtype=float,
    )
    b_cbf = np.asarray([float(b) for _, b, _ in cbf_constraints], dtype=float)
    rhos = np.asarray([float(rho) for _, _, rho in cbf_constraints], dtype=float)
    hard_thresh = 0.5 * float(cfg.qp_rho_connectivity)
    hard_mask = rhos >= hard_thresh

    # Include the 4 hard actuator box constraints in the zero-slack polygon.
    box_A = np.array([
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
    ], dtype=float)
    box_b = np.array([v_min, -v_max, -ulat_max, -ulat_max], dtype=float)

    A_all = np.vstack([a_body, box_A])
    b_all = np.concatenate([b_cbf, box_b])

    def hard_cbf_violation(ub: np.ndarray) -> float:
        if not np.any(hard_mask):
            return 0.0
        residuals = b_cbf[hard_mask] - a_body[hard_mask] @ ub
        return float(max(0.0, float(np.max(residuals))))

    def all_violation(ub: np.ndarray) -> float:
        residuals = b_all - A_all @ ub
        return float(max(0.0, float(np.max(residuals))))

    if all_violation(ub_nom) <= 1e-8:
        v_star = float(ub_nom[0])
        omega_star = float(ub_nom[1] / max(ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, True, 0.0

    candidates = []
    m_tot = A_all.shape[0]
    for k in range(m_tot):
        ak = A_all[k]
        denom = float(ak @ ak)
        if denom > 1e-12:
            cand = ub_nom + ((b_all[k] - float(ak @ ub_nom)) / denom) * ak
            if all_violation(cand) <= 1e-7:
                candidates.append(cand)
    for i, j in combinations(range(m_tot), 2):
        A2 = A_all[[i, j]]
        det = float(A2[0, 0] * A2[1, 1] - A2[0, 1] * A2[1, 0])
        if abs(det) > 1e-10:
            cand = np.linalg.solve(A2, b_all[[i, j]])
            if all_violation(cand) <= 1e-7:
                candidates.append(cand)

    if candidates:
        ub_star = min(candidates, key=lambda u: float(np.sum((u - ub_nom) ** 2)))
        ub_star[0] = float(np.clip(ub_star[0], v_min, v_max))
        ub_star[1] = float(np.clip(ub_star[1], -ulat_max, ulat_max))
        viol = hard_cbf_violation(ub_star)
        v_star = float(ub_star[0])
        omega_star = float(ub_star[1] / max(ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol

    # If soft cooperative widening constraints are present, check exact hard zero-slack polygon first.
    if not np.all(hard_mask):
        soft_mask = ~hard_mask
        A_hard = np.vstack([a_body[hard_mask], box_A]) if np.any(hard_mask) else box_A
        b_hard = np.concatenate([b_cbf[hard_mask], box_b]) if np.any(hard_mask) else box_b

        def hard_all_viol(ub: np.ndarray) -> float:
            return float(max(0.0, float(np.max(b_hard - A_hard @ ub))))

        def soft_penalized_cost(ub: np.ndarray) -> float:
            s_res = np.maximum(0.0, b_cbf[soft_mask] - a_body[soft_mask] @ ub)
            return float(np.sum((ub - ub_nom) ** 2) + np.sum(rhos[soft_mask] * s_res * s_res))

        hard_cands = [ub_nom] if hard_all_viol(ub_nom) <= 1e-7 else []
        mh = A_hard.shape[0]
        for k in range(mh):
            ak = A_hard[k]
            denom = float(ak @ ak)
            if denom > 1e-12:
                cand = ub_nom + ((b_hard[k] - float(ak @ ub_nom)) / denom) * ak
                if hard_all_viol(cand) <= 1e-7:
                    hard_cands.append(cand)
        for i, j in combinations(range(mh), 2):
            A2 = A_hard[[i, j]]
            det = float(A2[0, 0] * A2[1, 1] - A2[0, 1] * A2[1, 0])
            if abs(det) > 1e-10:
                cand = np.linalg.solve(A2, b_hard[[i, j]])
                if hard_all_viol(cand) <= 1e-7:
                    hard_cands.append(cand)
        if hard_cands:
            ub_star = min(hard_cands, key=soft_penalized_cost)
            ub_star[0] = float(np.clip(ub_star[0], v_min, v_max))
            ub_star[1] = float(np.clip(ub_star[1], -ulat_max, ulat_max))
            viol = hard_cbf_violation(ub_star)
            v_star = float(ub_star[0])
            omega_star = float(ub_star[1] / max(ell, 1e-6))
            return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol

    # Minimum-slack strongly convex 2-D relaxation over actuator rectangle.
    ub = ub_nom.copy()
    for _ in range(14):
        residuals = b_cbf - a_body @ ub
        active_mask = residuals > 0.0
        grad = ub - ub_nom
        hess = np.eye(2, dtype=float)
        if np.any(active_mask):
            A_act = a_body[active_mask]
            r_act = residuals[active_mask]
            w_act = rhos[active_mask]
            grad = grad - A_act.T @ (w_act * r_act)
            hess = hess + A_act.T @ (w_act[:, None] * A_act)
        step = np.linalg.solve(hess, grad)
        # Projected backtracking line search on the 2-D actuator rectangle.
        def obj(u_test: np.ndarray) -> float:
            res = np.maximum(0.0, b_cbf - a_body @ u_test)
            return 0.5 * float(np.sum((u_test - ub_nom) ** 2) + np.sum(rhos * res * res))

        f0 = obj(ub)
        alpha = 1.0
        improved = False
        for _ in range(8):
            trial = np.array([
                float(np.clip(ub[0] - alpha * step[0], v_min, v_max)),
                float(np.clip(ub[1] - alpha * step[1], -ulat_max, ulat_max)),
            ], dtype=float)
            if obj(trial) <= f0 - 1e-12:
                ub = trial
                improved = True
                break
            alpha *= 0.5
        if not improved or float(np.linalg.norm(step)) < 1e-9:
            break

    viol = hard_cbf_violation(ub)
    v_star = float(ub[0])
    omega_star = float(ub[1] / max(ell, 1e-6))
    return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol


def nominal_to_body_rates(
    u_nom: np.ndarray,
    heading: float,
    cfg: Config,
) -> Tuple[float, float]:
    """Convert planar nominal velocity into nonsingular forward-aligning rates."""
    mag = float(np.linalg.norm(u_nom))
    if mag <= 1e-6:
        return 0.0, 0.0
    target_heading = math.atan2(float(u_nom[1]), float(u_nom[0]))
    err = wrap_angle(target_heading - heading)
    v_nom = float(np.clip(mag * max(0.0, math.cos(err)), 0.0, cfg.max_speed))
    omega_nom = float(np.clip(cfg.heading_gain * err, -cfg.max_omega, cfg.max_omega))
    return v_nom, omega_nom


def center_to_unicycle(
    u: np.ndarray,
    position: np.ndarray,
    heading: float,
    cfg: Config,
) -> Tuple[float, float, np.ndarray]:
    """Unconstrained unicycle realization comparator."""
    v_nom, omega_nom = nominal_to_body_rates(u, heading, cfg)
    actual_velocity = v_nom * np.array([math.cos(heading), math.sin(heading)], dtype=float)
    return v_nom, omega_nom, actual_velocity


def build_local_cbf_constraints(
    i: int,
    q_i: np.ndarray,
    p_i: np.ndarray,
    lgg_neighbors: Sequence[int],
    lgg_weights_i: np.ndarray,
    collision_neighbors: Sequence[int],
    neighbor_positions_lgg: np.ndarray,
    neighbor_positions_raw: np.ndarray,
    neighbor_velocities: np.ndarray,
    scene: Scene,
    cfg: Config,
    is_leader: bool = False,
) -> List[Tuple[np.ndarray, float, float]]:
    """Construct local physical-safety and witness-relaxed connectivity CBFs
    on the look-ahead offset control point q_i = p_i + l * t_i.
    """
    ell = float(cfg.lookahead)
    constraints: List[Tuple[np.ndarray, float, float]] = []
    has_interior_obstacles = (
        scene.occupancy is not None
        or (scene.obstacles is not None and len(scene.obstacles) > 0)
    )

    # 1. Local obstacle CBF evaluated at q_i within local range sensor radius.
    sense_r = (cfg.sensing_range + cfg.obstacle_probe) if not is_leader else 10.0
    obs_d, obs_closest = local_obstacle_measurement(q_i, scene, sense_r)
    if obs_d < cfg.obstacle_probe:
        obs_normal = unit(q_i - obs_closest, np.array([1.0, 0.0]))
        h_obs = float(obs_d - cfg.body_radius - ell - cfg.obstacle_buffer)
        constraints.append((obs_normal, float(-cfg.obstacle_gamma * h_obs), cfg.qp_rho_safety))

    # 2. Pairwise inter-robot collision CBF on ALL physically visible robots.
    for j in collision_neighbors:
        p_j_raw = neighbor_positions_raw[j]
        if not np.all(np.isfinite(p_j_raw)):
            continue
        rel_q = q_i - p_j_raw
        dist_q = max(float(np.linalg.norm(rel_q)), 1e-8)
        normal_q = rel_q / dist_q
        h_col = dist_q - (2.0 * cfg.body_radius + ell + cfg.collision_buffer)
        if h_col < cfg.collision_barrier_activation:
            v_j = neighbor_velocities[j]
            b_col = float(-cfg.collision_gamma * h_col + normal_q @ v_j)
            constraints.append((normal_q, b_col, cfg.qp_rho_safety))

    # 3. Witness-relaxed range & smooth LOS clearance CBFs on retained LGG edges.
    d_obs_pi = (
        float(points_clearance_and_gradient(p_i[None, :], scene)[0][0])
        if (has_interior_obstacles and not is_leader)
        else float("inf")
    )
    delta_coop_max = float(getattr(cfg, "coop_los_buffer", 0.055))
    asym_ref = max(float(getattr(cfg, "coop_asymmetry_ref", 0.18)), 1e-3)
    c_free_min = float(getattr(cfg, "coop_free_clearance_min", 0.36))
    rho_widen = float(getattr(cfg, "qp_rho_widen", 160.0))

    for j in lgg_neighbors:
        w_ij = float(np.clip(lgg_weights_i[j], 0.0, 1.0))
        if w_ij <= cfg.lgg_active_threshold:
            continue
        p_j = neighbor_positions_lgg[j]
        v_j = neighbor_velocities[j]
        if not np.all(np.isfinite(p_j)):
            continue
        rel_q = q_i - p_j
        dist_q = max(float(np.linalg.norm(rel_q)), 1e-8)
        normal_q = rel_q / dist_q
        h_range = (cfg.sensing_range - cfg.distance_buffer - ell) - dist_q
        relax_r = cfg.witness_relax_range * (1.0 - w_ij)
        b_range = float(-cfg.range_gamma * h_range - normal_q @ v_j - relax_r)
        constraints.append((-normal_q, b_range, cfg.qp_rho_connectivity))

        if has_interior_obstacles or obs_d < cfg.los_cbf_activation + 0.15:
            sample_sp = 0.06 if scene.occupancy is not None else 0.04
            c_soft, _, grad_qi, grad_pj, _, _, _ = smooth_segment_geometry(
                q_i,
                p_j,
                scene,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp,
                sensing_origin=None if is_leader else p_i,
                sensing_radius=None if is_leader else (cfg.sensing_range + cfg.obstacle_probe),
            )
            if c_soft < cfg.los_cbf_activation + delta_coop_max and float(np.linalg.norm(grad_qi)) > 1e-8:
                relax_l = cfg.witness_relax_los * (1.0 - w_ij)
                if c_soft < cfg.los_cbf_activation:
                    h_los = float(c_soft - (cfg.los_margin + cfg.clearance_buffer + 0.5 * ell))
                    # Correct same-sign envelope Jacobian: c_dot = grad_qi^T mu_i + grad_pj^T v_j
                    b_los = float(-cfg.los_gamma * h_los - float(grad_pj @ v_j) - relax_l)
                    constraints.append((grad_qi, b_los, cfg.qp_rho_connectivity))

                # Asymmetric cooperative LOS pre-widening barrier (active when i is in wider space than j):
                if not is_leader and delta_coop_max > 1e-4 and has_interior_obstacles:
                    d_obs_pj = float(points_clearance_and_gradient(p_j[None, :], scene)[0][0])
                    asym_gate = smooth_step((d_obs_pi - d_obs_pj) / asym_ref) * smooth_step(
                        (d_obs_pi - c_free_min) / 0.12
                    )
                    delta_coop_ij = delta_coop_max * w_ij * asym_gate
                    if delta_coop_ij > 1e-3:
                        h_los_coop = float(
                            c_soft - (cfg.los_margin + cfg.clearance_buffer + delta_coop_ij + 0.5 * ell)
                        )
                        b_los_coop = float(-cfg.los_gamma * h_los_coop - float(grad_pj @ v_j) - relax_l)
                        constraints.append((grad_qi, b_los_coop, rho_widen))

    return constraints


def compute_follower_nominal_transport(
    i: int,
    p_i: np.ndarray,
    v_i: np.ndarray,
    lgg_neighbors: Sequence[int],
    lgg_weights_i: np.ndarray,
    visible_robots: Sequence[int],
    observed_pos_i: np.ndarray,
    raw_pos_i: np.ndarray,
    observed_vel_i: np.ndarray,
    scene: Scene,
    cfg: Config,
) -> np.ndarray:
    """Stateless Visibility-Pivot geodesic transport command (map-free)."""
    position_term = np.zeros(2, dtype=float)
    velocity_term = np.zeros(2, dtype=float)
    has_interior_obstacles = (
        scene.occupancy is not None
        or (scene.obstacles is not None and len(scene.obstacles) > 0)
    )

    raw_weights: Dict[int, float] = {}
    for j in lgg_neighbors:
        w_base = float(lgg_weights_i[j])
        if w_base <= cfg.lgg_active_threshold:
            continue
        role_boost = cfg.leader_pinning_gain if j == 0 else 1.0
        raw_weights[j] = w_base * role_boost

    weight_norm = max(1.0, sum(raw_weights.values()))
    sample_sp = 0.06 if scene.occupancy is not None else 0.04
    if has_interior_obstacles:
        d_arr_i, g_arr_i = points_clearance_and_gradient(p_i[None, :], scene)
        d_obs_i = float(d_arr_i[0])
        g_obs_i = g_arr_i[0]
    else:
        d_obs_i = float("inf")
        g_obs_i = np.array([1.0, 0.0], dtype=float)

    coop_term = np.zeros(2, dtype=float)
    k_wide = float(getattr(cfg, "coop_widen_gain", 0.25))
    c_wide = float(getattr(cfg, "coop_widen_trigger_clearance", 0.44))
    dc_wide = max(float(getattr(cfg, "coop_widen_transition", 0.16)), 1e-3)
    k_clr = float(getattr(cfg, "coop_clear_gain", 0.32))
    c_door = float(getattr(cfg, "coop_door_clearance", 0.38))
    delta_clr = float(getattr(cfg, "coop_clear_asymmetry_min", 0.07))
    d_clr = float(getattr(cfg, "coop_clear_distance", 0.90))
    alpha_r = float(getattr(cfg, "coop_clear_radial_weight", 0.65))
    alpha_t = float(getattr(cfg, "coop_clear_tangent_weight", 0.75))
    asym_ref = max(float(getattr(cfg, "coop_asymmetry_ref", 0.18)), 1e-3)
    c_free_min = float(getattr(cfg, "coop_free_clearance_min", 0.36))
    open_sigma = max(float(getattr(cfg, "coop_open_sigma", 0.15)), 1e-3)
    chir_bias = float(getattr(cfg, "coop_chirality_bias", 0.04))
    r_headroom_lim = cfg.sensing_range - cfg.distance_buffer - cfg.lookahead - 0.12

    total_coh_pull = np.zeros(2, dtype=float)
    per_nbr_coh: Dict[int, np.ndarray] = {}
    for j_k, wb_k in raw_weights.items():
        rk = observed_pos_i[j_k] - p_i
        dk = float(np.linalg.norm(rk))
        cv_k = (wb_k / weight_norm) * max(0.0, dk - cfg.cohesion_free_radius) * unit(rk)
        per_nbr_coh[j_k] = cv_k
        total_coh_pull += cv_k

    lead_pass_gate = 1.0
    if 0 in visible_robots and np.all(np.isfinite(raw_pos_i[0])):
        d_i0_raw = float(np.linalg.norm(p_i - raw_pos_i[0]))
        lead_pass_gate = smooth_step((d_i0_raw - 0.55) / 0.25)

    for j, w_boosted in raw_weights.items():
        w = w_boosted / weight_norm
        p_j = observed_pos_i[j]
        r_ij = p_j - p_i
        d_ij = float(np.linalg.norm(r_ij))
        dir_ij = unit(r_ij)
        coh_vec = max(0.0, d_ij - cfg.cohesion_free_radius) * dir_ij

        sigma = 0.0
        pivot_vec = coh_vec
        if has_interior_obstacles:
            c_soft, c_min_seg, grad_pi, _, q_occ, n_occ, tau_star = smooth_segment_geometry(
                p_i,
                p_j,
                scene,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp,
                sensing_origin=p_i,
                sensing_radius=cfg.sensing_range + cfg.obstacle_probe,
            )
            d_obs_j = float(points_clearance_and_gradient(p_j[None, :], scene)[0][0])
            # Nonconvex protrusion depth: positive ONLY when an obstacle corner
            # protrudes between p_i and p_j (zero along straight corridor walls).
            protrusion = min(d_obs_i, d_obs_j) - c_min_seg
            if c_soft < cfg.pivot_trigger_clearance and protrusion > cfg.pivot_protrusion_min:
                gate_c = smooth_step(
                    (cfg.pivot_trigger_clearance - c_soft) / max(cfg.pivot_transition_clearance, 1e-4)
                )
                gate_p = smooth_step((protrusion - cfg.pivot_protrusion_min) / 0.12)
                gate_tau = smooth_step(
                    (tau_star - cfg.pivot_tau_min) / max(cfg.pivot_tau_transition, 1e-4)
                ) * smooth_step((0.92 - tau_star) / max(cfg.pivot_tau_transition, 1e-4))
                sigma = gate_c * gate_p * gate_tau
                n_perp_occ = np.array([-n_occ[1], n_occ[0]], dtype=float)
                tan_sign = 1.0 if float((p_j - q_occ) @ n_perp_occ) >= 0.0 else -1.0
                t_occ = tan_sign * n_perp_occ
                p_vis = q_occ + cfg.pivot_offset * n_occ + cfg.pivot_tangent_offset * t_occ
                pivot_vec = p_vis - p_i

            # Zero-communication Clearance-Asymmetry Cooperative Role Emergence:
            delta_d_clear = d_obs_i - d_obs_j
            n_out = -dir_ij
            pull_other = total_coh_pull - per_nbr_coh[j]
            v_j_est = observed_vel_i[j] if np.all(np.isfinite(observed_vel_i[j])) else np.zeros(2)
            downstream_flow = float(pull_other @ n_out) + 0.35 * float(v_j_est @ n_out)
            flow_gate = smooth_step((downstream_flow - 0.03) / 0.16) * lead_pass_gate
            range_gate = smooth_step((r_headroom_lim - d_ij) / 0.25) * flow_gate

            if delta_d_clear > 0.04 and c_soft < c_wide and protrusion > 0.04 and range_gate > 0.0:
                sigma_wide = smooth_step((delta_d_clear - 0.04) / asym_ref) * smooth_step(
                    (d_obs_i - c_free_min) / 0.12
                )
                g_wide = (
                    smooth_step((c_wide - c_soft) / dc_wide)
                    * smooth_step((protrusion - 0.04) / 0.10)
                    * sigma_wide
                    * range_gate
                )
                g_norm = float(np.linalg.norm(grad_pi))
                if g_wide > 1e-4 and g_norm > 1e-6:
                    coop_term += w * (k_wide * g_wide) * (grad_pi / (g_norm + 1e-6))

            if d_obs_j < c_door and delta_d_clear > delta_clr and 1e-6 < d_ij < d_clr and range_gate > 0.0:
                beta_door = (
                    smooth_step((c_door - d_obs_j) / 0.10)
                    * smooth_step((delta_d_clear - delta_clr) / 0.10)
                    * smooth_step((d_clr - d_ij) / 0.22)
                    * range_gate
                )
                if beta_door > 1e-4:
                    n_out_perp = np.array([-n_out[1], n_out[0]], dtype=float)
                    s_open = math.tanh((float(g_obs_i @ n_out_perp) + chir_bias) / open_sigma)
                    t_open = s_open * n_out_perp
                    coop_term += w * (k_clr * beta_door) * (alpha_r * n_out + alpha_t * t_open)

        eff_pos = (1.0 - sigma) * coh_vec + sigma * pivot_vec
        position_term += w * eff_pos
        velocity_term += w * (observed_vel_i[j] - v_i)

    u_nom = cfg.kp * position_term + cfg.kv * velocity_term + coop_term

    # Smooth short-range separation (tangential passing applied only around leader k == 0).
    for k in visible_robots:
        p_k = raw_pos_i[k]
        if not np.all(np.isfinite(p_k)):
            continue
        rel = p_i - p_k
        dist = float(np.linalg.norm(rel))
        eff_range = 0.72 if k == 0 else 0.56
        if 1e-8 < dist < eff_range:
            denom = max(dist - 2.0 * cfg.body_radius + 0.08, 0.10)
            n_rad = rel / dist
            if k == 0:
                n_tan = np.array([-n_rad[1], n_rad[0]], dtype=float)
                u_nom += 1.25 * cfg.collision_soft_gain * ((eff_range - dist) / denom) * (n_rad + 0.40 * n_tan)
            else:
                u_nom += cfg.collision_soft_gain * ((eff_range - dist) / denom) * n_rad

    # Smooth short-range local obstacle potential.
    obs_d, obs_q = local_obstacle_measurement(p_i, scene, cfg.follower_obstacle_sensing_radius)
    if obs_d < cfg.obstacle_soft_probe:
        u_nom += (
            cfg.obstacle_soft_gain
            * (cfg.obstacle_soft_probe - obs_d)
            * unit(p_i - obs_q, np.array([1.0, 0.0]))
        )

    return u_nom


def run_episode(
    seed: int = 0,
    constrained: bool = True,
    cfg: Config | None = None,
    scene: Scene | None = None,
    topology: str = "smooth",
    forced_dropout: bool = False,
    dropout_window: Tuple[float, float] = (50.0, 55.0),
) -> Dict:
    cfg = cfg or Config()
    scene = scene or open_retrieval_scene()
    rng = np.random.default_rng(seed)

    leader_route = leader_global_plan(scene, cfg)
    return_route_raw = (
        np.asarray(scene.return_waypoints, dtype=float).copy()
        if (cfg.leader_has_global_map and scene.return_waypoints is not None)
        else leader_route[::-1]
    )
    path_coverage = polyline_sample(leader_route, spacing=0.025)
    path_return = polyline_sample(return_route_raw, spacing=0.025)

    n = scene.starts.shape[0]
    position = scene.starts.copy()
    heading = np.zeros(n, dtype=float)
    heading[0] = math.atan2(
        float(path_coverage[1, 1] - path_coverage[0, 1]),
        float(path_coverage[1, 0] - path_coverage[0, 0]),
    )
    heading[1:] = heading[0]
    velocity = np.zeros_like(position)
    mode = [ACTIVE] + [WAIT] * (n - 1)
    discovery_times: Dict[int, float] = {}
    activation_events = []
    forced_dropout_edge = None
    forced_dropout_seen = False

    history: Dict[str, List] = {key: [] for key in [
        "time", "position", "heading", "velocity", "mode", "reference", "u_nom", "u_star",
        "root_connected", "lgg_connected", "active_count", "formation_free_diameter", "min_los",
        "min_clearance", "qp_feasible", "qp_violation", "leader_phase",
        "observer_position_error", "observer_velocity_error", "min_robot_clearance",
        "collision_violation",
    ]}

    observer_position = np.zeros((n, n, 2), dtype=float)
    observer_velocity = np.zeros((n, n, 2), dtype=float)
    observer_initialized = np.zeros((n, n), dtype=bool)
    steps = int(round(cfg.total_horizon / cfg.dt))
    leader_path_index = 0
    previous_returning = False
    graph_cfg = type("GraphCfg", (), {
        "sensing_range": cfg.sensing_range,
        "los_margin": cfg.los_margin,
    })()
    cached_graph = information_graph(position, scene, graph_cfg)

    for step in range(steps):
        time = step * cfg.dt
        returning = time >= cfg.coverage_horizon
        path = path_return if returning else path_coverage
        if returning and not previous_returning:
            distances_to_return = np.linalg.norm(path_return - position[0][None, :], axis=1)
            # Candidate return attach points must not jump across an occluding wall.
            order = np.argsort(distances_to_return)
            chosen_idx = int(order[0])
            for cand_idx in order[:64]:
                ci = int(cand_idx)
                if distances_to_return[ci] < 0.15 or (
                    segment_clearance(position[0], path_return[ci], scene)
                    >= cfg.body_radius + cfg.obstacle_buffer
                ):
                    chosen_idx = ci
                    break
            leader_path_index = chosen_idx
        previous_returning = returning

        # 1. Synchronous pre-step physical sensing graph and finite-time activation.
        adjacency, clearance, distance = cached_graph
        active_snapshot = [m == ACTIVE for m in mode]
        changed = True
        while changed:
            changed = False
            for i in range(1, n):
                if mode[i] != WAIT:
                    continue
                visible_active = [
                    j for j in range(n)
                    if j != i
                    and active_snapshot[j]
                    and adjacency[i, j]
                    and distance[i, j] <= cfg.sensing_range - cfg.distance_buffer - cfg.lookahead
                    and clearance[i, j] >= cfg.los_margin + cfg.clearance_buffer + cfg.lookahead
                ]
                if visible_active:
                    mode[i] = ACTIVE
                    active_snapshot[i] = True
                    discovery_times[i] = time
                    activation_events.append((time, i, visible_active))
                    changed = True

        # Optional exogenous redundant-edge dropout stress window.
        if forced_dropout and dropout_window[0] <= time < dropout_window[1]:
            if forced_dropout_edge is None:
                active_nodes = [i for i, act_i in enumerate(active_snapshot) if act_i]
                candidates = []
                for i in active_nodes:
                    for j in active_nodes:
                        if j <= i or not adjacency[i, j]:
                            continue
                        trial = adjacency.copy()
                        trial[i, j] = trial[j, i] = False
                        seen = {0}
                        queue = [0]
                        while queue:
                            curr = queue.pop(0)
                            for nxt in np.flatnonzero(trial[curr]):
                                nxt = int(nxt)
                                if nxt in active_nodes and nxt not in seen:
                                    seen.add(nxt)
                                    queue.append(nxt)
                        if all(node in seen for node in active_nodes):
                            candidates.append((i, j, float(distance[i, j])))
                if candidates:
                    candidates.sort(key=lambda item: item[2], reverse=True)
                    forced_dropout_edge = candidates[0][:2]
            if forced_dropout_edge is not None:
                i_drop, j_drop = forced_dropout_edge
                adjacency[i_drop, j_drop] = adjacency[j_drop, i_drop] = False
                forced_dropout_seen = True

        # 2. Local noisy relative measurements and semi-implicit URED observers.
        observed_position = np.full((n, n, 2), np.nan, dtype=float)
        observed_velocity = np.full((n, n, 2), np.nan, dtype=float)
        raw_observed_position = np.full((n, n, 2), np.nan, dtype=float)
        measured_distance = distance.copy()
        measured_clearance = clearance.copy()

        for i in range(n):
            if not active_snapshot[i]:
                observer_initialized[i, :] = False
                continue
            for j in range(n):
                if i == j or not adjacency[i, j]:
                    observer_initialized[i, j] = False
                    continue
                rel_meas = relative_measurement(i, j, position, heading, rng, cfg)
                raw_observed_position[i, j] = position[i] + rel_meas
                if not observer_initialized[i, j]:
                    observer_position[i, j] = rel_meas
                    # Stationary waiting neighbors start at zero world velocity;
                    # active neighbors initialize relative velocity to zero.
                    observer_velocity[i, j] = -velocity[i] if not active_snapshot[j] else np.zeros(2, dtype=float)
                    observer_initialized[i, j] = True
                else:
                    observer_position[i, j], observer_velocity[i, j] = update_relative_observer(
                        observer_position[i, j],
                        observer_velocity[i, j],
                        rel_meas,
                        cfg.dt,
                        cfg,
                    )
                observed_position[i, j] = position[i] + observer_position[i, j]
                observed_velocity[i, j] = velocity[i] + observer_velocity[i, j]
                measured_distance[i, j] = float(np.linalg.norm(observer_position[i, j]))
                measured_clearance[i, j] = float(
                    max(0.0, clearance[i, j] + rng.normal(0.0, cfg.measurement_std))
                )

        # 3. Stateless local topology reconstruction (Smooth vs Hard LGG).
        if topology == "hard":
            controller_weights, lgg_weights = compute_hard_lgg_weights(
                adjacency,
                measured_distance,
                measured_clearance,
                active_snapshot,
                cfg,
                observed_position=observed_position,
                scene=scene,
                observer_origins=position,
            )
        else:
            controller_weights, lgg_weights = compute_lgg_weights(
                adjacency,
                measured_distance,
                measured_clearance,
                active_snapshot,
                cfg,
                observed_position=observed_position,
                scene=scene,
                observer_origins=position,
            )

        # 4. Compute control commands synchronously for Leader (0) and Followers (1..n-1).
        u_nom_all = np.zeros((n, 2), dtype=float)
        u_star_all = np.zeros((n, 2), dtype=float)
        qp_ok_all = np.ones(n, dtype=bool)
        qp_violation_all = np.zeros(n, dtype=float)
        speeds_cmd = np.zeros(n, dtype=float)
        omegas_cmd = np.zeros(n, dtype=float)

        # --- Leader (i = 0): Adaptive Corridor Safety-Tube 2-D Visibility-Widening CBF-QP ---
        v0_path, w0_path, leader_v_path, leader_path_index = leader_velocity(
            position[0], heading[0], path, cfg, leader_path_index, scene=scene
        )
        t0 = np.array([math.cos(heading[0]), math.sin(heading[0])], dtype=float)
        leader_cap = min(cfg.max_speed * 0.72, cfg.leader_speed * 1.12)
        v0_cmd = float(np.clip(v0_path, 0.0, leader_cap))
        w0_cmd = float(w0_path)

        leader_visible_all = [j for j in range(1, n) if adjacency[0, j]]
        active_follower_exists = any(active_snapshot[j] for j in range(1, n))

        if constrained and active_follower_exists and (v0_path > 1e-6 or abs(w0_path) > 1e-6):
            directly_visible_active = [j for j in leader_visible_all if active_snapshot[j]]
            if not directly_visible_active:
                v0_cmd = 0.0
                w0_cmd = 0.0
            else:
                has_obs0 = (
                    scene.occupancy is not None
                    or (scene.obstacles is not None and len(scene.obstacles) > 0)
                )
                sample_sp0 = 0.06 if scene.occupancy is not None else 0.04
                target_idx0 = min(leader_path_index + int(cfg.path_lookahead_points), len(path) - 1)
                if scene.occupancy is not None:
                    while target_idx0 > leader_path_index + 2:
                        if segment_clearance(position[0], path[target_idx0], scene, sample_spacing=0.08) >= cfg.body_radius:
                            break
                        target_idx0 -= 2
                p_ref0 = path[leader_path_index]
                p_aim0 = path[target_idx0]
                if target_idx0 < len(path) - 1:
                    t_path0 = unit(path[target_idx0 + 1] - path[target_idx0], unit(p_aim0 - p_ref0))
                elif target_idx0 > 0:
                    t_path0 = unit(path[target_idx0] - path[target_idx0 - 1])
                else:
                    t_path0 = t0
                n_path_perp0 = np.array([-t_path0[1], t_path0[0]], dtype=float)

                if has_obs0:
                    d_path_pts = points_clearance_and_gradient(np.vstack([p_ref0, p_aim0, position[0]]), scene)[0]
                    d_path_min = float(min(d_path_pts[0], d_path_pts[1]))
                    d_obs_p0 = float(d_path_pts[2])
                    r_tube = min(
                        float(cfg.leader_tube_max_radius),
                        max(
                            0.0,
                            d_path_min
                            - cfg.body_radius
                            - cfg.obstacle_buffer
                            - cfg.lookahead
                            - float(cfg.leader_tube_margin),
                        ),
                    )
                else:
                    d_obs_p0 = float("inf")
                    r_tube = float(cfg.leader_tube_max_radius)

                # Lateral outer-lane aim shift along n_path_perp0 to open corner sightline angle:
                lat_shift = 0.0
                if has_obs0 and r_tube > 1e-3:
                    c_wide0 = float(cfg.coop_widen_trigger_clearance)
                    dc_wide0 = max(float(cfg.coop_widen_transition), 1e-3)
                    for j in directly_visible_active:
                        w_0j = float(np.clip(lgg_weights[0, j], 0.0, 1.0))
                        if w_0j <= cfg.lgg_active_threshold:
                            continue
                        p_j0 = observed_position[0, j]
                        if not np.all(np.isfinite(p_j0)):
                            continue
                        c_soft0, c_min0, grad_0, _, _, _, _ = smooth_segment_geometry(
                            position[0], p_j0, scene, sharpness=cfg.clearance_sharpness, sample_spacing=sample_sp0
                        )
                        d_obs_pj0 = float(points_clearance_and_gradient(p_j0[None, :], scene)[0][0])
                        protr0 = min(d_obs_p0, d_obs_pj0) - c_min0
                        if c_soft0 < c_wide0 and protr0 > 0.03:
                            g0_w = (
                                w_0j
                                * smooth_step((c_wide0 - c_soft0) / dc_wide0)
                                * smooth_step((protr0 - 0.03) / 0.10)
                            )
                            gn0 = float(np.linalg.norm(grad_0))
                            if gn0 > 1e-6:
                                lat_shift += float(cfg.leader_widen_gain) * g0_w * float((grad_0 / gn0) @ n_path_perp0)
                    lat_shift = float(np.clip(lat_shift, -0.85 * r_tube, 0.85 * r_tube))

                p_aim0_wide = p_aim0 + lat_shift * n_path_perp0
                if abs(lat_shift) > 1e-3 and has_obs0:
                    if segment_clearance(position[0], p_aim0_wide, scene, sample_spacing=0.08) < cfg.body_radius:
                        p_aim0_wide = p_aim0

                dist_to_end0 = float(np.linalg.norm(path[-1] - position[0]))
                desired0 = unit(p_aim0_wide - position[0], t_path0)
                err0 = wrap_angle(math.atan2(float(desired0[1]), float(desired0[0])) - heading[0])
                v0_nom = min(leader_cap, cfg.leader_speed + 0.25 * float(np.linalg.norm(p_aim0_wide - position[0])))
                v0_nom *= max(0.0, math.cos(err0))
                if target_idx0 == len(path) - 1:
                    v0_nom = min(v0_nom, 1.5 * dist_to_end0)
                w0_nom = float(np.clip(cfg.heading_gain * err0, -cfg.max_omega, cfg.max_omega))

                q0 = position[0] + cfg.lookahead * t0
                cbfs_0 = build_local_cbf_constraints(
                    0,
                    q0,
                    position[0],
                    directly_visible_active,
                    lgg_weights[0],
                    leader_visible_all,
                    observed_position[0],
                    raw_observed_position[0],
                    observed_velocity[0],
                    scene,
                    cfg,
                    is_leader=True,
                )
                # Corridor safety-tube barrier relative to local nearest path projection p_perp:
                win_s = max(0, leader_path_index - 14)
                win_e = min(len(path), leader_path_index + 40)
                local_seg = path[win_s:win_e]
                p_perp = local_seg[int(np.argmin(np.linalg.norm(local_seg - q0[None, :], axis=1)))]
                e_tube = q0 - p_perp
                d_tube = float(np.linalg.norm(e_tube))
                r_tube_cbf = max(float(cfg.leader_tube_min_radius), r_tube + 0.04)
                if d_tube > 1e-4:
                    n_in_tube = -e_tube / d_tube
                    h_tube = r_tube_cbf - d_tube
                    cbfs_0.append((n_in_tube, float(-cfg.leader_tube_gamma * h_tube), float(cfg.qp_rho_tube)))

                v_min_leader0 = -0.15 * smooth_step((abs(err0) - 0.35) / 0.45)
                v0_cmd, w0_cmd, _, qp_ok_0, qp_viol_0 = solve_offset_unicycle_cbf_qp(
                    v0_nom,
                    w0_nom,
                    heading[0],
                    cbfs_0,
                    cfg,
                    v_min_override=v_min_leader0,
                    v_max_override=leader_cap,
                )
                qp_ok_all[0] = qp_ok_0
                qp_violation_all[0] = qp_viol_0

        v0_vec = v0_cmd * t0
        speeds_cmd[0] = v0_cmd
        omegas_cmd[0] = w0_cmd
        u_nom_all[0] = leader_v_path
        u_star_all[0] = v0_vec

        # --- Followers (i = 1 .. n - 1) ---
        for i in range(1, n):
            if not active_snapshot[i]:
                continue
            visible_i = [j for j in range(n) if j != i and adjacency[i, j]]
            lgg_neighbors_i = [
                j for j in visible_i
                if active_snapshot[j] and controller_weights[i, j] > cfg.lgg_active_threshold
            ]
            if not lgg_neighbors_i and not visible_i:
                continue

            u_nom_i = compute_follower_nominal_transport(
                i,
                position[i],
                velocity[i],
                lgg_neighbors_i,
                controller_weights[i],
                visible_i,
                observed_position[i],
                raw_observed_position[i],
                observed_velocity[i],
                scene,
                cfg,
            )
            u_nom_all[i] = u_nom_i

            ti = np.array([math.cos(heading[i]), math.sin(heading[i])], dtype=float)
            qi = position[i] + cfg.lookahead * ti
            if constrained:
                vi_nom, wi_nom = nominal_to_body_rates(u_nom_i, heading[i], cfg)
                cbfs_i = build_local_cbf_constraints(
                    i,
                    qi,
                    position[i],
                    lgg_neighbors_i,
                    controller_weights[i],
                    visible_i,
                    observed_position[i],
                    raw_observed_position[i],
                    observed_velocity[i],
                    scene,
                    cfg,
                    is_leader=False,
                )
                vi_cmd, wi_cmd, vi_vec, qp_ok_i, qp_viol_i = solve_offset_unicycle_cbf_qp(
                    vi_nom, wi_nom, heading[i], cbfs_i, cfg
                )
            else:
                vi_cmd, wi_cmd, vi_vec = center_to_unicycle(u_nom_i, position[i], heading[i], cfg)
                qp_ok_i, qp_viol_i = True, 0.0

            speeds_cmd[i] = vi_cmd
            omegas_cmd[i] = wi_cmd
            u_star_all[i] = vi_vec
            qp_ok_all[i] = qp_ok_i
            qp_violation_all[i] = qp_viol_i

        # 5. Synchronous exact unicycle integration over sample period dt.
        for i in range(n):
            if i > 0 and not active_snapshot[i]:
                velocity[i] = np.zeros(2, dtype=float)
                continue
            mid_heading = heading[i] + 0.5 * cfg.dt * omegas_cmd[i]
            heading[i] = wrap_angle(heading[i] + cfg.dt * omegas_cmd[i])
            step_dir = np.array([math.cos(mid_heading), math.sin(mid_heading)], dtype=float)
            position[i] = position[i] + cfg.dt * speeds_cmd[i] * step_dir
            velocity[i] = speeds_cmd[i] * np.array(
                [math.cos(heading[i]), math.sin(heading[i])], dtype=float
            )

        # 6. Post-step physical and reconstructed graph metrics (reused next step).
        post_adj, post_clear, post_dist = information_graph(position, scene, graph_cfg)
        cached_graph = (post_adj, post_clear, post_dist)
        active_indices = [i for i in range(n) if mode[i] == ACTIVE]
        active_flags = [m == ACTIVE for m in mode]
        if topology == "hard":
            _, post_lgg_weights = compute_hard_lgg_weights(
                post_adj, post_dist, post_clear, active_flags, cfg
            )
        else:
            _, post_lgg_weights = compute_lgg_weights(
                post_adj, post_dist, post_clear, active_flags, cfg
            )
        lgg_adjacency = post_lgg_weights > cfg.lgg_active_threshold

        root_connected = False
        if active_indices and active_indices[0] == 0:
            seen = {0}
            queue = [0]
            while queue:
                curr = queue.pop(0)
                for nxt in np.flatnonzero(post_adj[curr]):
                    nxt = int(nxt)
                    if nxt in active_indices and nxt not in seen:
                        seen.add(nxt)
                        queue.append(nxt)
            root_connected = len(seen) == len(active_indices)

        lgg_connected = False
        if active_indices and active_indices[0] == 0:
            seen_lgg = {0}
            queue_lgg = [0]
            while queue_lgg:
                curr = queue_lgg.pop(0)
                for nxt in np.flatnonzero(lgg_adjacency[curr]):
                    nxt = int(nxt)
                    if nxt in active_indices and nxt not in seen_lgg:
                        seen_lgg.add(nxt)
                        queue_lgg.append(nxt)
            lgg_connected = len(seen_lgg) == len(active_indices)

        if active_indices:
            diameter = float(np.max(post_dist[np.ix_(active_indices, active_indices)]))
            edge_los = [
                post_clear[i, j]
                for i in active_indices
                for j in active_indices
                if i < j and post_adj[i, j]
            ]
            min_los = float(min(edge_los)) if edge_los else float("inf")
        else:
            diameter, min_los = 0.0, float("inf")

        min_clearance = float(np.min(points_clearance_and_gradient(position, scene)[0]))
        active_robot_clearances = [
            float(np.linalg.norm(position[i] - position[j]) - 2.0 * cfg.body_radius - cfg.collision_buffer)
            for i in active_indices
            for j in active_indices
            if i < j
        ]
        min_robot_clearance = min(active_robot_clearances) if active_robot_clearances else float("inf")
        collision_violation = max(0.0, -min_robot_clearance) if np.isfinite(min_robot_clearance) else 0.0

        observed_pairs = [
            (i, j)
            for i in range(n)
            for j in range(n)
            if i != j and active_flags[i] and active_flags[j] and adjacency[i, j] and observer_initialized[i, j]
        ]
        if observed_pairs:
            pos_errs = [
                float(np.linalg.norm(observer_position[i, j] - (position[j] - position[i])))
                for i, j in observed_pairs
            ]
            vel_errs = [
                float(np.linalg.norm(observer_velocity[i, j] - (velocity[j] - velocity[i])))
                for i, j in observed_pairs
            ]
            observer_position_error = float(np.sqrt(np.mean(np.square(pos_errs))))
            observer_velocity_error = float(np.sqrt(np.mean(np.square(vel_errs))))
        else:
            observer_position_error = 0.0
            observer_velocity_error = 0.0

        history["time"].append(time)
        history["position"].append(position.copy())
        history["heading"].append(heading.copy())
        history["velocity"].append(velocity.copy())
        history["mode"].append(mode.copy())
        history["reference"].append(position.copy())
        history["u_nom"].append(u_nom_all.copy())
        history["u_star"].append(u_star_all.copy())
        history["root_connected"].append(root_connected)
        history["lgg_connected"].append(lgg_connected)
        history["active_count"].append(len(active_indices))
        history["formation_free_diameter"].append(diameter)
        history["min_los"].append(min_los)
        history["min_clearance"].append(min_clearance)
        history["qp_feasible"].append(bool(np.all(qp_ok_all[1:])))
        history["qp_violation"].append(float(np.max(qp_violation_all[1:])))
        history["leader_phase"].append(returning)
        history["observer_position_error"].append(observer_position_error)
        history["observer_velocity_error"].append(observer_velocity_error)
        history["min_robot_clearance"].append(min_robot_clearance)
        history["collision_violation"].append(collision_violation)

    for key in history:
        history[key] = np.asarray(history[key])

    return {
        "scene": scene,
        "scene_name": scene.name,
        "seed": seed,
        "constrained": constrained,
        "all_discovered": len(discovery_times) == n - 1,
        "discovered_count": len(discovery_times),
        "discovery_time_max": max(discovery_times.values()) if discovery_times else None,
        "return_root_pct": float(100.0 * np.mean(history["root_connected"][history["leader_phase"]]))
        if np.any(history["leader_phase"]) else 0.0,
        "return_lgg_pct": float(100.0 * np.mean(history["lgg_connected"][history["leader_phase"]]))
        if np.any(history["leader_phase"]) else 0.0,
        "mean_active_count": float(np.mean(history["active_count"])),
        "min_los": float(np.min(history["min_los"])),
        "min_clearance": float(np.min(history["min_clearance"])),
        "max_graph_diameter": float(np.max(history["formation_free_diameter"])),
        "qp_feasible_pct": float(100.0 * np.mean(history["qp_feasible"])),
        "max_qp_violation": float(np.max(history["qp_violation"])),
        "observer_position_rmse": float(np.max(history["observer_position_error"])),
        "observer_velocity_rmse": float(np.max(history["observer_velocity_error"])),
        "observer_velocity_mean_rmse": float(np.mean(history["observer_velocity_error"])),
        "min_robot_clearance": float(np.min(history["min_robot_clearance"])),
        "max_collision_violation": float(np.max(history["collision_violation"])),
        "final_recovery_max_dist": float(
            np.max(np.linalg.norm(history["position"][-1, 1:] - history["position"][-1, 0], axis=1))
        ),
        "leader_return_dist_to_start": float(
            np.linalg.norm(history["position"][-1, 0] - scene.starts[0])
        ),
        "history": history,
        "activation_events": activation_events,
        "forced_dropout_edge": forced_dropout_edge,
        "forced_dropout_seen": forced_dropout_seen,
    }


def run_suite(output_csv: str, seeds: Iterable[int] = range(3)) -> None:
    os.makedirs(os.path.dirname(output_csv), exist_ok=True)
    rows = []
    for constrained in (False, True):
        for seed in seeds:
            result = run_episode(seed=int(seed), constrained=constrained)
            rows.append({
                "scene": result["scene_name"],
                "seed": result["seed"],
                "constrained": result["constrained"],
                "all_discovered": result["all_discovered"],
                "discovered_count": result["discovered_count"],
                "discovery_time_max": result["discovery_time_max"],
                "return_root_pct": result["return_root_pct"],
                "mean_active_count": result["mean_active_count"],
                "min_los": result["min_los"],
                "return_lgg_pct": result["return_lgg_pct"],
                "min_clearance": result["min_clearance"],
                "max_graph_diameter": result["max_graph_diameter"],
                "qp_feasible_pct": result["qp_feasible_pct"],
                "max_qp_violation": result["max_qp_violation"],
            })
    with open(output_csv, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    target = os.path.join(
        os.path.dirname(os.path.dirname(__file__)),
        "results",
        "connectivity_retrieval_metrics.csv",
    )
    run_suite(target)
    print(target)
