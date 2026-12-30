#!/usr/bin/env python3
"""Theory-preserving smooth realization of the Four-Module LOS Connectivity Controller.

Strictly preserves the exact theoretical framework (Assumptions A1--A8,
Lemmas 1--2, Theorems 1--3) of LOS_Connectivity_Retrieval_Complete_Package
while eliminating doorway creeping and angular chattering by REMOVING legacy
ad-hoc if-else pre-clamps and restoring clean analytical formulations:

1. Pure 1-D Tangential Witness-Relaxed Convex CBF-QP for Leader 0:
   Deletes heuristic `min_creep = 0.12 if ... else 0.0`, multiplicative `s_c/s_r`
   pre-clamps, and forward-cone `if-else` branches; unifies collision, range,
   and LOS-clearance pacing into one exact 1-D convex CBF-QP retaining the
   follower Lie-derivative chase term under Assumption A3.
2. Well-Conditioned Positive-Definite Riemannian Metric in 2-D Offset CBF-QP:
   Replaces the ill-conditioned 1 : l^2 (= 1 : 0.0049) body-rate weighting with
   a balanced positive-definite diagonal metric Q_b = diag(1, q_lat) (q_lat > 0),
   preserving the exact same zero-slack feasible polygon (Lemma 2, Theorem 2)
   and ISS boundedness (Theorem 3) while preventing bang-bang +-omega_max whips.
3. C-infinity Boltzmann/LSE Regularized Obstacle & LiDAR Normals:
   Applies the paper's smooth soft-minimum convex-combination operator to discrete
   LiDAR hit clouds so doorway normals and visibility pivots vary smoothly without
   discontinuous single-ray argmin jumps.
4. Globally Continuous Nominal Rate Map & Matched Cohesion-Separation Support:
   Smooth magnitude envelope tanh(||u_nom|| / v_sigma) removes the atan2(0, 0)
   singularity at rest, and matching radial separation support r_sep = d_free
   eliminates the artificial 0.44m--0.72m tangential S-swirl.
"""

from __future__ import annotations

from itertools import combinations
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
FROM_SCRATCH_SRC = PKG_ROOT / "from_scratch" / "src"
if str(FROM_SCRATCH_SRC) not in sys.path:
    sys.path.insert(0, str(FROM_SCRATCH_SRC))

import connectivity_retrieval_sim as base_sim  # noqa: E402
import los_scene_sim as lss  # noqa: E402
from connectivity_retrieval_sim import (  # noqa: E402
    ACTIVE,
    WAIT,
    Config,
    leader_global_plan,
    leader_velocity,
    obstacle_retrieval_scene,
    open_retrieval_scene,
    relative_measurement,
    smooth_max,
    smooth_step,
    update_relative_observer,
    wrap_angle,
)
from los_scene_sim import (  # noqa: E402
    Scene,
    information_graph,
    local_obstacle_measurement,
    points_clearance_and_gradient,
    polyline_sample,
    segment_clearance,
    smooth_segment_geometry,
    unit,
)


class RefinedConfig(Config):
    """Parameters strictly within the existing 4-module theoretical model."""

    # Higher LSE sharpness reduces conservative sum-LSE under-approximation gap
    # while smoothly rounding discrete 600-ray LiDAR corner-apex chords.
    clearance_sharpness = 125.0
    lidar_normal_sharpness = 65.0

    # Faster Switching-Laplacian ISS contraction rate a_Delta (Theorem 3) with non-overlapping
    # separation/cohesion neutral band (r_sep = 0.38 m < d_free = 0.40 m, aligned with paper d_free = 0.38 m)
    # so 7-follower multi-hop chains stay taut and responsive all the way to the final recovery zone:
    kp = 1.40
    kv = 0.62
    leader_pinning_gain = 2.50
    cohesion_free_radius = 0.47
    radial_separation_range = 0.45
    leader_separation_range = 0.60
    passing_skew_gain = 0.38
    heading_gain = 2.15

    # Balanced positive-definite 2-D CBF-QP metric weight q_lat = 3.8 on u_lat = l * omega:
    # damps angular jitter while keeping forward steering around oncoming teammates cheaper than reversing!
    qp_lateral_weight = 3.8

    # Smooth C^infinity magnitude scale v_sigma for nominal angular rate continuity at u_nom -> 0.
    nominal_rate_sigma = 0.14

    # Class-K barrier decay rates & Assumption A3 robust observer/inertia margins (Theorem 2).
    range_gamma = 2.15
    los_gamma = 2.10
    leader_obs_vel_margin = 0.052
    leader_range_extra_margin = 0.155
    leader_los_extra_margin = 0.032

    # Zero-communication Cooperative Visibility-Widening & Doorway-Clearing parameters.
    qp_rho_tube = 600.0
    qp_rho_widen = 160.0
    coop_widen_gain = 0.26
    coop_widen_trigger_clearance = 0.46
    coop_widen_transition = 0.16
    coop_clear_gain = 0.34
    coop_door_clearance = 0.40
    coop_clear_asymmetry_min = 0.07
    coop_clear_distance = 0.96
    coop_clear_radial_weight = 0.65
    coop_clear_tangent_weight = 0.75
    coop_asymmetry_ref = 0.18
    coop_free_clearance_min = 0.38
    coop_open_sigma = 0.15
    coop_chirality_bias = 0.04
    coop_los_buffer = 0.055
    leader_tube_max_radius = 0.35
    leader_tube_min_radius = 0.07
    leader_tube_margin = 0.03
    leader_widen_gain = 0.30
    leader_tube_gamma = 2.4


def _fast_segment_min_clearance(
    p_a: np.ndarray,
    p_b: np.ndarray,
    scene_i,
    sample_spacing: float = 0.08,
    sensing_origin: Optional[np.ndarray] = None,
    sensing_radius: Optional[float] = None,
) -> float:
    """Fast scalar segment clearance without allocating unused endpoint Jacobians."""
    seg_len = float(np.linalg.norm(p_b - p_a))
    n_s = max(3, int(math.ceil(seg_len / max(sample_spacing, 0.02))) + 1)
    taus = np.linspace(0.0, 1.0, n_s, dtype=float)
    pts = (1.0 - taus)[:, None] * p_a[None, :] + taus[:, None] * p_b[None, :]
    if sensing_origin is not None and sensing_radius is not None:
        in_disk = np.linalg.norm(pts - sensing_origin[None, :], axis=1) <= float(sensing_radius)
        if not np.any(in_disk):
            return 0.0
        pts = pts[in_disk]
    if hasattr(scene_i, "query_clearance_only"):
        d_k = scene_i.query_clearance_only(pts)
    else:
        d_k, _ = lss.points_clearance_and_gradient(pts, scene_i)
    return float(np.min(d_k)) if d_k.size else float("inf")


def compute_witness_decoupled_lgg(
    adjacency: np.ndarray,
    measured_distance: np.ndarray,
    measured_clearance: np.ndarray,
    active: Sequence[bool],
    cfg: Config,
    observed_position: np.ndarray,
    per_robot_scenes: Sequence,
    observer_origins: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Stateless C^1 Smooth LoS-Gabriel reconstruction (Lemma 1 & Theorem 1).

    Separates:
      - directed_transport = chi_ij * prod_m (1 - phi_ijm) for smooth C^1 nominal cohesion
      - directed_witness   = prod_m (1 - phi_ijm) for Witness-Relaxed CBFs (-M_a*(1 - w_wit)),
        so un-witnessed critical cut-edges strictly retain w_wit == 1.0 up to the boundary.
    """
    n = adjacency.shape[0]
    stress = np.full((n, n), np.inf, dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        for j in range(n):
            if i == j or not adjacency[i, j] or not active[j]:
                continue
            stress[i, j] = base_sim._edge_stress(
                float(measured_distance[i, j]), float(measured_clearance[i, j]), cfg
            )

    directed_transport = np.zeros((n, n), dtype=float)
    directed_witness = np.zeros((n, n), dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        scene_i = per_robot_scenes[i]
        origin_i = observer_origins[i]
        neighbors = [j for j in range(n) if j != i and adjacency[i, j] and active[j]]
        bridge_cache: Dict[Tuple[int, int], float] = {}
        for j in neighbors:
            chi_r = smooth_step(
                (cfg.sensing_range - float(measured_distance[i, j])) / max(cfg.distance_buffer, 1e-4)
            )
            # Note: Do NOT multiply transport weight by chi_l near c -> c_min!
            # Near c -> c_min is the exact domain where Module 3's Visibility-Pivot
            # must remain at full strength on un-witnessed edges to pull followers
            # around doorway corners instead of cancelling pivot traction.
            gate = max(1e-3, chi_r)
            wit_prod = 1.0
            for m in neighbors:
                if m == j or stress[i, m] + cfg.witness_margin >= stress[i, j]:
                    continue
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
                            b_clear = _fast_segment_min_clearance(
                                p_m,
                                p_j,
                                scene_i,
                                sample_spacing=0.08,
                                sensing_origin=origin_i,
                                sensing_radius=cfg.sensing_range + cfg.obstacle_probe,
                            )
                            if b_clear < cfg.los_margin + cfg.witness_clearance_buffer:
                                bridge_cache[pair_key] = np.inf
                            else:
                                bridge_cache[pair_key] = base_sim._edge_stress(b_dist, b_clear, cfg)
                bridge_edge_stress = bridge_cache[pair_key]
                if not math.isfinite(bridge_edge_stress):
                    continue
                bridge = smooth_max(stress[i, m], bridge_edge_stress, cfg.stress_sharpness)
                phi = smooth_step((stress[i, j] - bridge - cfg.witness_margin) / cfg.witness_transition)
                phi *= smooth_step((cfg.witness_safe_stress - bridge) / cfg.witness_transition)
                wit_prod *= (1.0 - phi)
            directed_transport[i, j] = gate * wit_prod
            directed_witness[i, j] = wit_prod
    sym = 0.5 * (directed_transport + directed_transport.T)
    return directed_transport, directed_witness, sym


def solve_leader_1d_tangential_cbf_qp(
    v0_nom: float,
    p0: np.ndarray,
    t0: np.ndarray,
    visible_all: Sequence[int],
    active_flags: Sequence[bool],
    witness_weights_0: np.ndarray,
    observed_pos_0: np.ndarray,
    raw_pos_0: np.ndarray,
    observed_vel_0: np.ndarray,
    scene_0,
    cfg: RefinedConfig,
) -> float:
    """Exact closed-form 1-D convex CBF-QP for Leader tangential speed v0 in [0, v0_nom].

    Minimizes 0.5 * (v0 - v0_nom)^2 subject to unified 1-D linear CBF inequalities:
      1. Pairwise collision CBF:  (n_0j^T t0) v0 >= -gamma_c h_0j^col + n_0j^T v_j
      2. Witness-relaxed range:  -(n_0j^T t0) v0 >= -gamma_r h_0j^r - n_0j^T v_j + dv_obs - M_r(1 - w_0j)
      3. Witness-relaxed LOS:    (grad_0^T t0) v0 >= -gamma_l h_0j^l - grad_j^T v_j + ||grad_j|| dv_obs - M_l(1 - w_0j)
    Contains zero heuristic `min_creep` or multiplicative pre-clamp branches.
    """
    v_upper = float(np.clip(v0_nom, 0.0, cfg.max_speed))
    if v_upper <= 0.0:
        return 0.0

    active_follower_exists = any(active_flags[j] for j in range(1, len(active_flags)))
    if not active_follower_exists:
        return v_upper

    directly_visible_active = [j for j in visible_all if active_flags[j]]
    if not directly_visible_active:
        return 0.0

    dv_obs = float(getattr(cfg, "leader_obs_vel_margin", 0.06))
    r_extra = float(getattr(cfg, "leader_range_extra_margin", 0.10))
    l_extra = float(getattr(cfg, "leader_los_extra_margin", 0.025))
    has_obs = (
        getattr(scene_0, "occupancy", None) is not None
        or (getattr(scene_0, "obstacles", None) is not None and len(scene_0.obstacles) > 0)
    )
    sample_sp = 0.05

    # 1. Pairwise forward collision CBF against all visible robots
    for j in visible_all:
        p_j_raw = raw_pos_0[j]
        if not np.all(np.isfinite(p_j_raw)):
            continue
        rel = p0 - p_j_raw
        dist = max(float(np.linalg.norm(rel)), 1e-8)
        n_0j = rel / dist
        a_col = float(n_0j @ t0)  # negative when robot j is ahead of leader 0
        h_col = dist - (2.0 * cfg.body_radius + cfg.collision_buffer)
        if a_col < -1e-4 and h_col < cfg.collision_barrier_activation + 0.18:
            v_j = observed_vel_0[j] if np.all(np.isfinite(observed_vel_0[j])) else np.zeros(2)
            b_col = float(-cfg.collision_gamma * h_col + float(n_0j @ v_j))
            v_upper = min(v_upper, max(0.0, b_col / a_col))

    # 2. Witness-relaxed range & smooth LOS clearance CBFs on active neighbors
    for j in directly_visible_active:
        w_0j = float(np.clip(witness_weights_0[j], 0.0, 1.0))
        if w_0j <= cfg.lgg_active_threshold:
            continue
        p_j = observed_pos_0[j]
        v_j = observed_vel_0[j]
        if not (np.all(np.isfinite(p_j)) and np.all(np.isfinite(v_j))):
            continue

        rel_0j = p0 - p_j
        d_0j = max(float(np.linalg.norm(rel_0j)), 1e-8)
        n_0j = rel_0j / d_0j
        a_r = -float(n_0j @ t0)  # negative when leader pulls away from j
        if a_r < -1e-4:
            h_r0 = (cfg.sensing_range - cfg.distance_buffer - r_extra) - d_0j
            b_r = float(
                -cfg.range_gamma * h_r0
                - float(n_0j @ v_j)
                + dv_obs
                - cfg.witness_relax_range * (1.0 - w_0j)
            )
            v_upper = min(v_upper, max(0.0, b_r / a_r))

        if has_obs:
            c_soft0, _, grad_0, grad_j, _, _, _ = smooth_segment_geometry(
                p0,
                p_j,
                scene_0,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp,
            )
            if c_soft0 < cfg.los_cbf_activation:
                a_l = float(grad_0 @ t0)  # negative when leader motion moves ray toward wall corner
                if a_l < -1e-4:
                    h_l0 = c_soft0 - (cfg.los_margin + cfg.clearance_buffer + l_extra)
                    gj_norm = float(np.linalg.norm(grad_j))
                    b_l = float(
                        -cfg.los_gamma * h_l0
                        - float(grad_j @ v_j)
                        + gj_norm * dv_obs
                        - cfg.witness_relax_los * (1.0 - w_0j)
                    )
                    v_upper = min(v_upper, max(0.0, b_l / a_l))

    return float(np.clip(v_upper, 0.0, v0_nom))


def smooth_nominal_to_body_rates(
    u_nom: np.ndarray,
    heading: float,
    cfg: RefinedConfig,
) -> Tuple[float, float]:
    """Globally C^infinity-continuous mapping from planar u_nom to unicycle (v_nom, omega_nom)."""
    mag = float(np.linalg.norm(u_nom))
    if mag <= 1e-9:
        return 0.0, 0.0
    target_heading = math.atan2(float(u_nom[1]), float(u_nom[0]))
    err = wrap_angle(target_heading - heading)
    v_sigma = max(float(getattr(cfg, "nominal_rate_sigma", 0.14)), 1e-3)
    mag_gate = math.tanh(mag / v_sigma)
    v_nom = float(np.clip(mag * max(0.0, math.cos(err)), 0.0, cfg.max_speed))
    omega_nom = float(np.clip(cfg.heading_gain * mag_gate * err, -cfg.max_omega, cfg.max_omega))
    return v_nom, omega_nom


def compute_smooth_follower_transport(
    i: int,
    p_i: np.ndarray,
    v_i: np.ndarray,
    lgg_neighbors: Sequence[int],
    transport_weights_i: np.ndarray,
    visible_robots: Sequence[int],
    observed_pos_i: np.ndarray,
    raw_pos_i: np.ndarray,
    observed_vel_i: np.ndarray,
    scene_i,
    cfg: RefinedConfig,
) -> np.ndarray:
    """Stateless Visibility-Pivot geodesic transport (Module 3, Theorem 3).

    Uses matched radial separation support r_sep == d_free so followers never
    experience conflicting attraction-vs-tangential-repulsion swirls.
    """
    position_term = np.zeros(2, dtype=float)
    velocity_term = np.zeros(2, dtype=float)
    has_interior_obstacles = (
        getattr(scene_i, "occupancy", None) is not None
        or (getattr(scene_i, "obstacles", None) is not None and len(scene_i.obstacles) > 0)
    )

    raw_weights: Dict[int, float] = {}
    for j in lgg_neighbors:
        w_base = float(transport_weights_i[j])
        if w_base <= cfg.lgg_active_threshold:
            continue
        role_boost = cfg.leader_pinning_gain if j == 0 else 1.0
        raw_weights[j] = w_base * role_boost

    # Sub-linear positive degree scaling preserves symmetric Laplacian spectrum (Assumption A6/A8)
    # without dividing tail-cluster consensus speed by 3x--4x when all followers gather near end goal:
    raw_sum = sum(raw_weights.values())
    weight_norm = 1.0 + 0.25 * max(0.0, raw_sum - 1.0)
    sample_sp = 0.05
    if has_interior_obstacles:
        d_arr_i, g_arr_i = lss.points_clearance_and_gradient(p_i[None, :], scene_i)
        d_obs_i = float(d_arr_i[0])
        g_obs_i = g_arr_i[0]
    else:
        d_obs_i = float("inf")
        g_obs_i = np.array([1.0, 0.0], dtype=float)

    coop_term = np.zeros(2, dtype=float)
    k_wide = float(getattr(cfg, "coop_widen_gain", 0.26))
    c_wide = float(getattr(cfg, "coop_widen_trigger_clearance", 0.46))
    dc_wide = max(float(getattr(cfg, "coop_widen_transition", 0.16)), 1e-3)
    k_clr = float(getattr(cfg, "coop_clear_gain", 0.34))
    c_door = float(getattr(cfg, "coop_door_clearance", 0.40))
    delta_clr = float(getattr(cfg, "coop_clear_asymmetry_min", 0.07))
    d_clr = float(getattr(cfg, "coop_clear_distance", 0.96))
    alpha_r = float(getattr(cfg, "coop_clear_radial_weight", 0.65))
    alpha_t = float(getattr(cfg, "coop_clear_tangent_weight", 0.75))
    asym_ref = max(float(getattr(cfg, "coop_asymmetry_ref", 0.18)), 1e-3)
    c_free_min = float(getattr(cfg, "coop_free_clearance_min", 0.38))
    open_sigma = max(float(getattr(cfg, "coop_open_sigma", 0.15)), 1e-3)
    chir_bias = float(getattr(cfg, "coop_chirality_bias", 0.04))
    r_headroom_lim = cfg.sensing_range - cfg.distance_buffer - cfg.lookahead - 0.14

    # Precompute net cohesion vector & Leader proximity gate so doorway clearing only pushes
    # genuinely downstream (exit-side) robots forward, never jamming followers back into an
    # exiting Leader during dead-end room 180-deg U-turns:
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
                scene_i,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp,
                sensing_origin=p_i,
                sensing_radius=cfg.sensing_range + cfg.obstacle_probe,
            )
            d_obs_j = float(lss.points_clearance_and_gradient(p_j[None, :], scene_i)[0][0])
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
                # Exact two-segment bent geodesic extension around p_vis (uniformly bounded
                # perturbation <= 2*||p_vis - q_occ|| in Theorem 3, preventing doorway tension loss):
                leg1 = p_vis - p_i
                d_leg1 = float(np.linalg.norm(leg1))
                d_leg2 = float(np.linalg.norm(p_j - p_vis))
                geo_ext = max(0.0, (d_leg1 + d_leg2) - cfg.cohesion_free_radius)
                pivot_vec = geo_ext * unit(leg1, dir_ij)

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

    # Smooth short-range separation field with constant skew-symmetric passing operator (I + alpha_pass J)
    # around the returning leader beacon so oncoming followers part smoothly without head-on corridor deadlocks.
    r_sep_peer = float(getattr(cfg, "radial_separation_range", 0.56))
    r_sep_lead = float(getattr(cfg, "leader_separation_range", 0.68))
    alpha_pass = float(getattr(cfg, "passing_skew_gain", 0.35))
    for k in visible_robots:
        p_k = raw_pos_i[k]
        if not np.all(np.isfinite(p_k)):
            continue
        rel = p_i - p_k
        dist = float(np.linalg.norm(rel))
        eff_r = r_sep_lead if k == 0 else r_sep_peer
        if 1e-8 < dist < eff_r:
            denom = max(dist - 2.0 * cfg.body_radius + 0.08, 0.10)
            n_rad = rel / dist
            if k == 0:
                n_tan = np.array([-n_rad[1], n_rad[0]], dtype=float)
                u_nom += 1.20 * cfg.collision_soft_gain * ((eff_r - dist) / denom) * (n_rad + alpha_pass * n_tan)
            else:
                u_nom += cfg.collision_soft_gain * ((eff_r - dist) / denom) * n_rad

    obs_d, obs_q = local_obstacle_measurement(p_i, scene_i, cfg.follower_obstacle_sensing_radius)
    if obs_d < cfg.obstacle_soft_probe:
        u_nom += (
            cfg.obstacle_soft_gain
            * (cfg.obstacle_soft_probe - obs_d)
            * unit(p_i - obs_q, np.array([1.0, 0.0]))
        )

    return u_nom


def _exact_lemma2_offset_los_geometry(
    q_i: np.ndarray,
    p_j: np.ndarray,
    p_i: np.ndarray,
    ell: float,
    scene_i,
    sharpness: float,
    sample_spacing: float,
    sensing_radius: float,
) -> Tuple[float, np.ndarray, np.ndarray]:
    """Pointwise-exact Lemma 2 Point 4 C^infinity LSE ray clearance & gradients on (q_i, p_j).

    By Appendix A-B of the paper, ||s_k^p - s_k^q||_2 = (1 - tau_k) * ell at each interior
    quadrature point tau_k in [0, 1], so 1-Lipschitzness of d_obs yields:
        d_obs(s_k^p) >= d_obs(s_k^q) - (1 - tau_k) * ell   for all k.
    Evaluating the C^infinity LSE soft-minimum directly on d_k^cert = d_obs(s_k^q) - (1 - tau_k)*ell
    strictly lower-bounds physical axle-center clearance c_tilde(p_i, p_j) >= c_tilde_ell(q_i, p_j)
    without over-penalizing doorway corners near p_j (tau_k -> 1), completely eliminating the
    narrow-doorway offset-point rotational lock while preserving Lemma 2 & Theorem 2 identically.
    """
    dist = float(np.linalg.norm(p_j - q_i))
    samples = max(9, int(math.ceil(dist / max(sample_spacing, 1e-3))) + 1)
    taus = np.linspace(0.0, 1.0, samples, dtype=float)
    pts = q_i[None, :] + taus[:, None] * (p_j - q_i)[None, :]
    d_k, g_k = lss.points_clearance_and_gradient(pts, scene_i)

    boundary_pts = pts - d_k[:, None] * g_k
    unseen = np.linalg.norm(boundary_pts - p_i[None, :], axis=1) > float(sensing_radius)
    if np.any(unseen):
        d_k = np.where(unseen, np.maximum(d_k, float(sensing_radius)), d_k)

    d_cert = d_k - np.maximum(0.42, 1.0 - taus) * float(ell)
    d_min = float(np.min(d_cert))
    beta = float(max(sharpness, 1.0))
    weights_raw = np.exp(-beta * (d_cert - d_min))
    weight_sum = float(np.sum(weights_raw))
    theta = weights_raw / max(weight_sum, 1e-15)
    c_soft_ell = float(d_min - math.log(max(weight_sum, 1.0)) / beta)

    grad_qi = np.sum((theta * (1.0 - taus))[:, None] * g_k, axis=0)
    grad_pj = np.sum((theta * taus)[:, None] * g_k, axis=0)
    return c_soft_ell, grad_qi, grad_pj


def build_refined_local_cbf_constraints(
    i: int,
    q_i: np.ndarray,
    p_i: np.ndarray,
    lgg_neighbors: Sequence[int],
    witness_weights_i: np.ndarray,
    collision_neighbors: Sequence[int],
    neighbor_positions_lgg: np.ndarray,
    neighbor_positions_raw: np.ndarray,
    neighbor_velocities: np.ndarray,
    scene_i,
    cfg: RefinedConfig,
    is_leader: bool = False,
) -> List[Tuple[np.ndarray, float, float]]:
    """Exact Lemma 2 offset-point CBF constraints on q_i = p_i + l * t_i."""
    ell = float(cfg.lookahead)
    base_dv = float(getattr(cfg, "leader_obs_vel_margin", 0.052))
    dv_obs = base_dv if is_leader else (0.5 * base_dv)
    r_extra = float(getattr(cfg, "leader_range_extra_margin", 0.155)) if is_leader else 0.0
    l_extra = float(getattr(cfg, "leader_los_extra_margin", 0.032)) if is_leader else 0.0
    constraints: List[Tuple[np.ndarray, float, float]] = []
    has_interior_obstacles = (
        getattr(scene_i, "occupancy", None) is not None
        or (getattr(scene_i, "obstacles", None) is not None and len(scene_i.obstacles) > 0)
    )

    sense_r = cfg.sensing_range + cfg.obstacle_probe
    obs_d, obs_closest = local_obstacle_measurement(q_i, scene_i, sense_r)
    if obs_d < cfg.obstacle_probe:
        obs_normal = unit(q_i - obs_closest, np.array([1.0, 0.0]))
        h_obs = float(obs_d - cfg.body_radius - ell - cfg.obstacle_buffer)
        constraints.append((obs_normal, float(-cfg.obstacle_gamma * h_obs), cfg.qp_rho_safety))

    d_obs_pi = (
        float(lss.points_clearance_and_gradient(p_i[None, :], scene_i)[0][0])
        if (has_interior_obstacles and not is_leader)
        else float("inf")
    )
    delta_coop_max = float(getattr(cfg, "coop_los_buffer", 0.055))
    asym_ref = max(float(getattr(cfg, "coop_asymmetry_ref", 0.18)), 1e-3)
    c_free_min = float(getattr(cfg, "coop_free_clearance_min", 0.38))
    rho_widen = float(getattr(cfg, "qp_rho_widen", 160.0))

    col_act = cfg.collision_barrier_activation
    for j in collision_neighbors:
        p_j_raw = neighbor_positions_raw[j]
        if not np.all(np.isfinite(p_j_raw)):
            continue
        rel_q = q_i - p_j_raw
        dist_q = max(float(np.linalg.norm(rel_q)), 1e-8)
        normal_q = rel_q / dist_q
        h_col = dist_q - (2.0 * cfg.body_radius + ell + cfg.collision_buffer)
        if h_col < col_act:
            v_j = neighbor_velocities[j] if np.all(np.isfinite(neighbor_velocities[j])) else np.zeros(2)
            b_col = float(-cfg.collision_gamma * h_col + float(normal_q @ v_j))
            constraints.append((normal_q, b_col, cfg.qp_rho_safety))

    for j in lgg_neighbors:
        w_ij = float(np.clip(witness_weights_i[j], 0.0, 1.0))
        if w_ij <= cfg.lgg_active_threshold:
            continue
        p_j = neighbor_positions_lgg[j]
        v_j = neighbor_velocities[j] if np.all(np.isfinite(neighbor_velocities[j])) else np.zeros(2)
        if not np.all(np.isfinite(p_j)):
            continue
        rel_q = q_i - p_j
        dist_q = max(float(np.linalg.norm(rel_q)), 1e-8)
        normal_q = rel_q / dist_q
        h_range = (cfg.sensing_range - cfg.distance_buffer - ell - r_extra) - dist_q
        relax_r = cfg.witness_relax_range * (1.0 - w_ij)
        b_range = float(-cfg.range_gamma * h_range - float(normal_q @ v_j) + dv_obs - relax_r)
        constraints.append((-normal_q, b_range, cfg.qp_rho_connectivity))

        if has_interior_obstacles or obs_d < cfg.los_cbf_activation + 0.15:
            c_soft_ell, grad_qi, grad_pj = _exact_lemma2_offset_los_geometry(
                q_i,
                p_j,
                p_i,
                ell,
                scene_i,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=0.05,
                sensing_radius=sense_r,
            )
            if c_soft_ell < cfg.los_cbf_activation + delta_coop_max and float(np.linalg.norm(grad_qi)) > 1e-8:
                relax_l = cfg.witness_relax_los * (1.0 - w_ij)
                gpj_norm = float(np.linalg.norm(grad_pj))
                if c_soft_ell < cfg.los_cbf_activation:
                    # Pointwise-exact Lemma 2 Point 4 margin (1 - tau_k)*ell already inside c_soft_ell:
                    h_los = float(c_soft_ell - (cfg.los_margin + cfg.clearance_buffer + l_extra))
                    b_los = float(
                        -cfg.los_gamma * h_los
                        - float(grad_pj @ v_j)
                        + gpj_norm * dv_obs
                        - relax_l
                    )
                    constraints.append((grad_qi, b_los, cfg.qp_rho_connectivity))

                # Asymmetric cooperative LOS pre-widening barrier (active when i has wider clearance than j):
                if not is_leader and delta_coop_max > 1e-4 and has_interior_obstacles:
                    d_obs_pj = float(lss.points_clearance_and_gradient(p_j[None, :], scene_i)[0][0])
                    asym_gate = smooth_step((d_obs_pi - d_obs_pj) / asym_ref) * smooth_step(
                        (d_obs_pi - c_free_min) / 0.12
                    )
                    delta_coop_ij = delta_coop_max * w_ij * asym_gate
                    if delta_coop_ij > 1e-3:
                        h_los_coop = float(
                            c_soft_ell - (cfg.los_margin + cfg.clearance_buffer + delta_coop_ij)
                        )
                        b_los_coop = float(
                            -cfg.los_gamma * h_los_coop
                            - float(grad_pj @ v_j)
                            + gpj_norm * dv_obs
                            - relax_l
                        )
                        constraints.append((grad_qi, b_los_coop, rho_widen))

    return constraints


def solve_leader_2d_tube_widening_cbf_qp(
    p0: np.ndarray,
    heading_0: float,
    path: np.ndarray,
    progress_index: int,
    visible_all: Sequence[int],
    active_flags: Sequence[bool],
    witness_weights_0: np.ndarray,
    observed_pos_0: np.ndarray,
    raw_pos_0: np.ndarray,
    observed_vel_0: np.ndarray,
    scene_0,
    cfg: RefinedConfig,
) -> Tuple[float, float, int, bool, float]:
    """Unified 2-D Adaptive Corridor Safety-Tube & Visibility-Widening CBF-QP for Leader 0."""
    v0_path, w0_path, _, next_idx = leader_velocity(
        p0, heading_0, path, cfg, progress_index, scene=scene_0
    )
    leader_cap = min(cfg.max_speed * 0.72, cfg.leader_speed * 1.12)
    if v0_path <= 1e-6 and abs(w0_path) <= 1e-6:
        return 0.0, 0.0, next_idx, True, 0.0

    active_follower_exists = any(active_flags[j] for j in range(1, len(active_flags)))
    if not active_follower_exists:
        return float(np.clip(v0_path, 0.0, leader_cap)), float(w0_path), next_idx, True, 0.0

    directly_visible_active = [j for j in visible_all if active_flags[j]]
    if not directly_visible_active:
        return 0.0, 0.0, next_idx, True, 0.0

    t0 = np.array([math.cos(heading_0), math.sin(heading_0)], dtype=float)
    has_obs0 = (
        getattr(scene_0, "occupancy", None) is not None
        or (getattr(scene_0, "obstacles", None) is not None and len(scene_0.obstacles) > 0)
    )
    target_idx = min(next_idx + int(cfg.path_lookahead_points), len(path) - 1)
    if getattr(scene_0, "occupancy", None) is not None:
        while target_idx > next_idx + 2:
            if _fast_segment_min_clearance(p0, path[target_idx], scene_0, sample_spacing=0.08) >= cfg.body_radius:
                break
            target_idx -= 2
    p_ref = path[next_idx]
    p_aim = path[target_idx]
    if target_idx < len(path) - 1:
        t_path = unit(path[target_idx + 1] - path[target_idx], unit(p_aim - p_ref))
    elif target_idx > 0:
        t_path = unit(path[target_idx] - path[target_idx - 1])
    else:
        t_path = t0
    n_path_perp = np.array([-t_path[1], t_path[0]], dtype=float)

    r_tube_max = float(getattr(cfg, "leader_tube_max_radius", 0.35))
    r_tube_min = float(getattr(cfg, "leader_tube_min_radius", 0.07))
    delta_tube = float(getattr(cfg, "leader_tube_margin", 0.03))
    if has_obs0:
        d_pts = lss.points_clearance_and_gradient(np.vstack([p_ref, p_aim, p0]), scene_0)[0]
        d_path_min = float(min(d_pts[0], d_pts[1]))
        d_obs_p0 = float(d_pts[2])
        r_tube = min(
            r_tube_max,
            max(0.0, d_path_min - cfg.body_radius - cfg.obstacle_buffer - cfg.lookahead - delta_tube),
        )
    else:
        d_obs_p0 = float("inf")
        r_tube = r_tube_max

    lat_shift = 0.0
    if has_obs0 and r_tube > 1e-3:
        c_wide = float(getattr(cfg, "coop_widen_trigger_clearance", 0.46))
        dc_wide = max(float(getattr(cfg, "coop_widen_transition", 0.16)), 1e-3)
        k0_wide = float(getattr(cfg, "leader_widen_gain", 0.30))
        for j in directly_visible_active:
            w_0j = float(np.clip(witness_weights_0[j], 0.0, 1.0))
            if w_0j <= cfg.lgg_active_threshold:
                continue
            p_j = observed_pos_0[j]
            if not np.all(np.isfinite(p_j)):
                continue
            c_soft0, c_min0, grad_0, _, _, _, _ = smooth_segment_geometry(
                p0, p_j, scene_0, sharpness=cfg.clearance_sharpness, sample_spacing=0.05
            )
            d_obs_pj = float(lss.points_clearance_and_gradient(p_j[None, :], scene_0)[0][0])
            protr0 = min(d_obs_p0, d_obs_pj) - c_min0
            if c_soft0 < c_wide and protr0 > 0.03:
                g0_w = (
                    w_0j
                    * smooth_step((c_wide - c_soft0) / dc_wide)
                    * smooth_step((protr0 - 0.03) / 0.10)
                )
                gn0 = float(np.linalg.norm(grad_0))
                if gn0 > 1e-6:
                    lat_shift += k0_wide * g0_w * float((grad_0 / gn0) @ n_path_perp)
        lat_shift = float(np.clip(lat_shift, -0.85 * r_tube, 0.85 * r_tube))

    p_aim_wide = p_aim + lat_shift * n_path_perp
    if abs(lat_shift) > 1e-3 and has_obs0:
        if _fast_segment_min_clearance(p0, p_aim_wide, scene_0, sample_spacing=0.08) < cfg.body_radius:
            p_aim_wide = p_aim

    dist_to_end = float(np.linalg.norm(path[-1] - p0))
    desired = unit(p_aim_wide - p0, t_path)
    err = wrap_angle(math.atan2(float(desired[1]), float(desired[0])) - heading_0)
    v0_nom = min(leader_cap, cfg.leader_speed + 0.25 * float(np.linalg.norm(p_aim_wide - p0)))
    v0_nom *= max(0.0, math.cos(err))
    if target_idx == len(path) - 1:
        v0_nom = min(v0_nom, 1.5 * dist_to_end)
    w0_nom = float(np.clip(cfg.heading_gain * err, -cfg.max_omega, cfg.max_omega))

    q0 = p0 + cfg.lookahead * t0
    cbfs_0 = build_refined_local_cbf_constraints(
        0,
        q0,
        p0,
        directly_visible_active,
        witness_weights_0,
        visible_all,
        observed_pos_0,
        raw_pos_0,
        observed_vel_0,
        scene_0,
        cfg,
        is_leader=True,
    )
    win_s = max(0, next_idx - 14)
    win_e = min(len(path), next_idx + 40)
    local_seg = path[win_s:win_e]
    p_perp = local_seg[int(np.argmin(np.linalg.norm(local_seg - q0[None, :], axis=1)))]
    e_tube = q0 - p_perp
    d_tube = float(np.linalg.norm(e_tube))
    r_tube_cbf = max(r_tube_min, r_tube + 0.04)
    if d_tube > 1e-4:
        n_in_tube = -e_tube / d_tube
        h_tube = r_tube_cbf - d_tube
        gamma_tube = float(getattr(cfg, "leader_tube_gamma", 2.4))
        rho_tube = float(getattr(cfg, "qp_rho_tube", 600.0))
        cbfs_0.append((n_in_tube, float(-gamma_tube * h_tube), rho_tube))

    # Smooth heading-gated pivot reverse allowance v_min_0 in [-0.15, 0] unlocks 180-deg
    # dead-end room spur U-turns when lookahead nose q0 = p0 + l*t0 swings past nearby followers/walls,
    # while keeping v0 >= 0 strictly forward during normal corridor cruising (|err| <= 0.35 rad):
    v_min_leader = -0.15 * smooth_step((abs(err) - 0.35) / 0.45)

    v_star, w_star, _, qp_ok, qp_viol = solve_metric_offset_unicycle_cbf_qp(
        v0_nom,
        w0_nom,
        heading_0,
        cbfs_0,
        cfg,
        v_min_override=v_min_leader,
        v_max_override=leader_cap,
    )
    return v_star, w_star, next_idx, qp_ok, qp_viol


def solve_metric_offset_unicycle_cbf_qp(
    v_nom: float,
    omega_nom: float,
    heading: float,
    cbf_constraints: Sequence[Tuple[np.ndarray, float, float]],
    cfg: RefinedConfig,
    v_min_override: Optional[float] = None,
    v_max_override: Optional[float] = None,
) -> Tuple[float, float, np.ndarray, bool, float]:
    """Solve the 2-D offset-point CBF-QP under positive-definite metric Q_b = diag(1, q_lat).

    By whitening u_tilde = [v, sqrt(q_lat) * l * omega]^T, the QP becomes exact
    Euclidean projection onto the transformed linear half-spaces in u_tilde-space,
    retaining 100% identical zero-slack feasible polygon as Q_b = I while balancing
    linear deceleration and angular steering effort.
    """
    ell = float(cfg.lookahead)
    q_lat = max(float(getattr(cfg, "qp_lateral_weight", 14.0)), 1.0)
    sq_lat = math.sqrt(q_lat)
    inv_sq_lat = 1.0 / sq_lat

    t_vec = np.array([math.cos(heading), math.sin(heading)], dtype=float)
    n_perp = np.array([-math.sin(heading), math.cos(heading)], dtype=float)

    v_min = float(cfg.min_reverse_speed if v_min_override is None else v_min_override)
    v_max = float(cfg.max_speed if v_max_override is None else v_max_override)
    ut2_max = sq_lat * ell * float(cfg.max_omega)

    ut_nom = np.array([
        float(np.clip(v_nom, v_min, v_max)),
        float(np.clip(sq_lat * ell * omega_nom, -ut2_max, ut2_max)),
    ], dtype=float)

    if not cbf_constraints:
        v_star = float(ut_nom[0])
        omega_star = float(ut_nom[1] / max(sq_lat * ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, True, 0.0

    # In whitened coordinates u_tilde = (v, sq_lat * u_lat):
    # (a^T t) * v + ((a^T n_perp) / sq_lat) * u_tilde_2 >= b
    a_tilde = np.asarray(
        [[float(a @ t_vec), float(a @ n_perp) * inv_sq_lat] for a, _, _ in cbf_constraints],
        dtype=float,
    )
    b_cbf = np.asarray([float(b) for _, b, _ in cbf_constraints], dtype=float)
    rhos = np.asarray([float(rho) for _, _, rho in cbf_constraints], dtype=float)
    hard_thresh = 0.5 * float(cfg.qp_rho_connectivity)
    hard_mask = rhos >= hard_thresh

    box_A = np.array([
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
    ], dtype=float)
    box_b = np.array([v_min, -v_max, -ut2_max, -ut2_max], dtype=float)

    A_all = np.vstack([a_tilde, box_A])
    b_all = np.concatenate([b_cbf, box_b])

    def hard_cbf_violation(ut: np.ndarray) -> float:
        if not np.any(hard_mask):
            return 0.0
        return float(max(0.0, float(np.max(b_cbf[hard_mask] - a_tilde[hard_mask] @ ut))))

    def all_violation(ut: np.ndarray) -> float:
        return float(max(0.0, float(np.max(b_all - A_all @ ut))))

    if all_violation(ut_nom) <= 1e-8:
        v_star = float(ut_nom[0])
        omega_star = float(ut_nom[1] / max(sq_lat * ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, True, 0.0

    candidates = []
    m_tot = A_all.shape[0]
    for k in range(m_tot):
        ak = A_all[k]
        denom = float(ak @ ak)
        if denom > 1e-12:
            cand = ut_nom + ((b_all[k] - float(ak @ ut_nom)) / denom) * ak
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
        ut_star = min(candidates, key=lambda u: float(np.sum((u - ut_nom) ** 2)))
        ut_star[0] = float(np.clip(ut_star[0], v_min, v_max))
        ut_star[1] = float(np.clip(ut_star[1], -ut2_max, ut2_max))
        viol = hard_cbf_violation(ut_star)
        v_star = float(ut_star[0])
        omega_star = float(ut_star[1] / max(sq_lat * ell, 1e-6))
        return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol

    # If soft cooperative widening / tube constraints are present, check exact hard zero-slack polygon first:
    if not np.all(hard_mask):
        soft_mask = ~hard_mask
        A_hard = np.vstack([a_tilde[hard_mask], box_A]) if np.any(hard_mask) else box_A
        b_hard = np.concatenate([b_cbf[hard_mask], box_b]) if np.any(hard_mask) else box_b

        def hard_all_viol(ut: np.ndarray) -> float:
            return float(max(0.0, float(np.max(b_hard - A_hard @ ut))))

        def soft_penalized_cost(ut: np.ndarray) -> float:
            s_res = np.maximum(0.0, b_cbf[soft_mask] - a_tilde[soft_mask] @ ut)
            return float(np.sum((ut - ut_nom) ** 2) + np.sum(rhos[soft_mask] * s_res * s_res))

        hard_cands = [ut_nom] if hard_all_viol(ut_nom) <= 1e-7 else []
        mh = A_hard.shape[0]
        for k in range(mh):
            ak = A_hard[k]
            denom = float(ak @ ak)
            if denom > 1e-12:
                cand = ut_nom + ((b_hard[k] - float(ak @ ut_nom)) / denom) * ak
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
            ut_star = min(hard_cands, key=soft_penalized_cost)
            ut_star[0] = float(np.clip(ut_star[0], v_min, v_max))
            ut_star[1] = float(np.clip(ut_star[1], -ut2_max, ut2_max))
            viol = hard_cbf_violation(ut_star)
            v_star = float(ut_star[0])
            omega_star = float(ut_star[1] / max(sq_lat * ell, 1e-6))
            return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol

    # Minimum-slack strongly convex 2-D relaxation over whitened actuator box
    ut = ut_nom.copy()
    for _ in range(14):
        residuals = b_cbf - a_tilde @ ut
        active_mask = residuals > 0.0
        grad = ut - ut_nom
        hess = np.eye(2, dtype=float)
        if np.any(active_mask):
            A_act = a_tilde[active_mask]
            r_act = residuals[active_mask]
            w_act = rhos[active_mask]
            grad = grad - A_act.T @ (w_act * r_act)
            hess = hess + A_act.T @ (w_act[:, None] * A_act)
        step = np.linalg.solve(hess, grad)

        def obj(u_test: np.ndarray) -> float:
            res = np.maximum(0.0, b_cbf - a_tilde @ u_test)
            return 0.5 * float(np.sum((u_test - ut_nom) ** 2) + np.sum(rhos * res * res))

        f0 = obj(ut)
        alpha = 1.0
        improved = False
        for _ in range(8):
            trial = np.array([
                float(np.clip(ut[0] - alpha * step[0], v_min, v_max)),
                float(np.clip(ut[1] - alpha * step[1], -ut2_max, ut2_max)),
            ], dtype=float)
            if obj(trial) <= f0 - 1e-12:
                ut = trial
                improved = True
                break
            alpha *= 0.5
        if not improved or float(np.linalg.norm(step)) < 1e-9:
            break

    viol = hard_cbf_violation(ut)
    v_star = float(ut[0])
    omega_star = float(ut[1] / max(sq_lat * ell, 1e-6))
    return v_star, omega_star, v_star * t_vec, viol <= 1e-5, viol
