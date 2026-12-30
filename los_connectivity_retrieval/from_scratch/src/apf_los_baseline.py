"""Classical Artificial Potential Field LOS Connectivity & Collision-Avoidance Baseline (APF-LOS).

Representative external literature baseline synthesizing classical potential-field
graph connectivity preservation and Khatib-type repulsive obstacle/collision avoidance
for nonholonomic differential-drive multi-robot networks:
  [1] M. M. Zavlanos and G. J. Pappas, "Distributed connectivity control of mobile
      networks," IEEE Trans. Robot., vol. 24, no. 6, pp. 1416-1428, Dec. 2008.
  [3] Z. Kan, A. P. Dani, J. M. Shea, and W. E. Dixon, "Network connectivity
      preserving formation stabilization and obstacle avoidance via a decentralized
      controller," IEEE Trans. Autom. Control, vol. 57, no. 7, pp. 1827-1832, 2012.
  [4] H. A. Poonawala, A. C. Satici, H. Eckert, and M. W. Spong, "Collision-free
      formation control with decentralized connectivity preservation for nonholonomic-
      wheeled mobile robots," IEEE Trans. Control Netw. Syst., vol. 2, no. 2, 2015.
  [10] M. Boldrer, P. Bevilacqua, L. Palopoli, and D. Fontanelli, "Graph connectivity
      control of a mobile robot network with mixed dynamic multi-tasks," IEEE Robot.
      Autom. Lett., vol. 6, no. 2, pp. 1934-1941, Apr. 2021.

Fairness & Information-Boundary Protocol:
- Identical asymmetric map boundary: only Leader 0 plans patrol/return routes offline;
  all followers 1..N-1 are strictly map-free and radio-silent.
- Identical finite-time WAIT -> ACTIVE opportunistic discovery rule.
- Identical noisy range-bearing and clearance sensor draws (np.random.default_rng)
  and identical edge-local URED relative-velocity observer.
- Identical differential-drive chassis dimensions, safety buffers, speed/turn caps,
  and midpoint unicycle integration over dt.
- Structural distinction vs. Proposed Complete:
  (i) All-active-link potential barriers without two-hop Smooth LoS-Gabriel witness
      chord relaxation;
  (ii) Pure gradient attraction + LOS barrier gradient without protrusion-gated
       Visibility-Pivot corner guidance;
  (iii) Khatib repulsive potentials mapped via standard axle-center nonholonomic
        heading projection without the full-rank look-ahead offset-point 2-D CBF-QP.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, List, Sequence, Tuple

import numpy as np

from connectivity_retrieval_sim import (
    ACTIVE,
    WAIT,
    Config,
    compute_lgg_weights,
    leader_global_plan,
    leader_velocity,
    open_retrieval_scene,
    relative_measurement,
    update_relative_observer,
    wrap_angle,
)
from los_scene_sim import (
    Scene,
    information_graph,
    local_obstacle_measurement,
    points_clearance_and_gradient,
    polyline_sample,
    segment_clearance,
    smooth_segment_geometry,
    unit,
)


@dataclass
class APFLOSParams:
    """Frozen potential-field gains shared across all scenes without per-seed retuning."""

    # Range barrier activation bandwidth below R_lim = R_s - delta_r (fraction of R_lim)
    range_band_frac: float = 0.11
    range_barrier_gain: float = 0.36
    # LOS clearance barrier activation bandwidth above c_lim = c_min + delta_l (m)
    los_band: float = 0.24
    los_barrier_gain: float = 0.38
    # Khatib obstacle repulsive potential within obs_influence_range above r_body + delta_o
    obs_influence_range: float = 0.44
    obs_rep_gain: float = 0.012
    # Khatib pairwise inter-robot repulsive potential within col_influence_range above 2*r_body + delta_c
    col_influence_range: float = 0.64
    col_rep_gain: float = 0.018
    # Gyroscopic tangential passing ratio around moving leader [4], [10]
    leader_gyro_ratio: float = 0.38
    # Leader potential-barrier pullback coupling gain along path tangent
    leader_pullback_gain: float = 0.44
    # Discrete-time potential-gradient saturation caps (prevents numerical blow-up near boundary)
    barrier_eps: float = 0.028
    max_barrier_grad: float = 1.30
    max_rep_grad: float = 1.15


def _inverse_barrier_mag(excess: float, margin: float, eps: float, cap: float) -> float:
    """Derivative magnitude of Psi(z) = 0.5 * z_+^2 / max(eps, margin)."""
    if excess <= 0.0:
        return 0.0
    denom = max(float(eps), float(margin))
    val = (excess / denom) + 0.5 * (excess * excess) / (denom * denom)
    return float(min(cap, val))


def _khatib_repulsive_mag(dist_val: float, d_safe: float, d_influence: float, eps: float, gain: float, cap: float) -> float:
    """Derivative magnitude of Khatib repulsive potential 0.5 * k * (1/Delta - 1/Delta_max)^2."""
    if dist_val >= d_influence:
        return 0.0
    delta_max = max(float(d_influence - d_safe), 1e-4)
    delta = max(float(eps), float(dist_val - d_safe))
    if delta >= delta_max:
        return 0.0
    raw = float(gain) * (1.0 / delta - 1.0 / delta_max) / (delta * delta)
    return float(min(cap, max(0.0, raw)))


def compute_apf_los_follower_command(
    i: int,
    p_i: np.ndarray,
    heading_i: float,
    v_i: np.ndarray,
    active_neighbors: Sequence[int],
    visible_robots: Sequence[int],
    observed_pos_i: np.ndarray,
    raw_pos_i: np.ndarray,
    observed_vel_i: np.ndarray,
    scene: Scene,
    cfg: Config,
    apf_cfg: APFLOSParams | None = None,
) -> Tuple[float, float, np.ndarray, np.ndarray]:
    """Compute classical APF-LOS follower body rates (v_i, omega_i) and planar gradient u_apf."""
    apf = apf_cfg or APFLOSParams()
    has_interior_obstacles = (
        scene.occupancy is not None
        or (scene.obstacles is not None and len(scene.obstacles) > 0)
    )
    sample_sp = 0.06 if scene.occupancy is not None else 0.04

    r_lim = float(cfg.sensing_range - cfg.distance_buffer)
    r_on = float((1.0 - apf.range_band_frac) * r_lim)
    c_lim = float(cfg.los_margin + cfg.clearance_buffer)
    c_on = float(c_lim + apf.los_band)

    # 1. Nominal deadband cohesion + URED velocity matching + all-link barrier potentials
    role_weights: Dict[int, float] = {}
    for j in active_neighbors:
        p_j = observed_pos_i[j]
        if not np.all(np.isfinite(p_j)):
            continue
        role_weights[j] = float(cfg.leader_pinning_gain if j == 0 else 1.0)

    weight_norm = max(1.0, sum(role_weights.values()))
    u_coh = np.zeros(2, dtype=float)
    u_bar = np.zeros(2, dtype=float)

    for j, beta_ij in role_weights.items():
        p_j = observed_pos_i[j]
        r_ij = p_j - p_i
        d_ij = float(np.linalg.norm(r_ij))
        if d_ij < 1e-8:
            continue
        dir_ij = r_ij / d_ij
        w_norm = beta_ij / weight_norm

        # Quadratic deadband attraction + URED damping
        v_j = observed_vel_i[j] if np.all(np.isfinite(observed_vel_i[j])) else np.zeros(2, dtype=float)
        u_coh += w_norm * (
            cfg.kp * max(0.0, d_ij - cfg.cohesion_free_radius) * dir_ij
            + cfg.kv * (v_j - v_i)
        )

        # All-active-link range preservation barrier gradient (no two-hop witness relaxation)
        if d_ij > r_on:
            mag_r = _inverse_barrier_mag(
                excess=d_ij - r_on,
                margin=r_lim - d_ij,
                eps=apf.barrier_eps,
                cap=apf.max_barrier_grad,
            )
            u_bar += apf.range_barrier_gain * mag_r * dir_ij

        # All-active-link LOS segment-clearance barrier gradient within local sensing disk
        if has_interior_obstacles:
            c_soft, _, grad_pi, _, _, _, _ = smooth_segment_geometry(
                p_i,
                p_j,
                scene,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp,
                sensing_origin=p_i,
                sensing_radius=cfg.sensing_range + cfg.obstacle_probe,
            )
            if c_soft < c_on and float(np.linalg.norm(grad_pi)) > 1e-8:
                mag_l = _inverse_barrier_mag(
                    excess=c_on - c_soft,
                    margin=c_soft - c_lim,
                    eps=apf.barrier_eps,
                    cap=apf.max_barrier_grad,
                )
                u_bar += apf.los_barrier_gain * mag_l * grad_pi

    # Cap total multi-link barrier pull so clustered cliques do not overpower repulsion
    bar_norm = float(np.linalg.norm(u_bar))
    if bar_norm > apf.max_barrier_grad:
        u_bar = u_bar * (apf.max_barrier_grad / bar_norm)

    # 2. Khatib local obstacle repulsive potential
    u_rep_obs = np.zeros(2, dtype=float)
    r_safe_obs = float(cfg.body_radius + cfg.obstacle_buffer)
    obs_d, obs_q = local_obstacle_measurement(p_i, scene, cfg.follower_obstacle_sensing_radius)
    if obs_d < apf.obs_influence_range:
        n_obs = unit(p_i - obs_q, np.array([1.0, 0.0]))
        mag_obs = _khatib_repulsive_mag(
            dist_val=obs_d,
            d_safe=r_safe_obs,
            d_influence=apf.obs_influence_range,
            eps=apf.barrier_eps,
            gain=apf.obs_rep_gain,
            cap=apf.max_rep_grad,
        )
        u_rep_obs = mag_obs * n_obs

    # 3. Khatib pairwise inter-robot repulsive potential (with gyroscopic passing around leader [4])
    u_rep_col = np.zeros(2, dtype=float)
    d_safe_col = float(2.0 * cfg.body_radius + cfg.collision_buffer)
    for k in visible_robots:
        p_k = raw_pos_i[k]
        if not np.all(np.isfinite(p_k)):
            continue
        rel = p_i - p_k
        dist_ik = float(np.linalg.norm(rel))
        eff_col_range = apf.col_influence_range + (0.08 if k == 0 else 0.0)
        if 1e-8 < dist_ik < eff_col_range:
            mag_col = _khatib_repulsive_mag(
                dist_val=dist_ik,
                d_safe=d_safe_col,
                d_influence=eff_col_range,
                eps=apf.barrier_eps,
                gain=apf.col_rep_gain,
                cap=apf.max_rep_grad,
            )
            n_rad = rel / dist_ik
            if k == 0:
                n_tan = np.array([-n_rad[1], n_rad[0]], dtype=float)
                u_rep_col += mag_col * (n_rad + apf.leader_gyro_ratio * n_tan)
            else:
                u_rep_col += mag_col * n_rad

    u_apf = u_coh + u_bar + u_rep_obs + u_rep_col

    # 4. Standard bi-directional nonholonomic axle-center potential tracking [4]
    # Uses the exact same [v_min, v_max] x [-omega_max, omega_max] actuator box as Table II.
    mag = float(np.linalg.norm(u_apf))
    if mag <= 1e-6:
        v_cmd, omega_cmd = 0.0, 0.0
    else:
        target_heading = math.atan2(float(u_apf[1]), float(u_apf[0]))
        err = wrap_angle(target_heading - heading_i)
        v_cmd = float(np.clip(mag * math.cos(err), cfg.min_reverse_speed, cfg.max_speed))
        omega_cmd = float(np.clip(cfg.heading_gain * err, -cfg.max_omega, cfg.max_omega))

    actual_vel = v_cmd * np.array([math.cos(heading_i), math.sin(heading_i)], dtype=float)
    return v_cmd, omega_cmd, u_apf, actual_vel


def compute_apf_los_leader_command(
    p_0: np.ndarray,
    heading_0: float,
    v0_path: float,
    w0_path: float,
    active_follower_exists: bool,
    directly_visible_active: Sequence[int],
    leader_visible_all: Sequence[int],
    observed_pos_0: np.ndarray,
    raw_pos_0: np.ndarray,
    scene: Scene,
    cfg: Config,
    apf_cfg: APFLOSParams | None = None,
) -> Tuple[float, float]:
    """Compute classical APF-LOS leader tangential pacing along its preplanned route."""
    apf = apf_cfg or APFLOSParams()
    leader_cap = min(cfg.max_speed * 0.72, cfg.leader_speed * 1.12)
    v0_cmd = float(np.clip(v0_path, 0.0, leader_cap))
    w0_cmd = float(w0_path)

    if not active_follower_exists or (v0_path <= 1e-6 and abs(w0_path) <= 1e-6):
        return v0_cmd, w0_cmd

    has_obs0 = (
        scene.occupancy is not None
        or (scene.obstacles is not None and len(scene.obstacles) > 0)
    )
    sample_sp0 = 0.06 if scene.occupancy is not None else 0.04
    t0 = np.array([math.cos(heading_0), math.sin(heading_0)], dtype=float)

    r_lim = float(cfg.sensing_range - cfg.distance_buffer)
    r_on = float((1.0 - apf.range_band_frac) * r_lim)
    c_lim = float(cfg.los_margin + cfg.clearance_buffer)
    c_on = float(c_lim + apf.los_band)

    u_pull = np.zeros(2, dtype=float)
    for j in directly_visible_active:
        p_j = observed_pos_0[j]
        if not np.all(np.isfinite(p_j)):
            continue
        r_0j = p_j - p_0
        d_0j = float(np.linalg.norm(r_0j))
        if d_0j > r_on and d_0j > 1e-8:
            mag_r = _inverse_barrier_mag(
                excess=d_0j - r_on,
                margin=r_lim - d_0j,
                eps=apf.barrier_eps,
                cap=apf.max_barrier_grad,
            )
            u_pull += apf.range_barrier_gain * mag_r * (r_0j / d_0j)

        if has_obs0:
            c_soft0, _, grad_0, _, _, _, _ = smooth_segment_geometry(
                p_0,
                p_j,
                scene,
                sharpness=cfg.clearance_sharpness,
                sample_spacing=sample_sp0,
            )
            if c_soft0 < c_on and float(np.linalg.norm(grad_0)) > 1e-8:
                mag_l = _inverse_barrier_mag(
                    excess=c_on - c_soft0,
                    margin=c_soft0 - c_lim,
                    eps=apf.barrier_eps,
                    cap=apf.max_barrier_grad,
                )
                u_pull += apf.los_barrier_gain * mag_l * grad_0

    pull_norm = float(np.linalg.norm(u_pull))
    if pull_norm > apf.max_barrier_grad:
        u_pull = u_pull * (apf.max_barrier_grad / pull_norm)

    # Forward-cone leader collision yielding if a follower temporarily crosses directly ahead
    v0_paced = float(np.clip(v0_cmd + apf.leader_pullback_gain * min(0.0, float(t0 @ u_pull)), 0.0, leader_cap))
    for k in leader_visible_all:
        p_k = raw_pos_0[k]
        if np.all(np.isfinite(p_k)):
            ahead_vec = p_k - p_0
            d0k = float(np.linalg.norm(ahead_vec))
            proj_ahead = float((ahead_vec / max(d0k, 1e-8)) @ t0)
            if 1e-6 < d0k < 0.56 and proj_ahead > 0.55:
                v0_paced = min(v0_paced, v0_paced * float(np.clip((d0k - 0.27) / 0.29, 0.0, 1.0)))

    return float(np.clip(v0_paced, 0.0, leader_cap)), w0_cmd


def run_apf_los_episode(
    seed: int = 0,
    cfg: Config | None = None,
    scene: Scene | None = None,
    apf_cfg: APFLOSParams | None = None,
) -> Dict:
    """Run a deterministic retrieval episode under the classical APF-LOS baseline."""
    cfg = cfg or Config()
    scene = scene or open_retrieval_scene()
    apf = apf_cfg or APFLOSParams()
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

        # 1. Identical synchronous pre-step physical sensing graph and finite-time activation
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

        # 2. Identical local noisy relative measurements and semi-implicit URED observers
        observed_position = np.full((n, n, 2), np.nan, dtype=float)
        observed_velocity = np.full((n, n, 2), np.nan, dtype=float)
        raw_observed_position = np.full((n, n, 2), np.nan, dtype=float)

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
                # Match rng draw sequence of run_episode
                _ = rng.normal(0.0, cfg.measurement_std)

        # 3. Classical APF-LOS synchronous control computation
        u_nom_all = np.zeros((n, 2), dtype=float)
        u_star_all = np.zeros((n, 2), dtype=float)
        speeds_cmd = np.zeros(n, dtype=float)
        omegas_cmd = np.zeros(n, dtype=float)

        v0_path, w0_path, leader_v_path, leader_path_index = leader_velocity(
            position[0], heading[0], path, cfg, leader_path_index, scene=scene
        )
        t0 = np.array([math.cos(heading[0]), math.sin(heading[0])], dtype=float)
        leader_visible_all = [j for j in range(1, n) if adjacency[0, j]]
        directly_visible_active = [j for j in leader_visible_all if active_snapshot[j]]
        active_follower_exists = any(active_snapshot[j] for j in range(1, n))

        v0_cmd, w0_cmd = compute_apf_los_leader_command(
            position[0],
            heading[0],
            v0_path,
            w0_path,
            active_follower_exists,
            directly_visible_active,
            leader_visible_all,
            observed_position[0],
            raw_observed_position[0],
            scene,
            cfg,
            apf_cfg=apf,
        )
        speeds_cmd[0] = v0_cmd
        omegas_cmd[0] = w0_cmd
        u_nom_all[0] = leader_v_path
        u_star_all[0] = v0_cmd * t0

        for i in range(1, n):
            if not active_snapshot[i]:
                continue
            visible_i = [j for j in range(n) if j != i and adjacency[i, j]]
            active_neighbors_i = [j for j in visible_i if active_snapshot[j]]
            if not active_neighbors_i and not visible_i:
                continue
            vi_cmd, wi_cmd, u_apf_i, vi_vec = compute_apf_los_follower_command(
                i,
                position[i],
                heading[i],
                velocity[i],
                active_neighbors_i,
                visible_i,
                observed_position[i],
                raw_observed_position[i],
                observed_velocity[i],
                scene,
                cfg,
                apf_cfg=apf,
            )
            speeds_cmd[i] = vi_cmd
            omegas_cmd[i] = wi_cmd
            u_nom_all[i] = u_apf_i
            u_star_all[i] = vi_vec

        # 4. Identical midpoint unicycle integration over dt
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

        # 5. Identical post-step physical and graph diagnostics
        post_adj, post_clear, post_dist = information_graph(position, scene, graph_cfg)
        cached_graph = (post_adj, post_clear, post_dist)
        active_indices = [i for i in range(n) if mode[i] == ACTIVE]
        active_flags = [m == ACTIVE for m in mode]
        _, post_lgg_weights = compute_lgg_weights(post_adj, post_dist, post_clear, active_flags, cfg)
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
        history["qp_feasible"].append(True)
        history["qp_violation"].append(0.0)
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
        "constrained": False,
        "controller": "apf_los",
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
        "qp_feasible_pct": 100.0,
        "max_qp_violation": 0.0,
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
    }
