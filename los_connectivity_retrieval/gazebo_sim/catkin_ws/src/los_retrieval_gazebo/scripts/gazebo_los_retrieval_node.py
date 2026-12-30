#!/usr/bin/env python3
"""Gazebo 11 + ROS Noetic closed-loop four-module LOS connectivity retrieval node.

Strictly preserves the asymmetric information boundary and formal theory
(Assumptions A1--A8, Lemmas 1--2, Theorems 1--3) of `from_scratch`:
- Leader (robot_0): Plans offline patrol & return polylines on the static map,
  then tracks the path online using ONLY its own odometry, live 360-deg LiDAR,
  and local LOS observations with exact 1-D tangential witness-relaxed convex CBF-QP.
- Followers (robot_1 .. robot_{N-1}): Strictly MAP-FREE, COMMUNICATION-FREE,
  FORMATION-FREE, and PARENT-TREE-FREE. All obstacle distances, C^infinity LSE
  outward normals, doorway Visibility-Pivots, and segment clearances are evaluated
  exclusively from each follower's onboard Gazebo 360-deg LaserScan (/robot_i/scan)
  and /robot_i/odom, plus noisy local LOS range-bearing measurements.

Supports `~controller_mode` in `{"refined", "legacy"}` (default `"refined"`) for
reproducible Before-vs-After Gazebo rigid-body comparisons under identical seeds.
"""

from __future__ import annotations

import csv
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np
import rospy
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import Point, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

GAZEBO_SIM_DIR = Path(__file__).resolve().parents[4]
PKG_ROOT = GAZEBO_SIM_DIR.parent
FROM_SCRATCH_SRC = PKG_ROOT / "from_scratch" / "src"
for p in (str(GAZEBO_SIM_DIR), str(FROM_SCRATCH_SRC)):
    if p not in sys.path:
        sys.path.insert(0, p)

import apf_los_baseline as apf_mod  # noqa: E402
import connectivity_retrieval_sim as sim  # noqa: E402
import los_scene_sim as lss  # noqa: E402
from apf_los_baseline import (  # noqa: E402
    APFLOSParams,
    compute_apf_los_follower_command,
    compute_apf_los_leader_command,
)
from connectivity_retrieval_sim import (  # noqa: E402
    ACTIVE,
    WAIT,
    Config,
    build_local_cbf_constraints,
    center_to_unicycle,
    compute_follower_nominal_transport,
    compute_lgg_weights,
    leader_global_plan,
    leader_velocity,
    nominal_to_body_rates,
    relative_measurement,
    solve_offset_unicycle_cbf_qp,
    update_relative_observer,
    wrap_angle,
)
from los_scene_sim import (  # noqa: E402
    Scene,
    information_graph,
    points_clearance_and_gradient as _orig_points_clearance_and_gradient,
    polyline_sample,
    segment_clearance,
    smooth_segment_geometry,
)
from public_room_scenes import (  # noqa: E402
    UnifiedGazeboWorldScene,
    build_benchmark_scene_and_config,
)
from theory_refined_controller import (  # noqa: E402
    RefinedConfig,
    _fast_segment_min_clearance,
    build_refined_local_cbf_constraints,
    compute_smooth_follower_transport,
    compute_witness_decoupled_lgg,
    smooth_nominal_to_body_rates,
    solve_leader_1d_tangential_cbf_qp,
    solve_leader_2d_tube_widening_cbf_qp,
    solve_metric_offset_unicycle_cbf_qp,
)

# Backwards-compatible alias for plot_gazebo_results.py
GazeboWorldScene = UnifiedGazeboWorldScene


def quat_to_yaw(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class LidarLocalScene:
    """Map-free onboard obstacle representation built ONLY from `/robot_i/scan`.

    In `refined` mode (`smooth_normals=True`), evaluates exact 1-Lipschitz scan
    clearance `d_k = min_r ||x_k - p_hit,r||_2` paired with the paper's C^infinity
    Boltzmann/LSE convex-combination outward normal:
        g_k = unit( sum_r exp(-beta_scan * (d_{k,r} - d_k)) * (x_k - p_hit,r)/d_{k,r} ),
    eliminating discontinuous single-ray `argmin` jumps across doorway corners.
    """

    def __init__(
        self,
        origin: np.ndarray,
        heading: float,
        hit_points: np.ndarray,
        ranges_max3: np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_max: float,
        smooth_normals: bool = True,
        normal_sharpness: float = 65.0,
    ) -> None:
        self.name = "lidar_local_scan"
        self.occupancy = True
        self.obstacles = None
        self.origin = np.asarray(origin, dtype=float)
        self.heading = float(heading)
        self.hit_points = np.asarray(hit_points, dtype=float)
        self.ranges_max3 = np.asarray(ranges_max3, dtype=float)
        self.angle_min = float(angle_min)
        self.angle_increment = float(angle_increment)
        self.range_max = float(range_max)
        self.smooth_normals = bool(smooth_normals)
        self.normal_sharpness = float(normal_sharpness)

    def _apply_shadow_sign(self, pts: np.ndarray, d_k: np.ndarray) -> np.ndarray:
        if self.ranges_max3.size > 0 and self.angle_increment > 1e-8:
            rel = pts - self.origin[None, :]
            r_pt = np.linalg.norm(rel, axis=1)
            ang_body = (np.arctan2(rel[:, 1], rel[:, 0]) - self.heading + math.pi) % (2.0 * math.pi) - math.pi
            ridx = np.clip(
                np.round((ang_body - self.angle_min) / self.angle_increment).astype(int),
                0,
                self.ranges_max3.size - 1,
            )
            r_beam = self.ranges_max3[ridx]
            shadowed = (r_pt > 0.12) & (r_pt > r_beam + 0.045)
            if np.any(shadowed):
                d_k = d_k.copy()
                d_k[shadowed] = -np.minimum(d_k[shadowed], r_pt[shadowed] - r_beam[shadowed])
        return d_k

    def query_clearance_only(self, pts: np.ndarray) -> np.ndarray:
        """Fast O(m*R) scalar scan clearance without allocating gradient tensors."""
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        m = pts.shape[0]
        if self.hit_points.shape[0] == 0:
            return np.full(m, self.range_max, dtype=float)
        dx = pts[:, None, 0] - self.hit_points[None, :, 0]
        dy = pts[:, None, 1] - self.hit_points[None, :, 1]
        min_d2 = np.min(dx * dx + dy * dy, axis=1)
        d_k = np.sqrt(np.maximum(min_d2, 0.0))
        return self._apply_shadow_sign(pts, d_k)

    def query_clearance_and_gradient(self, pts: np.ndarray) -> Tuple[np.ndarray, np.ndarray]:
        pts = np.atleast_2d(np.asarray(pts, dtype=float))
        m = pts.shape[0]
        n_hits = self.hit_points.shape[0]
        if n_hits == 0:
            return (
                np.full(m, self.range_max, dtype=float),
                np.tile(np.array([1.0, 0.0], dtype=float), (m, 1)),
            )

        diff = pts[:, None, :] - self.hit_points[None, :, :]  # (m, R, 2)
        dists2 = diff[:, :, 0] * diff[:, :, 0] + diff[:, :, 1] * diff[:, :, 1]
        rows = np.arange(m)
        idx = np.argmin(dists2, axis=1)
        d_k = np.sqrt(np.maximum(dists2[rows, idx], 0.0))

        if self.smooth_normals and n_hits >= 2:
            # Top-K nearest rays capture 99.99% of Boltzmann exp(-65*(d - d_min)) mass in O(m*K) transcendentals
            k_top = min(12, n_hits)
            if n_hits > k_top:
                top_idx = np.argpartition(dists2, kth=k_top - 1, axis=1)[:, :k_top]
            else:
                top_idx = np.tile(np.arange(n_hits), (m, 1))
            top_d2 = dists2[rows[:, None], top_idx]
            top_dists = np.sqrt(np.maximum(top_d2, 1e-16))
            weights = np.exp(np.clip(-self.normal_sharpness * (top_dists - d_k[:, None]), -40.0, 0.0))
            top_diff = diff[rows[:, None], top_idx, :]  # (m, K, 2)
            weighted_g = np.sum((weights / top_dists)[:, :, None] * top_diff, axis=1)
            gn = np.linalg.norm(weighted_g, axis=1, keepdims=True)
            fallback = diff[rows, idx] / np.maximum(d_k[:, None], 1e-9)
            g_k = np.where(gn > 1e-9, weighted_g / np.maximum(gn, 1e-9), fallback)
        else:
            vecs = diff[rows, idx]
            g_k = np.where(
                d_k[:, None] > 1e-9,
                vecs / np.maximum(d_k[:, None], 1e-9),
                np.array([[1.0, 0.0]], dtype=float),
            )

        d_k = self._apply_shadow_sign(pts, d_k)
        return d_k, g_k


def _patched_points_clearance_and_gradient(points: np.ndarray, scene) -> Tuple[np.ndarray, np.ndarray]:
    if isinstance(scene, (LidarLocalScene, UnifiedGazeboWorldScene)):
        return scene.query_clearance_and_gradient(points)
    return _orig_points_clearance_and_gradient(points, scene)


lss.points_clearance_and_gradient = _patched_points_clearance_and_gradient
sim.points_clearance_and_gradient = _patched_points_clearance_and_gradient
apf_mod.points_clearance_and_gradient = _patched_points_clearance_and_gradient


def build_lidar_scene(
    origin: np.ndarray,
    heading: float,
    scan_msg: Optional[LaserScan],
    smooth_normals: bool = True,
    normal_sharpness: float = 65.0,
) -> LidarLocalScene:
    if scan_msg is None or len(scan_msg.ranges) == 0:
        return LidarLocalScene(
            origin,
            heading,
            np.zeros((0, 2), dtype=float),
            np.zeros(0, dtype=float),
            -math.pi,
            0.01,
            4.5,
            smooth_normals=smooth_normals,
            normal_sharpness=normal_sharpness,
        )
    raw = np.asarray(scan_msg.ranges, dtype=float)
    r_max = float(scan_msg.range_max)
    r_min = max(float(scan_msg.range_min), 0.08)
    n_rays = raw.size
    angles_body = scan_msg.angle_min + np.arange(n_rays, dtype=float) * scan_msg.angle_increment

    valid = np.isfinite(raw) & (raw >= r_min) & (raw < r_max - 0.025)
    if np.any(valid):
        ang_w = heading + angles_body[valid]
        rv = raw[valid]
        hit_pts_all = origin[None, :] + np.column_stack((rv * np.cos(ang_w), rv * np.sin(ang_w)))
        # 1.2-deg subsampling (~300 points, 1 cm spacing at 0.5 m) + K=12 C^inf Boltzmann kernel
        # guarantees <3 ms real-time 20 Hz execution even during 8-robot complete-clique clusters
        hit_pts = hit_pts_all[::2] if hit_pts_all.shape[0] > 300 else hit_pts_all
    else:
        hit_pts = np.zeros((0, 2), dtype=float)

    clean_r = np.where(np.isfinite(raw) & (raw >= r_min), np.minimum(raw, r_max), r_max)
    padded = np.concatenate(([clean_r[-1]], clean_r, [clean_r[0]]))
    ranges_max3 = np.maximum(np.maximum(padded[:-2], padded[1:-1]), padded[2:])
    return LidarLocalScene(
        origin=origin,
        heading=heading,
        hit_points=hit_pts,
        ranges_max3=ranges_max3,
        angle_min=float(scan_msg.angle_min),
        angle_increment=float(scan_msg.angle_increment),
        range_max=r_max,
        smooth_normals=smooth_normals,
        normal_sharpness=normal_sharpness,
    )


def compute_legacy_decentralized_lgg(
    adjacency: np.ndarray,
    measured_distance: np.ndarray,
    measured_clearance: np.ndarray,
    active: Sequence[bool],
    cfg: Config,
    observed_position: np.ndarray,
    per_robot_scenes: Sequence,
    observer_origins: np.ndarray,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Legacy LGG weights (with chi_r * chi_l on transport) for baseline A/B comparison."""
    n = adjacency.shape[0]
    stress = np.full((n, n), np.inf, dtype=float)
    for i in range(n):
        if not active[i]:
            continue
        for j in range(n):
            if i == j or not adjacency[i, j] or not active[j]:
                continue
            stress[i, j] = sim._edge_stress(float(measured_distance[i, j]), float(measured_clearance[i, j]), cfg)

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
            chi_r = sim.smooth_step((cfg.sensing_range - float(measured_distance[i, j])) / max(cfg.distance_buffer, 1e-4))
            chi_l = sim.smooth_step((float(measured_clearance[i, j]) - cfg.los_margin) / max(cfg.clearance_buffer, 1e-4))
            gate = max(1e-3, chi_r * chi_l)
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
                            b_clear = sim._local_bridge_clearance(origin_i, p_m, p_j, scene_i, cfg)
                            if b_clear < cfg.los_margin + cfg.witness_clearance_buffer:
                                bridge_cache[pair_key] = np.inf
                            else:
                                bridge_cache[pair_key] = sim._edge_stress(b_dist, b_clear, cfg)
                bridge_edge_stress = bridge_cache[pair_key]
                if not math.isfinite(bridge_edge_stress):
                    continue
                bridge = sim.smooth_max(stress[i, m], bridge_edge_stress, cfg.stress_sharpness)
                phi = sim.smooth_step((stress[i, j] - bridge - cfg.witness_margin) / cfg.witness_transition)
                phi *= sim.smooth_step((cfg.witness_safe_stress - bridge) / cfg.witness_transition)
                wit_prod *= (1.0 - phi)
            directed_transport[i, j] = gate * wit_prod
            directed_witness[i, j] = wit_prod
    sym = 0.5 * (directed_transport + directed_transport.T)
    return directed_transport, directed_witness, sym


def publish_rviz_map(pub: rospy.Publisher, map_source) -> None:
    occ = getattr(map_source, "occ_grid", None)
    if occ is None:
        occ = getattr(map_source, "occupancy", None)
    if occ is None or isinstance(occ, bool):
        return
    res = getattr(map_source, "grid_resolution", None) or getattr(map_source, "map_resolution", 0.05)
    origin = getattr(map_source, "grid_origin", None) or getattr(map_source, "map_origin", (0.0, 0.0))
    msg = OccupancyGrid()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "map"
    height, width = occ.shape
    msg.info.resolution = float(res)
    msg.info.width = width
    msg.info.height = height
    msg.info.origin.position.x = float(origin[0])
    msg.info.origin.position.y = float(origin[1])
    msg.info.origin.orientation.w = 1.0
    occ_ros = np.flipud(occ)
    msg.data = np.where(occ_ros, 100, 0).ravel().tolist()
    pub.publish(msg)


def publish_rviz_markers(
    pub: rospy.Publisher,
    pos: np.ndarray,
    mode: Sequence[int],
    adj: np.ndarray,
    lgg_sym: np.ndarray,
    path_cov: np.ndarray,
    path_ret: np.ndarray,
    cfg: Config,
) -> None:
    if pub.get_num_connections() == 0:
        return
    now = rospy.Time.now()
    arr = MarkerArray()

    m_cov = Marker()
    m_cov.header.frame_id = "map"
    m_cov.header.stamp = now
    m_cov.ns = "leader_patrol_route"
    m_cov.id = 0
    m_cov.type = Marker.LINE_STRIP
    m_cov.action = Marker.ADD
    m_cov.scale.x = 0.03
    m_cov.color = ColorRGBA(0.20, 0.50, 0.95, 0.45)
    m_cov.pose.orientation.w = 1.0
    m_cov.points = [Point(x=float(p[0]), y=float(p[1]), z=0.02) for p in path_cov[::6]]
    arr.markers.append(m_cov)

    m_lgg = Marker()
    m_lgg.header.frame_id = "map"
    m_lgg.header.stamp = now
    m_lgg.ns = "smooth_lgg_edges"
    m_lgg.id = 1
    m_lgg.type = Marker.LINE_LIST
    m_lgg.action = Marker.ADD
    m_lgg.scale.x = 0.045
    m_lgg.pose.orientation.w = 1.0

    m_rel = Marker()
    m_rel.header.frame_id = "map"
    m_rel.header.stamp = now
    m_rel.ns = "released_los_chords"
    m_rel.id = 2
    m_rel.type = Marker.LINE_LIST
    m_rel.action = Marker.ADD
    m_rel.scale.x = 0.02
    m_rel.pose.orientation.w = 1.0

    n = pos.shape[0]
    for i in range(n):
        for j in range(i + 1, n):
            if mode[i] != ACTIVE or mode[j] != ACTIVE or not adj[i, j]:
                continue
            pi = Point(x=float(pos[i, 0]), y=float(pos[i, 1]), z=0.14)
            pj = Point(x=float(pos[j, 0]), y=float(pos[j, 1]), z=0.14)
            w = float(lgg_sym[i, j])
            if w > 0.05:
                m_lgg.points.extend([pi, pj])
                c = ColorRGBA(0.08, 0.78, 0.32, float(np.clip(0.35 + 0.65 * w, 0.35, 1.0)))
                m_lgg.colors.extend([c, c])
            else:
                m_rel.points.extend([pi, pj])
                c = ColorRGBA(0.55, 0.55, 0.58, 0.45)
                m_rel.colors.extend([c, c])

    arr.markers.extend([m_lgg, m_rel])

    for i in range(n):
        ms = Marker()
        ms.header.frame_id = "map"
        ms.header.stamp = now
        ms.ns = "robot_status"
        ms.id = 10 + i
        ms.type = Marker.CYLINDER
        ms.action = Marker.ADD
        ms.pose.position.x = float(pos[i, 0])
        ms.pose.position.y = float(pos[i, 1])
        ms.pose.position.z = 0.008
        ms.pose.orientation.w = 1.0
        ms.scale.x = 2.8 * cfg.body_radius
        ms.scale.y = 2.8 * cfg.body_radius
        ms.scale.z = 0.012
        if i == 0:
            ms.color = ColorRGBA(0.12, 0.42, 0.96, 0.55)
        elif mode[i] == ACTIVE:
            ms.color = ColorRGBA(0.10, 0.76, 0.36, 0.55)
        else:
            ms.color = ColorRGBA(0.95, 0.55, 0.10, 0.55)
        arr.markers.append(ms)

    pub.publish(arr)


def _compute_longest_bout_s(mask: np.ndarray, times: np.ndarray) -> float:
    if mask.size == 0 or not np.any(mask):
        return 0.0
    best = 0.0
    start_t = None
    for k, flag in enumerate(mask):
        if flag and start_t is None:
            start_t = float(times[k])
        elif not flag and start_t is not None:
            best = max(best, float(times[k]) - start_t)
            start_t = None
    if start_t is not None:
        best = max(best, float(times[-1]) - start_t)
    return float(best)


class GazeboLOSRetrievalController:
    def __init__(self) -> None:
        self.scene_name = rospy.get_param("~scene", "office")
        self.seed = int(rospy.get_param("~seed", 0))
        self.constrained = bool(rospy.get_param("~constrained", True))
        self.controller_mode = str(rospy.get_param("~controller_mode", "refined")).strip().lower()
        self.num_robots_param = int(rospy.get_param("~num_robots", 0))
        self.control_dt = float(rospy.get_param("~control_dt", 0.05))
        self.auto_shutdown = bool(rospy.get_param("~auto_shutdown", True))
        self.output_tag_suffix = str(rospy.get_param("~tag_suffix", "")).strip()
        default_out = str(GAZEBO_SIM_DIR / "results")
        self.output_dir = Path(rospy.get_param("~output_dir", default_out))
        self.output_dir.mkdir(parents=True, exist_ok=True)

        self.scene, self.gz_world_scene, self.cfg, _ = build_benchmark_scene_and_config(
            self.scene_name,
            control_dt=self.control_dt,
            controller_mode=self.controller_mode,
            fast_world=False,
            num_robots=self.num_robots_param,
        )
        self.is_refined = (self.controller_mode == "refined")
        self.is_apf_los = (self.controller_mode == "apf_los")
        self.apf_params = APFLOSParams()
        self.n = self.scene.starts.shape[0]
        self.rng = np.random.default_rng(self.seed)

        self.lock = threading.Lock()
        self.odom_pos = np.zeros((self.n, 2), dtype=float)
        self.odom_yaw = np.zeros(self.n, dtype=float)
        self.odom_vel = np.zeros((self.n, 2), dtype=float)
        self.odom_speed = np.zeros(self.n, dtype=float)
        self.odom_omega = np.zeros(self.n, dtype=float)
        self.odom_ready = np.zeros(self.n, dtype=bool)

        self.scans: List[Optional[LaserScan]] = [None] * self.n
        self.scan_ready = np.zeros(self.n, dtype=bool)

        self.gt_pos = self.scene.starts.copy()
        self.gt_yaw = np.zeros(self.n, dtype=float)
        self.gt_vel = np.zeros((self.n, 2), dtype=float)
        self.gt_omega = np.zeros(self.n, dtype=float)
        self.gt_ready = False

        self.cmd_pubs = [
            rospy.Publisher(f"/robot_{i}/cmd_vel", Twist, queue_size=1)
            for i in range(self.n)
        ]
        self.marker_pub = rospy.Publisher("/los_retrieval/markers", MarkerArray, queue_size=1)
        self.map_pub = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)

        for i in range(self.n):
            rospy.Subscriber(f"/robot_{i}/odom", Odometry, self._make_odom_cb(i), queue_size=1)
            rospy.Subscriber(f"/robot_{i}/scan", LaserScan, self._make_scan_cb(i), queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self._model_states_cb, queue_size=1)

    def _make_odom_cb(self, idx: int):
        def _cb(msg: Odometry) -> None:
            p = msg.pose.pose.position
            yaw = quat_to_yaw(msg.pose.pose.orientation)
            vx_b = float(msg.twist.twist.linear.x)
            vy_b = float(msg.twist.twist.linear.y)
            wz = float(msg.twist.twist.angular.z)
            speed_planar = math.hypot(vx_b, vy_b)
            c, s = math.cos(yaw), math.sin(yaw)
            if abs(vy_b) > 0.05 and abs(vx_b * s - vy_b * c) < 0.08:
                vel_w = np.array([vx_b, vy_b], dtype=float)
                signed_v = float(vx_b * c + vy_b * s)
            else:
                signed_v = vx_b
                vel_w = np.array([vx_b * c, vx_b * s], dtype=float)
            with self.lock:
                self.odom_pos[idx, 0] = float(p.x)
                self.odom_pos[idx, 1] = float(p.y)
                self.odom_yaw[idx] = yaw
                self.odom_vel[idx] = vel_w
                self.odom_speed[idx] = signed_v if abs(signed_v) <= speed_planar + 0.05 else speed_planar
                self.odom_omega[idx] = wz
                self.odom_ready[idx] = True
        return _cb

    def _make_scan_cb(self, idx: int):
        def _cb(msg: LaserScan) -> None:
            with self.lock:
                self.scans[idx] = msg
                self.scan_ready[idx] = True
        return _cb

    def _model_states_cb(self, msg: ModelStates) -> None:
        name_to_idx = {name: k for k, name in enumerate(msg.name)}
        found = 0
        with self.lock:
            for i in range(self.n):
                key = f"robot_{i}"
                if key in name_to_idx:
                    k = name_to_idx[key]
                    pose = msg.pose[k]
                    twist = msg.twist[k]
                    self.gt_pos[i, 0] = float(pose.position.x)
                    self.gt_pos[i, 1] = float(pose.position.y)
                    self.gt_yaw[i] = quat_to_yaw(pose.orientation)
                    self.gt_vel[i, 0] = float(twist.linear.x)
                    self.gt_vel[i, 1] = float(twist.linear.y)
                    self.gt_omega[i] = float(twist.angular.z)
                    found += 1
            if found == self.n:
                self.gt_ready = True

    def send_cmd(self, idx: int, v: float, omega: float) -> None:
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(omega)
        self.cmd_pubs[idx].publish(msg)

    def stop_all(self) -> None:
        for i in range(self.n):
            self.send_cmd(i, 0.0, 0.0)

    def run(self) -> None:
        publish_rviz_map(self.map_pub, self.gz_world_scene)
        rospy.loginfo(
            "Waiting for all %d Gazebo robots (scene=%s, mode=%s)...",
            self.n,
            self.scene_name,
            self.controller_mode,
        )
        while not rospy.is_shutdown():
            with self.lock:
                ready = bool(np.all(self.odom_ready) and np.all(self.scan_ready) and self.gt_ready)
            if ready and rospy.Time.now().to_sec() > 0.0:
                break
            rospy.sleep(0.05)

        if rospy.is_shutdown():
            return

        # Offline Leader route synthesis (Leader only; Followers strictly map-free)
        leader_route = leader_global_plan(self.scene, self.cfg)
        return_route_raw = (
            np.asarray(self.scene.return_waypoints, dtype=float).copy()
            if (self.cfg.leader_has_global_map and self.scene.return_waypoints is not None)
            else leader_route[::-1]
        )
        path_coverage = polyline_sample(leader_route, spacing=0.025)
        path_return = polyline_sample(return_route_raw, spacing=0.025)

        mode = [ACTIVE] + [WAIT] * (self.n - 1)
        discovery_times: Dict[int, float] = {}
        activation_events = []

        observer_position = np.zeros((self.n, self.n, 2), dtype=float)
        observer_velocity = np.zeros((self.n, self.n, 2), dtype=float)
        observer_initialized = np.zeros((self.n, self.n), dtype=bool)

        leader_path_index = 0
        previous_returning = False
        patrol_switch_time: Optional[float] = None
        leader_arrival_time: Optional[float] = None

        graph_cfg = type("GraphCfg", (), {
            "sensing_range": self.cfg.sensing_range,
            "los_margin": self.cfg.los_margin,
        })()

        history: Dict[str, List] = {key: [] for key in [
            "time", "position", "heading", "velocity", "actual_omega", "mode",
            "cmd_speed", "cmd_omega", "actual_speed", "speed_tracking_rmse",
            "root_connected", "lgg_connected", "comp_mismatch", "active_count",
            "formation_free_diameter", "min_los", "min_clearance",
            "min_body_clearance", "min_hull_clearance",
            "min_robot_clearance", "min_hull_robot_clearance",
            "qp_feasible", "qp_violation", "leader_phase",
            "observer_position_error", "observer_velocity_error",
        ]}

        t0_sim = rospy.Time.now().to_sec()
        last_sim_t = t0_sim
        step_count = 0
        lidar_beta = float(getattr(self.cfg, "lidar_normal_sharpness", 65.0))

        rospy.loginfo(
            "Gazebo physics closed-loop mission STARTED: scene=%s, mode=%s, N=%d, horizon=%.1fs",
            self.scene_name,
            self.controller_mode,
            self.n,
            self.cfg.total_horizon,
        )

        while not rospy.is_shutdown():
            now_sim = rospy.Time.now().to_sec()
            mission_t = now_sim - t0_sim
            if mission_t >= self.cfg.total_horizon:
                break

            # Clean early finish 16s after Leader arrives back at recovery base in auto_shutdown mode
            if (
                self.auto_shutdown
                and leader_arrival_time is not None
                and (mission_t - leader_arrival_time) >= 16.0
            ):
                break

            dt_actual = now_sim - last_sim_t
            if step_count > 0 and dt_actual < self.cfg.dt * 0.92:
                time.sleep(0.001)
                continue
            dt_step = float(np.clip(dt_actual if step_count > 0 else self.cfg.dt, 0.01, 0.20))
            last_sim_t = now_sim

            with self.lock:
                pos_odom = self.odom_pos.copy()
                yaw_odom = self.odom_yaw.copy()
                vel_odom = self.odom_vel.copy()
                scans_snap = list(self.scans)
                pos_gt = self.gt_pos.copy()
                vel_gt = self.gt_vel.copy()
                omega_gt = self.gt_omega.copy()

            # Per-robot local obstacle view strictly from each robot's own Gazebo 360-deg LaserScan
            per_robot_scenes: List = [
                build_lidar_scene(
                    pos_odom[i],
                    yaw_odom[i],
                    scans_snap[i],
                    smooth_normals=self.is_refined,
                    normal_sharpness=lidar_beta,
                )
                for i in range(self.n)
            ]

            dist_to_patrol_end = float(np.linalg.norm(pos_odom[0] - path_coverage[-1]))
            patrol_endpoint_reached = (
                leader_path_index >= len(path_coverage) - 18 and dist_to_patrol_end <= 0.45
            )
            if self.is_refined:
                returning = previous_returning or patrol_endpoint_reached or (
                    mission_t >= self.cfg.coverage_horizon + 30.0
                )
            else:
                returning = previous_returning or (
                    mission_t >= self.cfg.coverage_horizon and patrol_endpoint_reached
                ) or (mission_t >= self.cfg.coverage_horizon + 35.0)

            path = path_return if returning else path_coverage
            if returning and not previous_returning:
                patrol_switch_time = mission_t
                if patrol_endpoint_reached and float(np.linalg.norm(path_return[0] - pos_odom[0])) <= 0.65:
                    leader_path_index = 0
                else:
                    dists_ret = np.linalg.norm(path_return - pos_odom[0][None, :], axis=1)
                    order = np.argsort(dists_ret)
                    chosen_idx = int(order[0])
                    for cand_idx in order[:64]:
                        ci = int(cand_idx)
                        if dists_ret[ci] < 0.15 or (
                            segment_clearance(pos_odom[0], path_return[ci], per_robot_scenes[0])
                            >= self.cfg.body_radius + self.cfg.obstacle_buffer
                        ):
                            chosen_idx = ci
                            break
                    leader_path_index = chosen_idx
                rospy.loginfo(
                    "[t=%.1fs] Leader switching to RETURN route (discovered %d/%d followers)",
                    mission_t,
                    len(discovery_times),
                    self.n - 1,
                )
            previous_returning = returning

            if (
                returning
                and leader_arrival_time is None
                and leader_path_index >= len(path_return) - 16
                and float(np.linalg.norm(pos_gt[0] - path_return[-1])) <= 0.15
            ):
                leader_arrival_time = mission_t
                rospy.loginfo("[t=%.1fs] Leader arrived at recovery base!", mission_t)

            # 1. Physical optical LOS channel in the true Gazebo 3D world & opportunistic activation
            adjacency, true_clearance, true_distance = information_graph(pos_gt, self.gz_world_scene, graph_cfg)
            active_snapshot = [m == ACTIVE for m in mode]
            changed = True
            while changed:
                changed = False
                for i in range(1, self.n):
                    if mode[i] != WAIT:
                        continue
                    visible_active = [
                        j for j in range(self.n)
                        if j != i
                        and active_snapshot[j]
                        and adjacency[i, j]
                        and true_distance[i, j] <= self.cfg.sensing_range - self.cfg.distance_buffer - self.cfg.lookahead
                        and true_clearance[i, j] >= self.cfg.los_margin + self.cfg.clearance_buffer + self.cfg.lookahead
                    ]
                    if visible_active:
                        mode[i] = ACTIVE
                        active_snapshot[i] = True
                        discovery_times[i] = mission_t
                        activation_events.append((mission_t, i, visible_active))
                        rospy.loginfo(
                            "[t=%.2fs] Follower robot_%d ACTIVATED via LOS contact with %s (%d/%d active)",
                            mission_t,
                            i,
                            visible_active,
                            len(discovery_times),
                            self.n - 1,
                        )
                        changed = True

            # 2. Local noisy range-bearing measurements + live LiDAR segment clearance + URED observer
            observed_position = np.full((self.n, self.n, 2), np.nan, dtype=float)
            observed_velocity = np.full((self.n, self.n, 2), np.nan, dtype=float)
            raw_observed_position = np.full((self.n, self.n, 2), np.nan, dtype=float)
            measured_distance = np.full((self.n, self.n), np.inf, dtype=float)
            measured_clearance = np.full((self.n, self.n), -np.inf, dtype=float)

            for i in range(self.n):
                if not active_snapshot[i]:
                    observer_initialized[i, :] = False
                    continue
                for j in range(self.n):
                    if i == j or not adjacency[i, j]:
                        observer_initialized[i, j] = False
                        continue
                    rel_meas = relative_measurement(i, j, pos_gt, yaw_odom, self.rng, self.cfg)
                    raw_observed_position[i, j] = pos_odom[i] + rel_meas
                    if not observer_initialized[i, j]:
                        observer_position[i, j] = rel_meas
                        observer_velocity[i, j] = (
                            -vel_odom[i] if not active_snapshot[j] else np.zeros(2, dtype=float)
                        )
                        observer_initialized[i, j] = True
                    else:
                        observer_position[i, j], observer_velocity[i, j] = update_relative_observer(
                            observer_position[i, j],
                            observer_velocity[i, j],
                            rel_meas,
                            dt_step,
                            self.cfg,
                        )
                    observed_position[i, j] = pos_odom[i] + observer_position[i, j]
                    observed_velocity[i, j] = vel_odom[i] + observer_velocity[i, j]
                    measured_distance[i, j] = float(np.linalg.norm(observer_position[i, j]))

                    c_min_scan = _fast_segment_min_clearance(
                        pos_odom[i],
                        observed_position[i, j],
                        per_robot_scenes[i],
                        sample_spacing=0.07,
                    )
                    measured_clearance[i, j] = float(max(0.0, c_min_scan))

            # 3. Decentralized Smooth LoS-Gabriel topology reconstruction
            if self.is_refined:
                controller_weights, cbf_witness_weights, _ = compute_witness_decoupled_lgg(
                    adjacency,
                    measured_distance,
                    measured_clearance,
                    active_snapshot,
                    self.cfg,
                    observed_position=observed_position,
                    per_robot_scenes=per_robot_scenes,
                    observer_origins=pos_odom,
                )
            else:
                controller_weights, cbf_witness_weights, _ = compute_legacy_decentralized_lgg(
                    adjacency,
                    measured_distance,
                    measured_clearance,
                    active_snapshot,
                    self.cfg,
                    observed_position=observed_position,
                    per_robot_scenes=per_robot_scenes,
                    observer_origins=pos_odom,
                )

            # 4. Control synthesis for Leader (0) and map-free Followers (1..N-1)
            speeds_cmd = np.zeros(self.n, dtype=float)
            omegas_cmd = np.zeros(self.n, dtype=float)
            qp_ok_all = np.ones(self.n, dtype=bool)
            qp_violation_all = np.zeros(self.n, dtype=float)

            t0_vec = np.array([math.cos(yaw_odom[0]), math.sin(yaw_odom[0])], dtype=float)
            leader_visible_all = [j for j in range(1, self.n) if adjacency[0, j]]

            if self.is_apf_los:
                v0_path, w0_path, _, leader_path_index = leader_velocity(
                    pos_odom[0], yaw_odom[0], path, self.cfg, leader_path_index, scene=per_robot_scenes[0]
                )
                directly_visible_active = [j for j in leader_visible_all if active_snapshot[j]]
                active_follower_exists = any(active_snapshot[j] for j in range(1, self.n))
                if self.constrained:
                    v0_cmd, w0_cmd = compute_apf_los_leader_command(
                        pos_odom[0],
                        yaw_odom[0],
                        v0_path,
                        w0_path,
                        active_follower_exists,
                        directly_visible_active,
                        leader_visible_all,
                        observed_position[0],
                        raw_observed_position[0],
                        per_robot_scenes[0],
                        self.cfg,
                        apf_cfg=self.apf_params,
                    )
                else:
                    v0_cmd = float(np.clip(v0_path, 0.0, self.cfg.max_speed))
                    w0_cmd = float(w0_path)
            elif self.is_refined:
                if self.constrained:
                    v0_cmd, w0_cmd, leader_path_index, qp_ok_0, qp_viol_0 = solve_leader_2d_tube_widening_cbf_qp(
                        pos_odom[0],
                        yaw_odom[0],
                        path,
                        leader_path_index,
                        leader_visible_all,
                        active_snapshot,
                        cbf_witness_weights[0],
                        observed_position[0],
                        raw_observed_position[0],
                        observed_velocity[0],
                        per_robot_scenes[0],
                        self.cfg,  # type: ignore[arg-type]
                    )
                    qp_ok_all[0] = qp_ok_0
                    qp_violation_all[0] = qp_viol_0
                else:
                    v0_path, w0_path, _, leader_path_index = leader_velocity(
                        pos_odom[0], yaw_odom[0], path, self.cfg, leader_path_index, scene=per_robot_scenes[0]
                    )
                    v0_cmd = float(np.clip(v0_path, 0.0, self.cfg.max_speed))
                    w0_cmd = float(w0_path)
            else:
                v0_path, w0_path, _, leader_path_index = leader_velocity(
                    pos_odom[0], yaw_odom[0], path, self.cfg, leader_path_index, scene=per_robot_scenes[0]
                )
                # Legacy baseline leader controller (retained strictly for A/B comparison)
                v0_cmd = float(np.clip(v0_path, 0.0, self.cfg.max_speed))
                w0_cmd = float(w0_path)
                leader_lgg_neighbors = [
                    j for j in leader_visible_all
                    if active_snapshot[j] and cbf_witness_weights[0, j] > self.cfg.lgg_active_threshold
                ]
                active_follower_exists = any(active_snapshot[j] for j in range(1, self.n))
                if self.constrained and active_follower_exists:
                    directly_visible_active = [j for j in leader_visible_all if active_snapshot[j]]
                    if not directly_visible_active:
                        v0_cmd = 0.0
                    else:
                        v0_upper = v0_cmd
                        for j in leader_lgg_neighbors:
                            w_0j = float(np.clip(cbf_witness_weights[0, j], 0.0, 1.0))
                            if w_0j <= self.cfg.lgg_active_threshold:
                                continue
                            p_j = observed_position[0, j]
                            v_j = observed_velocity[0, j]
                            if not np.all(np.isfinite(p_j)):
                                continue
                            rel_0j = pos_odom[0] - p_j
                            d_0j = max(float(np.linalg.norm(rel_0j)), 1e-8)
                            n_0j = rel_0j / d_0j
                            pull_away = float(n_0j @ t0_vec)
                            if pull_away > 0.02:
                                h_r0 = (
                                    self.cfg.sensing_range - self.cfg.distance_buffer - 2.2 * self.cfg.lookahead
                                ) - d_0j
                                s_r = float(
                                    np.clip(h_r0 / max(self.cfg.leader_range_slowdown_margin, 1e-4), 0.0, 1.0)
                                )
                                v0_upper = min(v0_upper, v0_cmd * ((1.0 - w_0j) + w_0j * s_r))
                                rhs_r = (
                                    self.cfg.range_gamma * h_r0
                                    + min(0.0, float(n_0j @ v_j))
                                    + self.cfg.witness_relax_range * (1.0 - w_0j)
                                )
                                v0_upper = min(v0_upper, max(0.0, rhs_r / pull_away))

                            c_soft0, c_min0, grad_0, grad_j, _, _, _ = smooth_segment_geometry(
                                pos_odom[0],
                                p_j,
                                per_robot_scenes[0],
                                sharpness=self.cfg.clearance_sharpness,
                                sample_spacing=0.06,
                            )
                            if c_soft0 < self.cfg.los_cbf_activation:
                                occluding_rate = -float(grad_0 @ t0_vec)
                                if occluding_rate > 0.02:
                                    h_l0 = c_soft0 - (
                                        self.cfg.los_margin + self.cfg.clearance_buffer + 0.7 * self.cfg.lookahead
                                    )
                                    min_creep = 0.12 if c_min0 > (self.cfg.los_margin + 0.055) else 0.0
                                    s_c = float(np.clip(h_l0 / 0.22, min_creep, 1.0))
                                    v0_upper = min(v0_upper, v0_cmd * ((1.0 - w_0j) + w_0j * s_c))
                                    rhs_l = (
                                        self.cfg.los_gamma * h_l0
                                        + min(0.0, float(grad_j @ v_j))
                                        + self.cfg.witness_relax_los * (1.0 - w_0j)
                                    )
                                    if min_creep == 0.0:
                                        v0_upper = min(v0_upper, max(0.0, rhs_l / occluding_rate))

                        for j in leader_visible_all:
                            p_j_raw = raw_observed_position[0, j]
                            if np.all(np.isfinite(p_j_raw)):
                                ahead_vec = p_j_raw - pos_odom[0]
                                d_0j = float(np.linalg.norm(ahead_vec))
                                proj_ahead = float((ahead_vec / max(d_0j, 1e-8)) @ t0_vec)
                                if 1e-6 < d_0j < 0.58 and proj_ahead > 0.50:
                                    v0_upper = min(v0_upper, v0_cmd * float(np.clip((d_0j - 0.27) / 0.31, 0.0, 1.0)))

                        v0_cmd = float(np.clip(v0_upper, 0.0, v0_cmd))

            speeds_cmd[0] = v0_cmd
            omegas_cmd[0] = w0_cmd

            # --- Map-free Followers (robot_1 .. robot_{N-1}) ---
            for i in range(1, self.n):
                if not active_snapshot[i]:
                    speeds_cmd[i] = 0.0
                    omegas_cmd[i] = 0.0
                    continue
                visible_i = [j for j in range(self.n) if j != i and adjacency[i, j]]
                lgg_tr_i = [
                    j for j in visible_i
                    if active_snapshot[j] and controller_weights[i, j] > self.cfg.lgg_active_threshold
                ]
                lgg_cbf_i = [
                    j for j in visible_i
                    if active_snapshot[j] and cbf_witness_weights[i, j] > self.cfg.lgg_active_threshold
                ]
                if not lgg_cbf_i and not visible_i:
                    speeds_cmd[i] = 0.0
                    omegas_cmd[i] = 0.0
                    continue

                if self.is_apf_los:
                    active_nbrs_i = [j for j in visible_i if active_snapshot[j]]
                    vi_cmd, wi_cmd, _, _ = compute_apf_los_follower_command(
                        i,
                        pos_odom[i],
                        yaw_odom[i],
                        vel_odom[i],
                        active_nbrs_i,
                        visible_i,
                        observed_position[i],
                        raw_observed_position[i],
                        observed_velocity[i],
                        per_robot_scenes[i],
                        self.cfg,
                        apf_cfg=self.apf_params,
                    )
                    qp_ok_i, qp_viol_i = True, 0.0
                elif self.is_refined:
                    u_nom_i = compute_smooth_follower_transport(
                        i,
                        pos_odom[i],
                        vel_odom[i],
                        lgg_tr_i,
                        controller_weights[i],
                        visible_i,
                        observed_position[i],
                        raw_observed_position[i],
                        observed_velocity[i],
                        per_robot_scenes[i],
                        self.cfg,  # type: ignore[arg-type]
                    )
                    ti = np.array([math.cos(yaw_odom[i]), math.sin(yaw_odom[i])], dtype=float)
                    qi = pos_odom[i] + self.cfg.lookahead * ti
                    if self.constrained:
                        vi_nom, wi_nom = smooth_nominal_to_body_rates(
                            u_nom_i, yaw_odom[i], self.cfg  # type: ignore[arg-type]
                        )
                        cbfs_i = build_refined_local_cbf_constraints(
                            i,
                            qi,
                            pos_odom[i],
                            lgg_cbf_i,
                            cbf_witness_weights[i],
                            visible_i,
                            observed_position[i],
                            raw_observed_position[i],
                            observed_velocity[i],
                            per_robot_scenes[i],
                            self.cfg,  # type: ignore[arg-type]
                        )
                        vi_cmd, wi_cmd, _, qp_ok_i, qp_viol_i = solve_metric_offset_unicycle_cbf_qp(
                            vi_nom, wi_nom, yaw_odom[i], cbfs_i, self.cfg  # type: ignore[arg-type]
                        )
                    else:
                        vi_cmd, wi_cmd = smooth_nominal_to_body_rates(
                            u_nom_i, yaw_odom[i], self.cfg  # type: ignore[arg-type]
                        )
                        qp_ok_i, qp_viol_i = True, 0.0
                else:
                    u_nom_i = compute_follower_nominal_transport(
                        i,
                        pos_odom[i],
                        vel_odom[i],
                        lgg_cbf_i,
                        controller_weights[i],
                        visible_i,
                        observed_position[i],
                        raw_observed_position[i],
                        observed_velocity[i],
                        per_robot_scenes[i],
                        self.cfg,
                    )
                    ti = np.array([math.cos(yaw_odom[i]), math.sin(yaw_odom[i])], dtype=float)
                    qi = pos_odom[i] + self.cfg.lookahead * ti
                    if self.constrained:
                        vi_nom, wi_nom = nominal_to_body_rates(u_nom_i, yaw_odom[i], self.cfg)
                        cbfs_i = build_refined_local_cbf_constraints(
                            i,
                            qi,
                            pos_odom[i],
                            lgg_cbf_i,
                            cbf_witness_weights[i],
                            visible_i,
                            observed_position[i],
                            raw_observed_position[i],
                            observed_velocity[i],
                            per_robot_scenes[i],
                            self.cfg,  # type: ignore[arg-type]
                        )
                        vi_cmd, wi_cmd, _, qp_ok_i, qp_viol_i = solve_offset_unicycle_cbf_qp(
                            vi_nom, wi_nom, yaw_odom[i], cbfs_i, self.cfg
                        )
                    else:
                        vi_cmd, wi_cmd, _ = center_to_unicycle(u_nom_i, pos_odom[i], yaw_odom[i], self.cfg)
                        qp_ok_i, qp_viol_i = True, 0.0

                speeds_cmd[i] = vi_cmd
                omegas_cmd[i] = wi_cmd
                qp_ok_all[i] = qp_ok_i
                qp_violation_all[i] = qp_viol_i

            for i in range(self.n):
                self.send_cmd(i, speeds_cmd[i], omegas_cmd[i])

            # 5. Certified physical diagnostics evaluated on Gazebo ground-truth poses
            active_indices = [i for i in range(self.n) if mode[i] == ACTIVE]
            active_flags = [m == ACTIVE for m in mode]
            _, true_lgg_sym = compute_lgg_weights(
                adjacency, true_distance, true_clearance, active_flags, self.cfg
            )
            lgg_adj = true_lgg_sym > self.cfg.lgg_active_threshold

            root_connected = False
            if active_indices and active_indices[0] == 0:
                seen = {0}
                queue = [0]
                while queue:
                    curr = queue.pop(0)
                    for nxt in np.flatnonzero(adjacency[curr]):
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
                    for nxt in np.flatnonzero(lgg_adj[curr]):
                        nxt = int(nxt)
                        if nxt in active_indices and nxt not in seen_lgg:
                            seen_lgg.add(nxt)
                            queue_lgg.append(nxt)
                lgg_connected = len(seen_lgg) == len(active_indices)

            comp_mismatch = int(root_connected != lgg_connected)

            if active_indices:
                diameter = float(np.max(true_distance[np.ix_(active_indices, active_indices)]))
                edge_los = [
                    true_clearance[i, j]
                    for i in active_indices
                    for j in active_indices
                    if i < j and adjacency[i, j]
                ]
                min_los = float(min(edge_los)) if edge_los else float("inf")
            else:
                diameter, min_los = 0.0, float("inf")

            min_center_wall = float(np.min(self.gz_world_scene.query_clearance_and_gradient(pos_gt)[0]))
            min_body_margin = min_center_wall - self.cfg.body_radius - self.cfg.obstacle_buffer
            min_hull_wall = min_center_wall - self.cfg.body_radius

            pair_margins = [
                float(np.linalg.norm(pos_gt[i] - pos_gt[j]) - 2.0 * self.cfg.body_radius - self.cfg.collision_buffer)
                for i in active_indices
                for j in active_indices
                if i < j
            ]
            pair_hulls = [
                float(np.linalg.norm(pos_gt[i] - pos_gt[j]) - 2.0 * self.cfg.body_radius)
                for i in active_indices
                for j in active_indices
                if i < j
            ]
            min_robot_margin = min(pair_margins) if pair_margins else float("inf")
            min_hull_robot = min(pair_hulls) if pair_hulls else float("inf")

            observed_pairs = [
                (i, j)
                for i in range(self.n)
                for j in range(self.n)
                if i != j and active_flags[i] and active_flags[j] and adjacency[i, j] and observer_initialized[i, j]
            ]
            if observed_pairs:
                pos_errs = [
                    float(np.linalg.norm(observer_position[i, j] - (pos_gt[j] - pos_gt[i])))
                    for i, j in observed_pairs
                ]
                vel_errs = [
                    float(np.linalg.norm(observer_velocity[i, j] - (vel_gt[j] - vel_gt[i])))
                    for i, j in observed_pairs
                ]
                obs_pos_rmse = float(np.sqrt(np.mean(np.square(pos_errs))))
                obs_vel_rmse = float(np.sqrt(np.mean(np.square(vel_errs))))
            else:
                obs_pos_rmse, obs_vel_rmse = 0.0, 0.0

            gt_speeds = np.linalg.norm(vel_gt, axis=1)
            active_mask = np.array(active_flags, dtype=bool)
            speed_lag_rmse = float(
                np.sqrt(np.mean(np.square(np.abs(speeds_cmd[active_mask]) - gt_speeds[active_mask])))
            )

            history["time"].append(mission_t)
            history["position"].append(pos_gt.copy())
            history["heading"].append(yaw_odom.copy())
            history["velocity"].append(vel_gt.copy())
            history["actual_omega"].append(omega_gt.copy())
            history["mode"].append(list(mode))
            history["cmd_speed"].append(speeds_cmd.copy())
            history["cmd_omega"].append(omegas_cmd.copy())
            history["actual_speed"].append(gt_speeds.copy())
            history["speed_tracking_rmse"].append(speed_lag_rmse)
            history["root_connected"].append(root_connected)
            history["lgg_connected"].append(lgg_connected)
            history["comp_mismatch"].append(comp_mismatch)
            history["active_count"].append(len(active_indices))
            history["formation_free_diameter"].append(diameter)
            history["min_los"].append(min_los)
            history["min_clearance"].append(min_center_wall)
            history["min_body_clearance"].append(min_body_margin)
            history["min_hull_clearance"].append(min_hull_wall)
            history["min_robot_clearance"].append(min_robot_margin)
            history["min_hull_robot_clearance"].append(min_hull_robot)
            history["qp_feasible"].append(bool(np.all(qp_ok_all[1:])) if self.n > 1 else True)
            history["qp_violation"].append(float(np.max(qp_violation_all[1:])) if self.n > 1 else 0.0)
            history["leader_phase"].append(returning)
            history["observer_position_error"].append(obs_pos_rmse)
            history["observer_velocity_error"].append(obs_vel_rmse)

            if step_count % 3 == 0:
                publish_rviz_markers(
                    self.marker_pub,
                    pos_gt,
                    mode,
                    adjacency,
                    true_lgg_sym,
                    path_coverage,
                    path_return,
                    self.cfg,
                )

            if step_count % 250 == 0:
                rospy.loginfo(
                    "[t=%5.1fs/%3.0fs | %s | %s] active=%d/%d | v0=%.2fm/s | LOS_conn=%s | wall=%+.3fm | rob=%+.3fm | QP=%s",
                    mission_t,
                    self.cfg.total_horizon,
                    self.controller_mode,
                    "RETURN" if returning else "PATROL",
                    len(active_indices),
                    self.n,
                    float(gt_speeds[0]),
                    root_connected,
                    min_hull_wall,
                    min_hull_robot if math.isfinite(min_hull_robot) else 0.0,
                    bool(np.all(qp_ok_all[1:])),
                )

            step_count += 1

        self.stop_all()
        self._save_results(history, discovery_times, activation_events, patrol_switch_time, leader_arrival_time)
        if self.auto_shutdown:
            rospy.signal_shutdown("Gazebo LOS retrieval episode completed.")

    def _save_results(
        self,
        history: Dict[str, List],
        discovery_times: Dict[int, float],
        activation_events: List,
        patrol_switch_time: Optional[float],
        leader_arrival_time: Optional[float],
    ) -> None:
        if not history["time"]:
            rospy.logwarn("No steps recorded; skipping result export.")
            return

        arr_hist = {k: np.asarray(v) for k, v in history.items()}
        times = arr_hist["time"]
        ret_mask = arr_hist["leader_phase"].astype(bool)
        pat_mask = ~ret_mask

        finite_rob_margin = arr_hist["min_robot_clearance"][np.isfinite(arr_hist["min_robot_clearance"])]
        finite_rob_hull = arr_hist["min_hull_robot_clearance"][np.isfinite(arr_hist["min_hull_robot_clearance"])]
        finite_los = arr_hist["min_los"][np.isfinite(arr_hist["min_los"])]

        # Active multi-robot travel window (from first follower activation until Leader arrives back at base)
        t_end_travel = leader_arrival_time if leader_arrival_time is not None else float(times[-1])
        travel_mask = (times <= t_end_travel) & (arr_hist["active_count"] >= 2)
        if not np.any(travel_mask):
            travel_mask = np.ones_like(times, dtype=bool)

        v0_act_travel = arr_hist["actual_speed"][travel_mask, 0]
        v0_cmd_travel = arr_hist["cmd_speed"][travel_mask, 0]
        t_travel = times[travel_mask]
        creep_010_mask = v0_act_travel < 0.10
        creep_012_mask = v0_cmd_travel < 0.12

        # Active follower angular smoothness metrics during travel
        tr_indices = np.where(travel_mask)[0]
        foll_dw_steps: List[float] = []
        foll_omega_sq: List[float] = []
        foll_bang_steps = 0
        foll_active_steps = 0
        modes_arr = arr_hist["mode"]
        cmd_w_arr = arr_hist["cmd_omega"]
        act_w_arr = arr_hist["actual_omega"]
        for k in tr_indices:
            for i in range(1, self.n):
                if modes_arr[k, i] == ACTIVE:
                    foll_active_steps += 1
                    foll_omega_sq.append(float(act_w_arr[k, i] ** 2))
                    if abs(float(cmd_w_arr[k, i])) >= 0.95 * self.cfg.max_omega:
                        foll_bang_steps += 1
                    if k > 0 and modes_arr[k - 1, i] == ACTIVE:
                        foll_dw_steps.append(abs(float(cmd_w_arr[k, i] - cmd_w_arr[k - 1, i])))

        mode_label = (
            self.output_tag_suffix
            if self.output_tag_suffix
            else ("refined" if self.is_refined else ("apf_los" if self.is_apf_los else "legacy"))
        )
        ctrl_suffix = mode_label if self.constrained else "transport_only"
        tag = f"gazebo_{self.scene_name}_seed{self.seed}_{ctrl_suffix}"
        npz_path = self.output_dir / f"{tag}_trajectory.npz"
        json_path = self.output_dir / f"{tag}_summary.json"
        csv_path = self.output_dir / f"{tag}_timeseries.csv"

        np.savez_compressed(npz_path, **arr_hist)

        summary = {
            "simulator": "Gazebo 11 ODE Rigid-Body + 360-deg LiDAR Ray Sensor (ROS Noetic)",
            "scene": self.scene_name,
            "controller_mode": self.controller_mode,
            "controller": f"4module_2d_cbf_qp_{self.controller_mode}" if self.constrained else "transport_only",
            "seed": self.seed,
            "n_robots_total": int(self.n),
            "n_followers": int(self.n - 1),
            "control_dt_target_s": float(self.cfg.dt),
            "steps_executed": int(len(times)),
            "duration_sim_s": float(times[-1]),
            "patrol_switch_time_s": float(patrol_switch_time) if patrol_switch_time is not None else None,
            "leader_arrival_time_s": float(leader_arrival_time) if leader_arrival_time is not None else float(times[-1]),
            "all_discovered": bool(len(discovery_times) == self.n - 1),
            "discovered_count": int(len(discovery_times)),
            "discovery_time_max_s": float(max(discovery_times.values())) if discovery_times else None,
            "discovery_times_per_follower_s": {str(k): float(v) for k, v in sorted(discovery_times.items())},
            "patrol_physical_los_connectivity_pct": float(100.0 * np.mean(arr_hist["root_connected"][pat_mask]))
            if np.any(pat_mask) else 100.0,
            "return_physical_los_connectivity_pct": float(100.0 * np.mean(arr_hist["root_connected"][ret_mask]))
            if np.any(ret_mask) else 0.0,
            "return_smooth_lgg_connectivity_pct": float(100.0 * np.mean(arr_hist["lgg_connected"][ret_mask]))
            if np.any(ret_mask) else 0.0,
            "theorem1_component_mismatch_steps": int(np.sum(arr_hist["comp_mismatch"])),
            "mean_leader_travel_speed_mps": float(np.mean(v0_act_travel)),
            "mean_leader_cmd_travel_speed_mps": float(np.mean(v0_cmd_travel)),
            "leader_creeping_below_0p10_pct": float(100.0 * np.mean(creep_010_mask)),
            "leader_creeping_below_0p12_pct": float(100.0 * np.mean(creep_012_mask)),
            "longest_creeping_bout_below_0p10_s": _compute_longest_bout_s(creep_010_mask, t_travel),
            "follower_cmd_omega_step_diff_mean_rad": float(np.mean(foll_dw_steps)) if foll_dw_steps else 0.0,
            "follower_actual_omega_rms_radps": float(math.sqrt(np.mean(foll_omega_sq))) if foll_omega_sq else 0.0,
            "follower_bang_bang_omega_pct": float(100.0 * foll_bang_steps / max(1, foll_active_steps)),
            "min_los_ray_clearance_m": float(np.min(finite_los)) if finite_los.size else None,
            "min_center_to_wall_m": float(np.min(arr_hist["min_clearance"])),
            "min_certified_body_wall_margin_m": float(np.min(arr_hist["min_body_clearance"])),
            "min_physical_hull_wall_clearance_m": float(np.min(arr_hist["min_hull_clearance"])),
            "wall_collision_free": bool(float(np.min(arr_hist["min_hull_clearance"])) > 0.0),
            "min_certified_inter_robot_margin_m": float(np.min(finite_rob_margin)) if finite_rob_margin.size else None,
            "min_physical_hull_inter_robot_clearance_m": float(np.min(finite_rob_hull)) if finite_rob_hull.size else None,
            "inter_robot_collision_free": bool(
                float(np.min(finite_rob_hull)) > 0.0 if finite_rob_hull.size else True
            ),
            "zero_slack_2d_cbf_qp_feasible_pct": float(100.0 * np.mean(arr_hist["qp_feasible"])),
            "max_qp_slack_residual_mps": float(np.max(arr_hist["qp_violation"])),
            "mean_ured_velocity_rmse_mps": float(np.mean(arr_hist["observer_velocity_error"])),
            "max_ured_position_rmse_m": float(np.max(arr_hist["observer_position_error"])),
            "mean_dynamics_speed_tracking_lag_rmse_mps": float(np.mean(arr_hist["speed_tracking_rmse"])),
            "max_network_diameter_m": float(np.max(arr_hist["formation_free_diameter"])),
            "final_recovery_max_distance_m": float(
                np.max(np.linalg.norm(arr_hist["position"][-1, 1:] - arr_hist["position"][-1, 0], axis=1))
            ) if self.n > 1 else 0.0,
            "leader_return_dist_to_start_m": float(
                np.linalg.norm(arr_hist["position"][-1, 0] - self.scene.starts[0])
            ),
        }

        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(summary, f, indent=2, ensure_ascii=False)

        with open(csv_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow([
                "time_s", "phase", "active_count", "leader_speed_mps", "leader_cmd_speed_mps",
                "root_connected", "lgg_connected", "min_hull_wall_m", "min_body_wall_margin_m",
                "min_hull_robot_m", "min_los_m", "qp_feasible", "qp_violation",
                "ured_vel_rmse", "dyn_speed_lag_rmse",
            ])
            for k in range(len(times)):
                writer.writerow([
                    f"{times[k]:.3f}",
                    "return" if arr_hist["leader_phase"][k] else "patrol",
                    int(arr_hist["active_count"][k]),
                    f"{arr_hist['actual_speed'][k, 0]:.4f}",
                    f"{arr_hist['cmd_speed'][k, 0]:.4f}",
                    int(arr_hist["root_connected"][k]),
                    int(arr_hist["lgg_connected"][k]),
                    f"{arr_hist['min_hull_clearance'][k]:.4f}",
                    f"{arr_hist['min_body_clearance'][k]:.4f}",
                    f"{arr_hist['min_hull_robot_clearance'][k]:.4f}",
                    f"{arr_hist['min_los'][k]:.4f}",
                    int(arr_hist["qp_feasible"][k]),
                    f"{arr_hist['qp_violation'][k]:.5f}",
                    f"{arr_hist['observer_velocity_error'][k]:.4f}",
                    f"{arr_hist['speed_tracking_rmse'][k]:.4f}",
                ])

        rospy.loginfo("=== GAZEBO MISSION COMPLETE: Summary saved to %s ===", json_path)
        rospy.loginfo("%s", json.dumps(summary, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    rospy.init_node("gazebo_los_retrieval_controller", anonymous=False)
    node = GazeboLOSRetrievalController()
    node.run()
