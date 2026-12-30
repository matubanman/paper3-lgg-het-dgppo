"""Independent scene and LOS geometry utilities for the retrieval study.

This module contains only the physical scene representation and local geometric
queries used by the communication-free LOS controller. It has no formation
reference, parent assignment, learned policy, or legacy controller.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence, Tuple

import numpy as np

Array = np.ndarray


@dataclass
class Scene:
    """Static workspace geometry and the leader coverage polyline."""

    name: str
    bounds: Tuple[float, float, float, float]
    obstacles: Array  # rows [xmin, xmax, ymin, ymax]
    waypoints: Array
    starts: Array
    # Optional explicit return route for closed-loop building patrols. When
    # None, the simulator uses ``waypoints[::-1]`` (backward compatible).
    return_waypoints: Array | None = None
    # Optional raster map fields. They are populated for the office-world
    # benchmark and leave the rectangle-based scenes backward compatible.
    occupancy: Array | None = None
    map_resolution: float = 0.0
    map_origin: Tuple[float, float] = (0.0, 0.0)
    signed_clearance: Array | None = None
    _cached_grad_x: Array | None = None
    _cached_grad_y: Array | None = None

    @property
    def goal(self) -> Array:
        return self.waypoints[-1]


def rotation(angle: float) -> Array:
    """Return the planar rotation matrix for ``angle`` radians."""

    c = math.cos(angle)
    s = math.sin(angle)
    return np.array([[c, -s], [s, c]], dtype=float)


def unit(vector: Array, fallback: Array | None = None) -> Array:
    """Normalize a vector and use a deterministic fallback at zero norm."""

    n = float(np.linalg.norm(vector))
    if n < 1e-10:
        return np.array([1.0, 0.0], dtype=float) if fallback is None else np.asarray(fallback, dtype=float)
    return np.asarray(vector, dtype=float) / n


def points_clearance_and_gradient(points: Array, scene: Scene) -> Tuple[Array, Array]:
    """Vectorized signed clearance and outward unit gradient for (M, 2) points."""

    pts = np.atleast_2d(np.asarray(points, dtype=float))
    m = pts.shape[0]

    if scene.occupancy is not None and scene.signed_clearance is not None:
        field = scene.signed_clearance
        resolution = float(scene.map_resolution)
        origin_x, origin_y = scene.map_origin
        height, width = field.shape
        if scene._cached_grad_x is None or scene._cached_grad_y is None:
            gy_grid, gx_grid = np.gradient(field, resolution)
            # Image rows increase downward, so world +y corresponds to -row.
            norms_g = np.hypot(gx_grid, -gy_grid)
            scene._cached_grad_x = np.where(norms_g > 1e-10, gx_grid / np.maximum(norms_g, 1e-10), 1.0)
            scene._cached_grad_y = np.where(norms_g > 1e-10, (-gy_grid) / np.maximum(norms_g, 1e-10), 0.0)

        col_f = (pts[:, 0] - origin_x) / resolution
        row_f = height - 1.0 - (pts[:, 1] - origin_y) / resolution
        rr_c = np.clip(row_f, 0.0, height - 1.0)
        cc_c = np.clip(col_f, 0.0, width - 1.0)
        r0 = np.floor(rr_c).astype(int)
        c0 = np.floor(cc_c).astype(int)
        r1 = np.minimum(r0 + 1, height - 1)
        c1 = np.minimum(c0 + 1, width - 1)
        aa = rr_c - r0
        bb = cc_c - c0
        w00 = (1.0 - aa) * (1.0 - bb)
        w10 = aa * (1.0 - bb)
        w01 = (1.0 - aa) * bb
        w11 = aa * bb

        clearance = w00 * field[r0, c0] + w10 * field[r1, c0] + w01 * field[r0, c1] + w11 * field[r1, c1]
        outside = (col_f < 0.0) | (col_f > width - 1.0) | (row_f < 0.0) | (row_f > height - 1.0)
        if np.any(outside):
            dx = np.minimum(np.abs(col_f[outside]), np.abs(col_f[outside] - (width - 1.0))) * resolution
            dy = np.minimum(np.abs(row_f[outside]), np.abs(row_f[outside] - (height - 1.0))) * resolution
            clearance[outside] = -np.minimum(dx, dy)

        gx_f = scene._cached_grad_x
        gy_f = scene._cached_grad_y
        gx = w00 * gx_f[r0, c0] + w10 * gx_f[r1, c0] + w01 * gx_f[r0, c1] + w11 * gx_f[r1, c1]
        gy = w00 * gy_f[r0, c0] + w10 * gy_f[r1, c0] + w01 * gy_f[r0, c1] + w11 * gy_f[r1, c1]
        inv_n = 1.0 / np.maximum(np.hypot(gx, gy), 1e-10)
        grad = np.column_stack((gx * inv_n, gy * inv_n))
        return clearance, grad

    xmin, xmax, ymin, ymax = map(float, scene.bounds)
    b_dists = np.stack([
        pts[:, 0] - xmin,
        xmax - pts[:, 0],
        pts[:, 1] - ymin,
        ymax - pts[:, 1],
    ], axis=1)
    b_normals = np.array([
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
    ], dtype=float)
    b_idx = np.argmin(b_dists, axis=1)
    clearance = b_dists[np.arange(m), b_idx]
    grad = b_normals[b_idx].copy()

    obstacles = np.asarray(scene.obstacles, dtype=float)
    if obstacles.ndim == 2 and obstacles.shape[0] > 0:
        for obs in obstacles:
            ox0, ox1, oy0, oy1 = map(float, obs)
            x = pts[:, 0]
            y = pts[:, 1]
            in_x = (x >= ox0) & (x <= ox1)
            in_y = (y >= oy0) & (y <= oy1)
            inside = in_x & in_y

            cx = np.clip(x, ox0, ox1)
            cy = np.clip(y, oy0, oy1)
            diff = np.stack([x - cx, y - cy], axis=1)
            dist_out = np.linalg.norm(diff, axis=1)
            obs_c = dist_out.copy()
            obs_g = np.where(
                dist_out[:, None] > 1e-10,
                diff / np.maximum(dist_out[:, None], 1e-10),
                np.array([[1.0, 0.0]]),
            )

            if np.any(inside):
                xi = x[inside]
                yi = y[inside]
                idists = np.stack([xi - ox0, ox1 - xi, yi - oy0, oy1 - yi], axis=1)
                iside = np.argmin(idists, axis=1)
                in_normals = np.array([
                    [-1.0, 0.0],
                    [1.0, 0.0],
                    [0.0, -1.0],
                    [0.0, 1.0],
                ], dtype=float)
                obs_c[inside] = -idists[np.arange(xi.shape[0]), iside]
                obs_g[inside] = in_normals[iside]

            better = obs_c < clearance
            if np.any(better):
                clearance[better] = obs_c[better]
                grad[better] = obs_g[better]

    return clearance, grad


def point_rectangle_clearance(point: Array, obstacle: Sequence[float]) -> Tuple[float, Array]:
    """Signed point-to-axis-aligned-rectangle clearance and closest point."""

    xmin, xmax, ymin, ymax = map(float, obstacle)
    x, y = map(float, point)
    inside_x = xmin <= x <= xmax
    inside_y = ymin <= y <= ymax
    if not inside_x or not inside_y:
        closest = np.array([np.clip(x, xmin, xmax), np.clip(y, ymin, ymax)], dtype=float)
        return float(np.linalg.norm(np.asarray(point, dtype=float) - closest)), closest
    distances = np.array([x - xmin, xmax - x, y - ymin, ymax - y], dtype=float)
    side = int(np.argmin(distances))
    if side == 0:
        closest = np.array([xmin, y], dtype=float)
    elif side == 1:
        closest = np.array([xmax, y], dtype=float)
    elif side == 2:
        closest = np.array([x, ymin], dtype=float)
    else:
        closest = np.array([x, ymax], dtype=float)
    return -float(distances[side]), closest


def point_clearance(point: Array, scene: Scene) -> Tuple[float, Array]:
    """Signed clearance from a point to the workspace boundary and obstacles."""

    if scene.occupancy is not None and scene.signed_clearance is not None:
        return map_point_clearance(point, scene)

    pt = np.asarray(point, dtype=float)
    c_arr, g_arr = points_clearance_and_gradient(pt[None, :], scene)
    c = float(c_arr[0])
    g = g_arr[0]
    closest = pt - c * g
    return c, closest


def map_point_clearance(point: Array, scene: Scene) -> Tuple[float, Array]:
    """Return signed clearance and an outward-gradient proxy on a raster map."""

    pt = np.asarray(point, dtype=float)
    c_arr, g_arr = points_clearance_and_gradient(pt[None, :], scene)
    clearance = float(c_arr[0])
    gradient = g_arr[0]
    closest = pt - 0.05 * gradient
    return clearance, closest


def local_obstacle_measurement(point: Array, scene: Scene,
                               sensing_radius: float) -> Tuple[float, Array]:
    """Return only a nearby obstacle measurement for a local range sensor."""

    pt = np.asarray(point, dtype=float)
    c_arr, g_arr = points_clearance_and_gradient(pt[None, :], scene)
    clearance = float(c_arr[0])
    if clearance > float(sensing_radius):
        return float("inf"), pt
    closest = pt - clearance * g_arr[0]
    return clearance, closest


def segment_clearance(a: Array, b: Array, scene: Scene,
                      sample_spacing: float = 0.04) -> float:
    """Dense conservatively sampled physical clearance of a LOS segment."""

    pa = np.asarray(a, dtype=float)
    pb = np.asarray(b, dtype=float)
    distance = float(np.linalg.norm(pb - pa))
    samples = max(9, int(math.ceil(distance / max(sample_spacing, 1e-3))) + 1)
    taus = np.linspace(0.0, 1.0, samples)[:, None]
    pts = pa[None, :] + taus * (pb - pa)[None, :]
    clearances, _ = points_clearance_and_gradient(pts, scene)
    return float(np.min(clearances))


def smooth_segment_geometry(
    a: Array,
    b: Array,
    scene: Scene,
    sharpness: float = 70.0,
    sample_spacing: float = 0.04,
    sensing_origin: Array | None = None,
    sensing_radius: float | None = None,
) -> Tuple[float, float, Array, Array, Array, Array, float]:
    """Compute C-infinity soft-min segment clearance, exact endpoint gradients,
    and local occlusion-pivot geometry.

    When ``sensing_origin`` and ``sensing_radius`` are supplied, obstacle
    surfaces outside the observer's local range disk are masked out so that
    map-free followers strictly use local range sensing only.
    """

    pa = np.asarray(a, dtype=float)
    pb = np.asarray(b, dtype=float)
    distance = float(np.linalg.norm(pb - pa))
    samples = max(9, int(math.ceil(distance / max(sample_spacing, 1e-3))) + 1)
    taus = np.linspace(0.0, 1.0, samples)
    pts = pa[None, :] + taus[:, None] * (pb - pa)[None, :]
    d_k, g_k = points_clearance_and_gradient(pts, scene)

    if sensing_origin is not None and sensing_radius is not None:
        origin = np.asarray(sensing_origin, dtype=float)
        boundary_pts = pts - d_k[:, None] * g_k
        dist_to_boundary = np.linalg.norm(boundary_pts - origin[None, :], axis=1)
        unseen = dist_to_boundary > float(sensing_radius)
        if np.any(unseen):
            d_k = np.where(unseen, np.maximum(d_k, float(sensing_radius)), d_k)

    d_min = float(np.min(d_k))
    beta = float(max(sharpness, 1.0))
    weights_raw = np.exp(-beta * (d_k - d_min))
    weight_sum = float(np.sum(weights_raw))
    theta = weights_raw / max(weight_sum, 1e-15)
    # Strict smooth lower approximation: c_soft <= d_min everywhere, C-infinity.
    c_soft = float(d_min - math.log(max(weight_sum, 1.0)) / beta)

    grad_a = np.sum((theta * (1.0 - taus))[:, None] * g_k, axis=0)
    grad_b = np.sum((theta * taus)[:, None] * g_k, axis=0)
    boundary_pts = pts - d_k[:, None] * g_k
    occlusion_point = np.sum(theta[:, None] * boundary_pts, axis=0)
    occlusion_normal = unit(np.sum(theta[:, None] * g_k, axis=0), np.array([1.0, 0.0]))
    tau_star = float(np.sum(theta * taus))
    return c_soft, d_min, grad_a, grad_b, occlusion_point, occlusion_normal, tau_star


def polyline_sample(waypoints: Array, spacing: float = 0.02) -> Array:
    """Sample a waypoint polyline at approximately uniform arc-length spacing."""

    waypoints = np.asarray(waypoints, dtype=float)
    points = [waypoints[0].copy()]
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        length = float(np.linalg.norm(b - a))
        count = max(1, int(math.ceil(length / max(spacing, 1e-6))))
        for fraction in np.linspace(0.0, 1.0, count + 1)[1:]:
            points.append(np.asarray(a + fraction * (b - a), dtype=float))
    return np.asarray(points)


def information_graph(position: Array, scene: Scene, cfg) -> Tuple[Array, Array, Array]:
    """Build the physical undirected LOS graph from dense segment geometry."""

    pos = np.asarray(position, dtype=float)
    n = pos.shape[0]
    diff = pos[:, None, :] - pos[None, :, :]
    distance = np.linalg.norm(diff, axis=2)
    adjacency = np.zeros((n, n), dtype=bool)
    clearance = np.full((n, n), -np.inf, dtype=float)

    no_interior_obstacles = (
        scene.occupancy is None
        and (scene.obstacles is None or len(scene.obstacles) == 0)
    )
    if no_interior_obstacles:
        pt_clearances, _ = points_clearance_and_gradient(pos, scene)
        # In a convex rectangular workspace without interior obstacles, a line
        # segment's minimum distance to the outer boundary occurs at its endpoints.
        for i in range(n):
            for j in range(i + 1, n):
                c_ij = float(min(pt_clearances[i], pt_clearances[j]))
                clearance[i, j] = clearance[j, i] = c_ij
                if distance[i, j] <= cfg.sensing_range and c_ij >= cfg.los_margin:
                    adjacency[i, j] = adjacency[j, i] = True
        return adjacency, clearance, distance

    for i in range(n):
        for j in range(i + 1, n):
            d_ij = float(distance[i, j])
            if d_ij > float(cfg.sensing_range):
                continue
            c_ij = segment_clearance(pos[i], pos[j], scene)
            clearance[i, j] = clearance[j, i] = c_ij
            if c_ij >= cfg.los_margin:
                adjacency[i, j] = adjacency[j, i] = True
    return adjacency, clearance, distance
