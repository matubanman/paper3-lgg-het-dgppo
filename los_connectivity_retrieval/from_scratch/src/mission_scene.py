"""Independent mission scene for communication-free LOS retrieval."""

from __future__ import annotations

import heapq
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

from los_scene_sim import Scene


def retrieval_scene() -> Scene:
    """Return the scattered-follower coverage and recovery benchmark scene."""

    bounds = (-3.4, 3.2, -3.0, 3.0)
    obstacles = np.asarray([
        (-2.2, -1.8, -1.9, -0.8),
        (-0.9, -0.5, -0.2, 0.8),
        (0.1, 0.5, -1.7, -0.8),
        (1.0, 1.4, 0.1, 0.9),
        (-0.1, 0.3, 1.5, 2.1),
    ], dtype=float)
    coverage = np.asarray([
        (-2.8, -2.5), (-1.6, -2.5), (-1.6, -1.0), (-2.7, -1.0),
        (-2.7, 0.4), (-1.2, 0.4), (-1.2, 1.4), (-2.5, 1.4),
        (-2.5, 2.4), (-0.5, 2.4), (0.8, 2.4), (0.8, 1.2),
        (2.1, 1.2), (2.1, -0.4), (1.2, -0.4), (1.2, -2.1),
        (2.5, -2.1), (2.5, -2.5), (-2.8, -2.5),
    ], dtype=float)
    starts = np.asarray([
        coverage[0],
        (-1.7, -2.15),
        (-1.35, -0.72),
        (-2.45, 0.72),
        (-1.0, 1.75),
        (1.6, 0.72),
        (1.55, -1.62),
    ], dtype=float)
    return Scene("scattered_retrieval", bounds, obstacles, coverage, starts)


def room_retrieval_scene() -> Scene:
    """Return a four-room retrieval benchmark with local LOS bottlenecks."""

    bounds = (-5.0, 5.0, -3.5, 3.5)
    obstacles = np.asarray([
        (-1.15, -0.85, -3.5, -0.62),
        (-1.15, -0.85, 0.62, 3.5),
        (0.85, 1.15, -3.5, -0.62),
        (0.85, 1.15, 0.62, 3.5),
        (-4.50, -2.70, -0.12, 0.12),
        (-1.30, -0.50, -0.12, 0.12),
        (0.50, 2.60, -0.12, 0.12),
        (3.40, 4.50, -0.12, 0.12),
    ], dtype=float)
    coverage = np.asarray([
        (-4.00, -2.70), (-2.00, -2.70), (-2.00, -1.00),
        (-3.30, -1.00), (-3.30, -0.45), (-0.50, -0.45),
        (-0.40, -0.45), (0.40, -0.45), (-0.40, -1.80),
        (0.40, -1.80), (0.40, -0.45), (2.00, -0.45),
        (3.00, -0.45), (3.00, -2.70), (1.40, -2.70),
        (1.40, -0.45), (3.00, -0.45), (3.00, 0.45),
        (4.20, 0.45), (4.20, 2.70), (1.40, 2.70),
        (1.40, 0.45), (0.40, 0.45), (-0.40, 0.45),
        (-0.40, 1.80), (0.40, 1.80), (0.40, 0.45),
        (-2.00, 0.45), (-2.00, 2.70), (-4.20, 2.70),
        (-4.20, 0.45), (-2.00, 0.45), (-2.00, -0.45),
        (-3.00, -0.45),
        (-4.00, -0.45), (-4.00, -2.70),
    ], dtype=float)
    starts = np.asarray([
        (-4.00, -2.70),
        (-3.50, -0.80),
        (-3.60, 2.30),
        (-0.20, -2.30),
        (-0.20, 2.30),
        (2.20, -2.30),
        (4.20, 2.30),
    ], dtype=float)
    return Scene("room_retrieval", bounds, obstacles, coverage, starts)


def office_retrieval_scene(asset_dir: str | Path | None = None) -> Scene:
    """Load the provided office occupancy map with a medial-axis leader route.

    The global occupancy map is used strictly offline on the leader planning
    side to synthesize a high-clearance corridor patrol route that avoids
    razor-tight inner-corner grazing. Followers never receive this map or route.
    """
    if asset_dir is None:
        asset_dir = Path(__file__).resolve().parents[1] / "assets" / "office"
    asset_dir = Path(asset_dir)
    metadata = yaml.safe_load((asset_dir / "office.yaml").read_text(encoding="utf-8"))
    image_path = asset_dir / str(metadata["image"])
    image = np.asarray(Image.open(image_path).convert("L"), dtype=np.uint8)
    resolution = float(metadata["resolution"])
    origin = (float(metadata["origin"][0]), float(metadata["origin"][1]))
    occupancy = image <= 205
    free_distance = distance_transform_edt(~occupancy) * resolution
    occupied_distance = distance_transform_edt(occupancy) * resolution
    signed_clearance = free_distance - 0.5 * resolution
    signed_clearance[occupancy] = -occupied_distance[occupancy] + 0.5 * resolution
    bounds = (
        origin[0],
        origin[0] + image.shape[1] * resolution,
        origin[1],
        origin[1] + image.shape[0] * resolution,
    )

    safe_mask = signed_clearance >= 0.32
    height, width = safe_mask.shape
    safe_rows, safe_cols = np.nonzero(safe_mask)

    def nearest_safe_cell(query: tuple[float, float]) -> tuple[int, int]:
        col = (query[0] - origin[0]) / resolution
        row = height - 1.0 - (query[1] - origin[1]) / resolution
        dist2 = (safe_rows - row) ** 2 + (safe_cols - col) ** 2
        idx = int(np.argmin(dist2))
        return int(safe_rows[idx]), int(safe_cols[idx])

    directions = [
        (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
    ]

    def astar_medial(start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
        queue = [(0.0, start)]
        cost = {start: 0.0}
        predecessor: dict[tuple[int, int], tuple[int, int]] = {}
        while queue:
            _, current = heapq.heappop(queue)
            if current == goal:
                break
            cr, cc = current
            for dr, dc, base_len in directions:
                nr, nc = cr + dr, cc + dc
                if not (0 <= nr < height and 0 <= nc < width and safe_mask[nr, nc]):
                    continue
                nxt = (nr, nc)
                c_val = float(signed_clearance[nr, nc])
                # Clearance-penalized cost biases the leader route toward
                # corridor centerlines and wide outer turns at doorways.
                step_cost = base_len * (1.0 + 0.55 / ((c_val + 0.08) ** 2))
                new_cost = cost[current] + step_cost
                if new_cost < cost.get(nxt, np.inf):
                    cost[nxt] = new_cost
                    predecessor[nxt] = current
                    heuristic = math.hypot(nr - goal[0], nc - goal[1])
                    heapq.heappush(queue, (new_cost + heuristic, nxt))
        if goal != start and goal not in predecessor:
            raise RuntimeError(f"No free-space route between {start} and {goal}")
        route = [goal]
        while route[-1] != start:
            route.append(predecessor[route[-1]])
        return route[::-1]

    def cell_to_world(cell: tuple[int, int]) -> np.ndarray:
        return np.array([
            origin[0] + cell[1] * resolution,
            origin[1] + (height - 1 - cell[0]) * resolution,
        ], dtype=float)

    def world_clearance(pt: np.ndarray) -> float:
        cc = int(np.clip(round((pt[0] - origin[0]) / resolution), 0, width - 1))
        rr = int(np.clip(round(height - 1.0 - (pt[1] - origin[1]) / resolution), 0, height - 1))
        return float(signed_clearance[rr, cc])

    def smooth_medial_polyline(cells: list[tuple[int, int]]) -> np.ndarray:
        pts = np.asarray([cell_to_world(c) for c in cells[::2]] + [cell_to_world(cells[-1])], dtype=float)
        if len(pts) < 4:
            return pts
        for _ in range(6):
            updated = pts.copy()
            for k in range(1, len(pts) - 1):
                candidate = 0.25 * pts[k - 1] + 0.50 * pts[k] + 0.25 * pts[k + 1]
                if world_clearance(candidate) >= min(0.45, world_clearance(pts[k]) - 0.02):
                    updated[k] = candidate
            pts = updated
        # Keep waypoints spaced by at least ~0.25 m
        kept = [pts[0]]
        for pt in pts[1:-1]:
            if float(np.linalg.norm(pt - kept[-1])) >= 0.25:
                kept.append(pt)
        kept.append(pts[-1])
        return np.asarray(kept, dtype=float)

    # Clearance-monotone bottleneck-first building loop (derived purely from
    # static map corridor widths): sweep narrow southeast/east wings first while
    # trailing team is small, then traverse wide north/west halls and return to
    # the recovery room (-10.0, -8.0).
    patrol_anchors = [
        (-10.0, -8.0),
        (-7.4, -9.1),
        (-2.8, -4.8),
        (10.2, -4.8),
        (5.4, -6.8),
        (10.2, -4.8),
        (9.1, -4.2),
        (11.1, -0.1),
        (10.5, 5.1),
        (0.0, 6.8),
        (-6.2, 6.4),
        (-8.3, -0.6),
        (-8.1, -4.7),
    ]
    return_anchors = [
        (-8.1, -4.7),
        (-6.8, -3.2),
        (-3.2, -4.8),
        (-7.4, -9.1),
        (-10.0, -8.0),
    ]

    def build_polyline(anchors: list[tuple[float, float]]) -> np.ndarray:
        cells = [nearest_safe_cell(point) for point in anchors]
        parts: list[np.ndarray] = []
        for start_cell, goal_cell in zip(cells[:-1], cells[1:]):
            seg_pts = smooth_medial_polyline(astar_medial(start_cell, goal_cell))
            parts.append(seg_pts if not parts else seg_pts[1:])
        return np.vstack(parts)

    coverage = build_polyline(patrol_anchors)
    return_route = build_polyline(return_anchors)

    starts = np.asarray([
        coverage[0],
        (-10.0, -5.0),
        (-10.0, 0.0),
        (-6.1, 6.6),
        (0.0, 7.0),
        (10.1, 7.0),
        (13.0, 0.0),
        (5.0, -8.0),
    ], dtype=float)
    return Scene(
        "office_retrieval",
        bounds,
        np.zeros((0, 4), dtype=float),
        coverage,
        starts,
        return_waypoints=return_route,
        occupancy=occupancy,
        map_resolution=resolution,
        map_origin=origin,
        signed_clearance=signed_clearance,
    )
