"""Clustering lidar pour pick accroupi (ground removal + ROI).

Prior caméra (x,y base_link) : on cherche autour de cette pose.
Sans prior fiable → None (la séquence garde J0 défaut / prior cam).
"""
from __future__ import annotations

import math
from collections import defaultdict
from typing import List, Optional, Sequence, Tuple

Point = Tuple[float, float, float]
Cluster = Tuple[float, float, float, int]


def ground_remove(
    points: Sequence[Point],
    *,
    ground_pct: float = 20.0,
    ground_margin: float = 0.06,
    z_max: float = 0.65,
) -> Tuple[List[Point], float]:
    """Enlève le sol ; retourne (points_objets, z_ground)."""
    if len(points) < 8:
        return list(points), 0.0
    zs = sorted(p[2] for p in points)
    idx = int(max(0, min(len(zs) - 1, round((ground_pct / 100.0) * (len(zs) - 1)))))
    z_ground = zs[idx]
    z_lo = z_ground + ground_margin
    return [p for p in points if z_lo <= p[2] <= z_max], z_ground


def filter_roi(
    points: Sequence[Point],
    *,
    x_min: float = 0.12,
    x_max: float = 1.40,
    y_min: float = -1.00,
    y_max: float = 1.00,
    body_radius: float = 0.28,
) -> List[Point]:
    """ROI avant (Y±) hors corps — prior cam élargit / recentre."""
    out = []
    for x, y, z in points:
        if x < x_min or x > x_max:
            continue
        if y < y_min or y > y_max:
            continue
        if math.hypot(x, y) < body_radius:
            continue
        out.append((x, y, z))
    return out


def cluster_xy(
    points: Sequence[Point],
    *,
    grid: float = 0.07,
    min_pts: int = 5,
) -> List[Cluster]:
    """Clusters grille XY → centroïdes (cx, cy, cz, n)."""
    cells = defaultdict(list)
    for x, y, z in points:
        gx = int(math.floor(x / grid))
        gy = int(math.floor(y / grid))
        cells[(gx, gy)].append((x, y, z))
    clusters = []
    for pts in cells.values():
        if len(pts) < min_pts:
            continue
        n = float(len(pts))
        cx = sum(p[0] for p in pts) / n
        cy = sum(p[1] for p in pts) / n
        cz = sum(p[2] for p in pts) / n
        clusters.append((cx, cy, cz, len(pts)))
    return clusters


def pick_best_cluster(
    clusters: Sequence[Cluster],
    *,
    prior_xy: Optional[Tuple[float, float]] = None,
    prefer_y: float = -1.00,
    max_dist: float = 1.50,
    prior_radius: float = 0.90,
    min_height_above_ground: float = 0.04,
    z_ground: float = 0.0,
    prefer_dense: bool = True,
) -> Optional[Cluster]:
    """Côté droit : privilégie gros cluster (sac) ; prior cam = biais soft."""
    best = None
    best_score = 1e9
    for cx, cy, cz, n in clusters:
        if cz < z_ground + min_height_above_ground:
            continue
        # grab D1 = droite
        if cy > -0.15:
            continue
        dist = math.hypot(cx, cy)
        if dist > max_dist or dist < 0.18:
            continue
        if prior_xy is not None:
            d_prior = math.hypot(cx - prior_xy[0], cy - prior_xy[1])
            # soft : pas de coupe dure — le sac Hesai est souvent à y≈-1.0
            # vs prior approach ≈-0.45
            score = d_prior * 0.35
        else:
            score = 0.4 * abs(cy - prefer_y) + 0.2 * dist
        if prefer_dense:
            # gros blob (sac) gagne — n=300 typique Hesai
            score -= 0.004 * min(n, 500)
        if score < best_score:
            best_score = score
            best = (cx, cy, cz, n)
    return best


def detect_pick_object(
    points_base: Sequence[Point],
    *,
    prior_xy: Optional[Tuple[float, float]] = None,
    prior_radius: float = 0.90,
    ground_pct: float = 20.0,
    ground_margin: float = 0.04,
    z_max: float = 0.70,
    x_min: float = 0.12,
    x_max: float = 1.10,
    y_min: float = -1.40,
    y_max: float = -0.15,
    body_radius: float = 0.26,
    grid: float = 0.05,
    min_pts: int = 8,
    prefer_y: float = -1.00,
    max_dist: float = 1.50,
    min_height_above_ground: float = 0.04,
) -> Optional[Cluster]:
    """Hesai : sac = gros cluster à droite (y≈-1). Prior cam = biais soft seulement."""
    roi = filter_roi(
        points_base,
        x_min=x_min,
        x_max=x_max,
        y_min=y_min,
        y_max=y_max,
        body_radius=body_radius,
    )
    above, z_ground = ground_remove(
        roi, ground_pct=ground_pct, ground_margin=ground_margin, z_max=z_max
    )
    clusters = cluster_xy(above, grid=grid, min_pts=min_pts)
    return pick_best_cluster(
        clusters,
        prior_xy=prior_xy,
        prefer_y=prefer_y,
        max_dist=max_dist,
        prior_radius=prior_radius,
        min_height_above_ground=min_height_above_ground,
        z_ground=z_ground,
        prefer_dense=True,
    )


def j0_from_base_xy(
    bx: float,
    by: float,
    *,
    arm_x: float = 0.0,
    arm_y: float = 0.0,
    j0_offset_deg: float = 25.0,
    j0_min: float = -135.0,
    j0_max: float = 135.0,
    j0_min_right: float = 75.0,
) -> float:
    """Azimut objet → J0 (D1 : +90° ≈ droite / Y−).

    Offset + plancher à droite : le atan2 seul (~68°) ne va pas assez loin au grab.
    """
    dx = float(bx) - float(arm_x)
    dy = float(by) - float(arm_y)
    # atan2(-y, x) : droite (y<0) → J0 positif
    j0 = math.degrees(math.atan2(-dy, dx)) + float(j0_offset_deg)
    if by < -0.20:
        j0 = max(j0, float(j0_min_right))
    return max(j0_min, min(j0_max, j0))
