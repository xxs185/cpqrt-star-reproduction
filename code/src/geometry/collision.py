"""Collision detection primitives.

Supports 2D and 3D:
  - line segment vs circle (2D)
  - line segment vs cylinder (3D, axis along z)
  - line segment vs axis-aligned box (slab method, any dimension)
  - line segment vs thick line (2D)
"""
from __future__ import annotations
import numpy as np
from typing import Tuple, List


# ----------------------------- 2D --------------------------------------

def line_circle_intersect(
    p1: np.ndarray, p2: np.ndarray, center: np.ndarray, radius: float
) -> bool:
    """True if open segment p1->p2 (2D) intersects a circle (closed disk)."""
    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)
    center = np.asarray(center, dtype=float)
    d = p2 - p1
    f = p1 - center
    a = float(np.dot(d, d))
    b = 2.0 * float(np.dot(f, d))
    c = float(np.dot(f, f)) - radius * radius
    if a < 1e-12:
        return c <= 0
    disc = b * b - 4 * a * c
    if disc < 0:
        return False
    s = float(np.sqrt(disc))
    t1 = (-b - s) / (2 * a)
    t2 = (-b + s) / (2 * a)
    return (0.0 <= t1 <= 1.0) or (0.0 <= t2 <= 1.0) or (t1 < 0.0 and t2 > 1.0)


def point_line_distance_2d(
    p: np.ndarray, a: np.ndarray, b: np.ndarray
) -> float:
    """Perpendicular distance from p to infinite line through a, b (2D)."""
    p = np.asarray(p, dtype=float)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    ab = b - a
    norm = float(np.linalg.norm(ab))
    if norm < 1e-12:
        return float(np.linalg.norm(p - a))
    cross = abs((b[0] - a[0]) * (a[1] - p[1]) - (a[0] - p[0]) * (b[1] - a[1]))
    return cross / norm


def segment_intersects_thick_line(
    p1: np.ndarray,
    p2: np.ndarray,
    line_a: np.ndarray,
    line_b: np.ndarray,
    thickness: float,
    samples: int = 12,
) -> bool:
    """True if open segment p1->p2 comes within ``thickness`` of line_a-line_b.

    Samples BOTH segments and checks pairwise distance, so it handles
    finite line segments correctly (not just infinite lines).
    """
    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)
    line_a = np.asarray(line_a, dtype=float)
    line_b = np.asarray(line_b, dtype=float)
    if p1.shape[0] == 2:
        return _segment_distance_2d(p1, p2, line_a, line_b) <= thickness
    return segment_intersects_thick_segment_3d(p1, p2, line_a, line_b, thickness, samples)


def _segment_distance_2d(
    p1: np.ndarray, p2: np.ndarray, q1: np.ndarray, q2: np.ndarray
) -> float:
    """Exact minimum distance between two finite 2D segments."""
    if _segments_intersect_2d(p1, p2, q1, q2):
        return 0.0
    return min(
        _point_segment_distance_2d(p1, q1, q2),
        _point_segment_distance_2d(p2, q1, q2),
        _point_segment_distance_2d(q1, p1, p2),
        _point_segment_distance_2d(q2, p1, p2),
    )


def _point_segment_distance_2d(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    ab2 = float(ab @ ab)
    if ab2 < 1e-12:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float((p - a) @ ab) / ab2))
    closest = a + t * ab
    return float(np.linalg.norm(p - closest))


def _segments_intersect_2d(
    a: np.ndarray, b: np.ndarray, c: np.ndarray, d: np.ndarray
) -> bool:
    def orient(p: np.ndarray, q: np.ndarray, r: np.ndarray) -> float:
        return float((q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]))

    def on_segment(p: np.ndarray, q: np.ndarray, r: np.ndarray) -> bool:
        return (
            min(p[0], r[0]) - 1e-9 <= q[0] <= max(p[0], r[0]) + 1e-9
            and min(p[1], r[1]) - 1e-9 <= q[1] <= max(p[1], r[1]) + 1e-9
        )

    o1 = orient(a, b, c)
    o2 = orient(a, b, d)
    o3 = orient(c, d, a)
    o4 = orient(c, d, b)
    if o1 * o2 < 0.0 and o3 * o4 < 0.0:
        return True
    if abs(o1) <= 1e-9 and on_segment(a, c, b):
        return True
    if abs(o2) <= 1e-9 and on_segment(a, d, b):
        return True
    if abs(o3) <= 1e-9 and on_segment(c, a, d):
        return True
    if abs(o4) <= 1e-9 and on_segment(c, b, d):
        return True
    return False


def segment_intersects_thick_segment_3d(
    p1: np.ndarray,
    p2: np.ndarray,
    a: np.ndarray,
    b: np.ndarray,
    thickness: float,
    samples: int = 10,
) -> bool:
    """3D: segment p1->p2 vs thick cylinder between a and b (axis = a-b)."""
    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    ab = b - a
    ab_len = float(np.linalg.norm(ab))
    if ab_len < 1e-12:
        return float(np.linalg.norm(p1 - a)) < thickness
    ab_u = ab / ab_len
    for i in range(samples + 1):
        t = i / samples
        p = p1 + t * (p2 - p1)
        # closest point on finite line a-b to p
        ap = p - a
        s = float(np.dot(ap, ab_u))
        s_clipped = max(0.0, min(ab_len, s))
        closest = a + ab_u * s_clipped
        if float(np.linalg.norm(p - closest)) < thickness:
            return True
    return False


# ----------------------------- 3D --------------------------------------

def line_cylinder_intersect(
    p1: np.ndarray,
    p2: np.ndarray,
    center: np.ndarray,
    radius: float,
    z_min: float,
    z_max: float,
) -> bool:
    """True if 3D segment p1->p2 intersects a vertical cylinder (axis=z)."""
    p1_xy, p2_xy, c_xy = np.asarray(p1)[:2], np.asarray(p2)[:2], np.asarray(center)[:2]
    if not line_circle_intersect(p1_xy, p2_xy, c_xy, radius):
        return False
    z1, z2 = float(p1[2]), float(p2[2])
    lo, hi = min(z1, z2), max(z1, z2)
    return hi >= z_min and lo <= z_max


def segment_intersects_box(
    p1: np.ndarray, p2: np.ndarray, box_min: np.ndarray, box_max: np.ndarray
) -> bool:
    """True if open segment p1->p2 intersects an axis-aligned box.

    Uses the slab method; works for any dimension >= 1.
    """
    p1 = np.asarray(p1, dtype=float)
    p2 = np.asarray(p2, dtype=float)
    box_min = np.asarray(box_min, dtype=float)
    box_max = np.asarray(box_max, dtype=float)
    d = p2 - p1
    t_min, t_max = 0.0, 1.0
    for i in range(len(d)):
        if abs(d[i]) < 1e-12:
            if p1[i] < box_min[i] - 1e-9 or p1[i] > box_max[i] + 1e-9:
                return False
        else:
            inv = 1.0 / d[i]
            t1 = (box_min[i] - p1[i]) * inv
            t2 = (box_max[i] - p1[i]) * inv
            if t1 > t2:
                t1, t2 = t2, t1
            t_min = max(t_min, t1)
            t_max = min(t_max, t2)
            if t_min > t_max:
                return False
    return True
