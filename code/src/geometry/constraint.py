"""Constraint module: enforce maximum path deflection angle.

Implements Algorithm 4 of the CP-QRRT* paper. If the angle between the
candidate direction (x_new - x_near) and the parent direction exceeds
``phi_max``, the candidate is rotated to exactly the boundary angle.
"""
from __future__ import annotations
import numpy as np
from typing import Optional
from ..core.node import Node
from ..maps.base import Map


def _angle_between(a: np.ndarray, b: np.ndarray) -> float:
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-12 or nb < 1e-12:
        return 0.0
    cos = float(np.dot(a, b) / (na * nb))
    return float(np.degrees(np.arccos(np.clip(cos, -1.0, 1.0))))


def is_deflection_allowed(
    grandparent_pos: np.ndarray,
    parent_pos: np.ndarray,
    child_pos: np.ndarray,
    phi_max_deg: float,
) -> bool:
    """True if grandparent->parent->child stays within the deflection limit."""
    d_near = parent_pos - grandparent_pos
    d_new = child_pos - parent_pos
    return _angle_between(d_new, d_near) <= phi_max_deg + 1e-9


def _rotate_toward(d_near: np.ndarray, d_new: np.ndarray, phi: float, sign: int) -> np.ndarray:
    """Rotate d_near by sign*phi in the plane spanned by (d_near, d_new).

    Uses Rodrigues formula for any dimension.
    """
    n = d_near / max(np.linalg.norm(d_near), 1e-12)
    proj = np.dot(d_new, n) * n
    perp = d_new - proj
    perp_norm = np.linalg.norm(perp)
    if perp_norm < 1e-12:
        cos_p = np.cos(sign * phi)
        return n * cos_p * np.linalg.norm(d_near)
    perp_u = perp / perp_norm
    # Rotate d_near within the local plane spanned by n and perp_u.
    cos_p, sin_p = np.cos(sign * phi), np.sin(sign * phi)
    rotated_n = n * cos_p + perp_u * sin_p
    return rotated_n * np.linalg.norm(d_near)


def apply_constraint(
    x_new: np.ndarray,
    x_near: Node,
    map_: Map,
    phi_max_deg: float,
    delta: float,
) -> Optional[np.ndarray]:
    """Return a constrained x_new (or None if it cannot be made feasible).

    If x_near is the root (no parent), the constraint is trivially satisfied.
    """
    if x_near.parent is None:
        return x_new

    d_new = x_new - x_near.position
    d_near = x_near.position - x_near.parent.position
    angle = _angle_between(d_new, d_near)
    if angle <= phi_max_deg:
        return x_new

    phi = np.radians(phi_max_deg)
    cand_pos = _rotate_toward(d_near, d_new, phi, +1)
    cand_neg = _rotate_toward(d_near, d_new, phi, -1)
    pos_score = _angle_between(cand_pos, d_new)
    neg_score = _angle_between(cand_neg, d_new)
    best = cand_pos if pos_score < neg_score else cand_neg

    # Paper Algorithm 4: x_new = x_near + d_new · δ
    best = best / max(np.linalg.norm(best), 1e-12) * delta
    x_reset = x_near.position + best
    if not map_.is_collision_free(x_near.position, x_reset):
        other = cand_neg if pos_score < neg_score else cand_pos
        other = other / max(np.linalg.norm(other), 1e-12) * delta
        x_reset = x_near.position + other
        if not map_.is_collision_free(x_near.position, x_reset):
            return None
    return x_reset
