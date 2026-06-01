"""Steer function: limit a candidate step to length delta."""
from __future__ import annotations
import numpy as np


def steer(x_from: np.ndarray, x_to: np.ndarray, delta: float) -> np.ndarray:
    """Move from ``x_from`` toward ``x_to`` by at most ``delta`` distance.

    Returns a copy of ``x_to`` if the distance is within ``delta``,
    otherwise returns the point on the line at distance ``delta``.
    """
    x_from = np.asarray(x_from, dtype=float)
    x_to = np.asarray(x_to, dtype=float)
    direction = x_to - x_from
    dist = float(np.linalg.norm(direction))
    if dist <= delta:
        return x_to.copy()
    return x_from + direction / dist * delta
