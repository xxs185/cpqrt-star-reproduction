"""Map1 from paper Figure 10(a).

The 2D maps are 800x650. Coordinates below are measured from the extracted
Figure 10 image and keep the start/goal in the wall gaps:
- Top wall y=650, segments x=[40, 160] and [270, 780]
- Bottom wall y=40, segments x=[35, 570] and [670, 780]
- Start (200, 650), Goal (600, 40)
"""
from __future__ import annotations
import numpy as np
from typing import List, Tuple
from .base import Map
from ..geometry.collision import segment_intersects_thick_line, segment_distance_2d


def _segment_distance_2d_public(
    p1: np.ndarray, p2: np.ndarray, q1: np.ndarray, q2: np.ndarray
) -> float:
    """Exact minimum distance between two finite 2D segments."""
    # Simplified: check if segments intersect, then minimum point-to-segment distances
    from ..geometry.collision import _segment_distance_2d as impl
    return impl(p1, p2, q1, q2)


class Map1(Map):
    def __init__(self) -> None:
        super().__init__(
            dim=2,
            bounds=[(0, 800), (0, 650)],
            start=np.array([200, 650]),
            goal=np.array([600, 40]),
            name="Map1",
        )
        self.walls: List[Tuple[np.ndarray, np.ndarray]] = [
            (np.array([40, 650], dtype=float),  np.array([160, 650], dtype=float)),
            (np.array([270, 650], dtype=float), np.array([780, 650], dtype=float)),
            (np.array([35, 40], dtype=float),   np.array([570, 40], dtype=float)),
            (np.array([670, 40], dtype=float),  np.array([780, 40], dtype=float)),
        ]
        self.wall_thickness = 6.0
        # Diagonal wall from Figure 10(a) — reconstructed from extracted paper image
        self.diagonal_start = np.array([700, 0], dtype=float)
        self.diagonal_end = np.array([50, 600], dtype=float)
        self.diagonal_thickness = 6.0
        self.circles: List[Tuple[float, float, float]] = [
            (205, 253, 76),
            (306, 482, 22),
            (535, 247, 25),
            (629, 483, 66),
        ]

    def is_collision_free(self, p1: np.ndarray, p2: np.ndarray) -> bool:
        p1 = np.asarray(p1, dtype=float)
        p2 = np.asarray(p2, dtype=float)
        if not (self.is_in_bounds(p1) and self.is_in_bounds(p2)):
            return False
        for (a, b) in self.walls:
            if segment_intersects_thick_line(p1, p2, a, b, self.wall_thickness):
                return False
        if segment_intersects_thick_line(
            p1, p2, self.diagonal_start, self.diagonal_end, self.diagonal_thickness
        ):
            return False
        for (cx, cy, r) in self.circles:
            if self._segment_intersects_circle(p1, p2, cx, cy, r):
                return False
        return True

    @staticmethod
    def _segment_intersects_circle(
        p1: np.ndarray, p2: np.ndarray, cx: float, cy: float, r: float
    ) -> bool:
        """Distance from segment p1-p2 to point (cx,cy) < r."""
        d = p2 - p1
        L2 = float(d @ d)
        if L2 < 1e-12:
            return float(np.linalg.norm(p1 - np.array([cx, cy]))) < r
        t = max(0.0, min(1.0, float((np.array([cx, cy]) - p1) @ d) / L2))
        proj = p1 + t * d
        return float(np.linalg.norm(proj - np.array([cx, cy]))) < r
