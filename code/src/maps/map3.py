"""Map3 from paper Figure 10(c).

The map is 100x100x120 with two full-height vertical wall planes and one
vertical cylinder. The paper gives only the dimensions and start/goal; obstacle
positions are reconstructed from the figure.
"""
from __future__ import annotations
import numpy as np
from typing import List, Tuple
from .base import Map
from ..geometry.collision import (
    line_cylinder_intersect,
    segment_intersects_box,
)


class Map3(Map):
    def __init__(self) -> None:
        super().__init__(
            dim=3,
            bounds=[(0, 100), (0, 100), (0, 120)],
            start=np.array([30, 0, 60]),
            goal=np.array([30, 90, 60]),
            name="Map3",
        )
        # Two full-height wall planes visible on the left and right of Figure 10(c).
        self.wall_boxes: List[Tuple[np.ndarray, np.ndarray]] = [
            (np.array([5, 15, 0], dtype=float), np.array([15, 85, 120], dtype=float)),
            (np.array([65, 15, 0], dtype=float), np.array([75, 85, 120], dtype=float)),
        ]
        self.cylinder_center = np.array([30, 50, 60], dtype=float)
        self.cylinder_radius = 10.0
        self.cylinder_z = (0.0, 120.0)

    def is_collision_free(self, p1: np.ndarray, p2: np.ndarray) -> bool:
        p1 = np.asarray(p1, dtype=float)
        p2 = np.asarray(p2, dtype=float)
        if not (self.is_in_bounds(p1) and self.is_in_bounds(p2)):
            return False
        for (bmin, bmax) in self.wall_boxes:
            if segment_intersects_box(p1, p2, bmin, bmax):
                return False
        if line_cylinder_intersect(
            p1, p2, self.cylinder_center, self.cylinder_radius, *self.cylinder_z
        ):
            return False
        return True
