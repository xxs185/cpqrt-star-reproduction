"""Map abstract base class."""
from __future__ import annotations
import numpy as np
from abc import ABC, abstractmethod
from typing import Tuple, List


class Map(ABC):
    """Map base: bounds, start, goal, and collision checks."""

    def __init__(
        self,
        dim: int,
        bounds: List[Tuple[float, float]],
        start: np.ndarray,
        goal: np.ndarray,
        name: str = "Map",
    ) -> None:
        self.dim = dim
        self.bounds = bounds
        self.start = np.asarray(start, dtype=float)
        self.goal = np.asarray(goal, dtype=float)
        self.name = name

    def is_in_bounds(self, point: np.ndarray) -> bool:
        point = np.asarray(point, dtype=float)
        for i, (lo, hi) in enumerate(self.bounds):
            if point[i] < lo or point[i] > hi:
                return False
        return True

    @abstractmethod
    def is_collision_free(self, p1: np.ndarray, p2: np.ndarray) -> bool:
        """True if the open segment p1->p2 does not intersect any obstacle
        and both endpoints are within the map bounds."""

    def is_point_free(self, point: np.ndarray) -> bool:
        """True if point is in bounds and not inside an obstacle."""
        point = np.asarray(point, dtype=float)
        return self.is_collision_free(point, point)

    def random_free_point(self, rng: np.random.Generator) -> np.ndarray:
        for _ in range(1000):
            pt = np.array(
                [rng.uniform(lo, hi) for (lo, hi) in self.bounds], dtype=float
            )
            if self.is_point_free(pt):
                return pt
        return np.array(
            [rng.uniform(lo, hi) for (lo, hi) in self.bounds], dtype=float
        )
