"""RRT* (Karaman & Frazzoli 2011) with fixed-radius neighborhood."""
from __future__ import annotations
import numpy as np
from ..maps.base import Map
from ..geometry.steer import steer
from .base import PlannerBase


class RRTStar(PlannerBase):
    """RRT* with ChooseParent + Rewire inside a fixed radius."""

    def __init__(self, radius: float, **kwargs) -> None:
        kwargs.setdefault("name", "RRT*")
        super().__init__(**kwargs)
        self.radius = radius

    def _choose_parent(self, x_new_pos, x_near, neighbors, map_):
        best = x_near
        best_cost = x_near.cost + float(np.linalg.norm(x_new_pos - x_near.position))
        for n in neighbors:
            if n is x_near:
                continue
            if not map_.is_collision_free(n.position, x_new_pos):
                continue
            c = n.cost + float(np.linalg.norm(x_new_pos - n.position))
            if c < best_cost:
                best_cost = c
                best = n
        return best, best_cost

    def _rewire(self, x_new, neighbors, map_):
        for n in neighbors:
            if n is x_new.parent or n is x_new:
                continue
            new_cost = x_new.cost + float(np.linalg.norm(x_new.position - n.position))
            if new_cost < n.cost and map_.is_collision_free(
                x_new.position, n.position
            ):
                self.tree.rewire(n, x_new)

    def _extend(self, map_: Map):
        x_rand = self._sample(map_)
        x_near = self.tree.nearest(x_rand)
        x_new_pos = steer(x_near.position, x_rand, self.delta)
        if not map_.is_collision_free(x_near.position, x_new_pos):
            return None
        neighbors = self.tree.near(x_new_pos, self.radius)
        best_parent, best_cost = self._choose_parent(x_new_pos, x_near, neighbors, map_)
        x_new = self.tree.add(x_new_pos, parent=best_parent, cost=best_cost)
        if x_new is None:
            return None
        self._rewire(x_new, neighbors, map_)
        return x_new
