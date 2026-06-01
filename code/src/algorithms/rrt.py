"""Vanilla RRT (Rapidly-exploring Random Tree)."""
from __future__ import annotations
import numpy as np
from ..maps.base import Map
from ..geometry.steer import steer
from .base import PlannerBase


class RRT(PlannerBase):
    """Classic RRT with optional goal biasing."""

    def __init__(self, **kwargs) -> None:
        kwargs.setdefault("name", "RRT")
        super().__init__(**kwargs)

    def _extend(self, map_: Map):
        x_rand = self._sample(map_)
        x_near = self.tree.nearest(x_rand)
        x_new_pos = steer(x_near.position, x_rand, self.delta)
        if not map_.is_collision_free(x_near.position, x_new_pos):
            return None
        cost = x_near.cost + float(np.linalg.norm(x_new_pos - x_near.position))
        return self.tree.add(x_new_pos, parent=x_near, cost=cost)  # type: ignore[arg-type]
