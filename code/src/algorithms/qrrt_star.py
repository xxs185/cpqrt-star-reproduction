"""Quick-RRT* (Jeong et al. 2019): RRT* with ancestor backtracking.

Implements depth-limited ancestry search in both ChooseParent and Rewire
stages, following the paper's Algorithm 1 lines 9-13.
"""
from __future__ import annotations
import numpy as np
from typing import List
from ..core.node import Node
from ..maps.base import Map
from ..geometry.steer import steer
from .rrt_star import RRTStar


def get_ancestors(node: Node, depth: int) -> List[Node]:
    """Walk up to ``depth`` steps along the parent chain."""
    out: List[Node] = []
    cur = node.parent
    d = 0
    while cur is not None and d < depth:
        out.append(cur)
        cur = cur.parent
        d += 1
    return out


class QRRTStar(RRTStar):
    """Quick-RRT*: RRT* + depth-d ancestor backtracking."""

    def __init__(self, radius: float, depth: int = 2, **kwargs) -> None:
        kwargs.setdefault("name", "Quick-RRT*")
        super().__init__(radius=radius, **kwargs)
        self.depth = depth

    def _candidate_set(self, x_near: Node, neighbors: List[Node]) -> List[Node]:
        # union of neighborhood and ancestors of x_near
        seen = set()
        out = []
        for n in neighbors:
            if id(n) not in seen:
                seen.add(id(n))
                out.append(n)
        for a in get_ancestors(x_near, self.depth):
            if id(a) not in seen:
                seen.add(id(a))
                out.append(a)
        return out

    def _extend(self, map_: Map):
        x_rand = self._sample(map_)
        x_near = self.tree.nearest(x_rand)
        x_new_pos = steer(x_near.position, x_rand, self.delta)
        if not map_.is_collision_free(x_near.position, x_new_pos):
            return None
        neighbors = self.tree.near(x_new_pos, self.radius)
        candidates = self._candidate_set(x_near, neighbors)
        best_parent, best_cost = self._choose_parent(
            x_new_pos, x_near, candidates, map_
        )
        x_new = self.tree.add(x_new_pos, parent=best_parent, cost=best_cost)
        if x_new is None:
            return None
        # Rewire the candidate set (neighbors + ancestors)
        self._rewire(x_new, candidates, map_)
        return x_new
