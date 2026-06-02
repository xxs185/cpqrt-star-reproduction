"""CP-QRRT*: the paper's proposed algorithm.

Combines PSO-guided sampling (PSO-QRRT*) with the constraint module.
This is the headline contribution of the paper.
"""
from __future__ import annotations
import numpy as np
from ..maps.base import Map
from ..geometry.steer import steer
from ..geometry.constraint import apply_constraint
from .c_qrrt_star import ConstraintTreeMixin
from .pso_qrrt_star import PSOQRRTStar


class CPQRRTStar(ConstraintTreeMixin, PSOQRRTStar):
    """PSO-QRRT* + constraint module (paper's CP-QRRT*)."""

    def __init__(
        self,
        radius: float,
        depth: int = 2,
        phi_max_deg: float = 33.53,
        **kwargs,
    ) -> None:
        kwargs.setdefault("name", "CP-QRRT*")
        super().__init__(radius=radius, depth=depth, **kwargs)
        self.phi_max_deg = phi_max_deg

    def _extend(self, map_: Map):
        x_rand = self._sample(map_)
        x_near = self.tree.nearest(x_rand)
        x_new_pos = steer(x_near.position, x_rand, self.delta)
        if not map_.is_collision_free(x_near.position, x_new_pos):
            return None
        x_new_pos = apply_constraint(
            x_new_pos, x_near, map_, self.phi_max_deg, self.delta
        )
        if x_new_pos is None or not map_.is_collision_free(
            x_near.position, x_new_pos
        ):
            return None
        neighbors = self.tree.near(x_new_pos, self.radius)
        candidates = self._candidate_set(x_near, neighbors)
        best_parent, best_cost = self._choose_parent(
            x_new_pos, x_near, candidates, map_
        )
        # Post-check: apply_constraint aligned x_new_pos relative to x_near's
        # parent direction.  If _choose_parent picked a different parent, the
        # actual deflection angle (best_parent.parent → best_parent → x_new)
        # has not been validated — fall back to x_near as parent (the
        # constraint was computed relative to x_near, so it is valid there).
        if best_parent is not x_near:
            if not self._parent_satisfies_constraint(best_parent, x_new_pos):
                best_parent = x_near
                best_cost = x_near.cost + float(
                    np.linalg.norm(x_new_pos - x_near.position)
                )
        x_new = self.tree.add(x_new_pos, parent=best_parent, cost=best_cost)
        if x_new is None:
            return None
        self._rewire(x_new, candidates, map_)
        return x_new
