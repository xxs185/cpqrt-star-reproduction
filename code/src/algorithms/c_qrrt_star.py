"""C-QRRT*: Quick-RRT* with the constraint module applied to new vertices."""
from __future__ import annotations
import numpy as np
from ..maps.base import Map
from ..geometry.steer import steer
from ..geometry.constraint import apply_constraint, is_deflection_allowed
from .qrrt_star import QRRTStar


class ConstraintTreeMixin:
    """Constrain parent selection and rewiring, not only new edge creation."""

    phi_max_deg: float

    @staticmethod
    def _distinct_parent(node):
        cur = node.parent
        while cur is not None and np.allclose(cur.position, node.position):
            cur = cur.parent
        return cur

    def _parent_satisfies_constraint(self, parent, child_pos) -> bool:
        grandparent = self._distinct_parent(parent)
        if grandparent is None:
            return True
        return is_deflection_allowed(
            grandparent.position, parent.position, child_pos, self.phi_max_deg
        )

    def _children_satisfy_rewire(self, node, new_parent_pos) -> bool:
        for child in node.children:
            if not is_deflection_allowed(
                new_parent_pos, node.position, child.position, self.phi_max_deg
            ):
                return False
        return True

    def _can_connect_goal(self, node, map_) -> bool:
        return (
            self._parent_satisfies_constraint(node, map_.goal)
            and map_.is_collision_free(node.position, map_.goal)
        )

    def _choose_parent(self, x_new_pos, x_near, neighbors, map_):
        best = x_near
        best_cost = x_near.cost + float(np.linalg.norm(x_new_pos - x_near.position))
        for n in neighbors:
            if n is x_near:
                continue
            if not self._parent_satisfies_constraint(n, x_new_pos):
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
            if new_cost >= n.cost:
                continue
            if not self._parent_satisfies_constraint(x_new, n.position):
                continue
            if not self._children_satisfy_rewire(n, x_new.position):
                continue
            if map_.is_collision_free(x_new.position, n.position):
                self.tree.rewire(n, x_new)


class CQRRTStar(ConstraintTreeMixin, QRRTStar):
    """QRRT* + constraint enforcement (max path deflection angle)."""

    def __init__(
        self, radius: float, depth: int = 2, phi_max_deg: float = 33.53, **kwargs
    ) -> None:
        kwargs.setdefault("name", "C-QRRT*")
        super().__init__(radius=radius, depth=depth, **kwargs)
        self.phi_max_deg = phi_max_deg

    def _extend(self, map_: Map):
        x_rand = self._sample(map_)
        x_near = self.tree.nearest(x_rand)
        x_new_pos = steer(x_near.position, x_rand, self.delta)
        if not map_.is_collision_free(x_near.position, x_new_pos):
            return None
        # Constraint: check max deflection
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
