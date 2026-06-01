"""Base class for all RRT-family planners."""
from __future__ import annotations
import numpy as np
import time
from abc import ABC, abstractmethod
from typing import Optional, List
from ..core.node import Node
from ..core.tree import Tree
from ..maps.base import Map


class PlannerBase(ABC):
    """Common interface and bookkeeping for RRT-family algorithms."""

    def __init__(
        self,
        delta: float,
        tol: float,
        k_max: int,
        p_bias: float = 0.1,
        seed: int = 0,
        name: str = "Planner",
    ) -> None:
        self.delta = delta
        self.tol = tol
        self.k_max = k_max
        self.p_bias = p_bias
        self.rng = np.random.default_rng(seed)
        self.name = name
        self.tree: Optional[Tree] = None

    def _sample(self, map_: Map) -> np.ndarray:
        if self.rng.random() < self.p_bias:
            return map_.goal.copy()
        return map_.random_free_point(self.rng)

    @abstractmethod
    def _extend(self, map_: Map) -> Optional[Node]:
        """One iteration: attempt to add a new node to the tree."""

    def _can_connect_goal(self, node: Node, map_: Map) -> bool:
        return map_.is_collision_free(node.position, map_.goal)

    def _connect_goal(self, node: Node, map_: Map) -> Optional[Node]:
        cost = node.cost + float(np.linalg.norm(map_.goal - node.position))
        return self.tree.add(map_.goal.copy(), parent=node, cost=cost)  # type: ignore[arg-type]

    def run(self, map_: Map) -> dict:
        """Run the planner and return statistics + path."""
        self.tree = Tree(Node(map_.start))
        t0 = time.time()
        goal_node: Optional[Node] = None
        iterations = 0
        for it in range(self.k_max):
            iterations = it + 1
            new_node = self._extend(map_)
            if new_node is not None and float(
                np.linalg.norm(new_node.position - map_.goal)
            ) < self.tol:
                if self._can_connect_goal(new_node, map_):
                    goal_node = self._connect_goal(new_node, map_)
                    if goal_node is not None:
                        break
        elapsed = time.time() - t0
        path_pts = (
            self._trace(goal_node) if goal_node is not None else None
        )
        max_deflection = (
            self._max_deflection_angle(path_pts) if path_pts is not None else None
        )
        return {
            "success": goal_node is not None,
            "iterations": iterations,
            "elapsed_s": elapsed,
            "n_nodes": len(self.tree),
            "path": path_pts,
            "path_length": (
                self._path_length(path_pts) if path_pts is not None else None
            ),
            "max_deflection_deg": max_deflection,
        }

    @staticmethod
    def _trace(goal_node: Node) -> np.ndarray:
        pts = []
        n: Optional[Node] = goal_node
        while n is not None:
            if not pts or not np.allclose(pts[-1], n.position):
                pts.append(n.position.copy())
            n = n.parent
        path = list(reversed(pts))
        compact = []
        for pt in path:
            if not compact or not np.allclose(compact[-1], pt):
                compact.append(pt)
        return np.array(compact)

    @staticmethod
    def _path_length(path_pts: np.ndarray) -> float:
        diffs = np.diff(path_pts, axis=0)
        return float(np.sum(np.linalg.norm(diffs, axis=1)))

    @staticmethod
    def _max_deflection_angle(path_pts: np.ndarray) -> float:
        if len(path_pts) < 3:
            return 0.0
        dirs = np.diff(path_pts, axis=0)
        norms_1d = np.linalg.norm(dirs, axis=1)
        dirs = dirs[norms_1d >= 1e-12]
        if len(dirs) < 2:
            return 0.0
        norms = np.linalg.norm(dirs, axis=1, keepdims=True)
        dirs = dirs / norms
        max_angle = 0.0
        for i in range(len(dirs) - 1):
            cos = float(np.clip(np.dot(dirs[i], dirs[i + 1]), -1.0, 1.0))
            angle = float(np.degrees(np.arccos(cos)))
            if angle > max_angle:
                max_angle = angle
        return max_angle
