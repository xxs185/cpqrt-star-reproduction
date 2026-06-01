"""Tree data structure with cKDTree-backed neighbor queries."""
from __future__ import annotations
import numpy as np
from scipy.spatial import cKDTree
from typing import List, Optional
from .node import Node

# Minimum spacing between a new node and any existing node.
# Without this guard, the constraint module can rotate a candidate to land
# virtually on top of an ancestor, producing a "duplicate" node that
# breaks the deflection check (`is_deflection_allowed` sees a zero-length
# direction vector and returns 0.0°, silently bypassing the constraint).
MIN_DIST = 1e-6


class Tree:
    """Random tree used by RRT-family planners.

    Maintains a cKDTree over node positions for fast Nearest / Near queries.
    """

    def __init__(self, root: Node) -> None:
        self.root = root
        self.nodes: List[Node] = [root]
        self._positions: np.ndarray = root.position.reshape(1, -1)
        self._kdtree = cKDTree(self._positions)

    def add(
        self,
        position: np.ndarray,
        parent: Optional[Node] = None,
        cost: float = 0.0,
    ) -> Optional[Node]:
        """Append a node. Returns None if position collides with an existing
        node (within ``MIN_DIST``) — callers must treat that as a failed step.
        """
        pos = np.asarray(position, dtype=float).reshape(1, -1)
        d, _ = self._kdtree.query(pos, k=1)
        if float(np.asarray(d).reshape(())) < MIN_DIST:
            return None
        node = Node(pos.reshape(-1), parent, cost)
        self.nodes.append(node)
        self._positions = np.vstack([self._positions, pos])
        self._kdtree = cKDTree(self._positions)
        return node

    def nearest(self, point: np.ndarray) -> Node:
        point = np.asarray(point, dtype=float)
        d, idx = self._kdtree.query(point, k=1)
        return self.nodes[int(idx)]

    def near(self, point: np.ndarray, radius: float) -> List[Node]:
        point = np.asarray(point, dtype=float)
        idxs = self._kdtree.query_ball_point(point, radius)
        return [self.nodes[i] for i in idxs]

    def rewire(self, node: Node, new_parent: Node) -> None:
        if node.parent is not None and node in node.parent.children:
            node.parent.children.remove(node)
        node.parent = new_parent
        new_parent.children.append(node)
        self._update_subtree_cost(node)

    def _update_subtree_cost(self, node: Node) -> None:
        stack = [node]
        while stack:
            n = stack.pop()
            if n.parent is not None:
                n.cost = n.parent.cost + float(np.linalg.norm(n.position - n.parent.position))
            stack.extend(n.children)

    def __len__(self) -> int:
        return len(self.nodes)
