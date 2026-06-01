"""Node data structure for RRT-family trees."""
from __future__ import annotations
import numpy as np
from typing import List, Optional


class Node:
    """A node in a random tree.

    Attributes:
        position: 2D or 3D coordinate as a NumPy array of shape (dim,).
        parent: parent node (None for root).
        cost: cumulative path cost from root to this node.
        children: child nodes.
    """
    __slots__ = ("position", "parent", "cost", "children")

    def __init__(
        self,
        position: np.ndarray,
        parent: Optional["Node"] = None,
        cost: float = 0.0,
    ) -> None:
        self.position = np.asarray(position, dtype=float).copy()
        self.parent = parent
        self.cost = float(cost)
        self.children: List["Node"] = []
        if parent is not None:
            parent.children.append(self)

    def __repr__(self) -> str:
        return f"Node(pos={self.position}, cost={self.cost:.2f})"
