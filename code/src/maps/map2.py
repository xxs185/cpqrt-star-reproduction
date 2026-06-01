"""Map2 from paper Figure 10(b).

Uses the same wall layout as Map1 and nine circular obstacles measured from
the extracted paper figure.
"""
from __future__ import annotations
import numpy as np
from typing import List, Tuple
from .map1 import Map1


class Map2(Map1):
    def __init__(self) -> None:
        super().__init__()
        self.name = "Map2"
        # Map2 does not have the diagonal wall (paper Figure 10(b) shows only circles)
        self.has_diagonal = False
        self.circles: List[Tuple[float, float, float]] = [
            (212, 210, 108),
            (257, 542, 23),
            (378, 476, 22),
            (407, 364, 45),
            (461, 219, 22),
            (527, 255, 14),
            (564, 520, 78),
            (594, 128, 25),
            (656, 272, 59),
        ]
