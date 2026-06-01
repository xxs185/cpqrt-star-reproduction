"""Ablation study: 2³ × (PSO × Ancestry × Constraint) on Map1.

Evaluates the contribution of each component to path length and runtime.
"""
from __future__ import annotations
import argparse
import csv
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import numpy as np

from src.maps import Map1
from experiments.simulation_stats import summarize_results


class _AblationPlanner:
    """Build a planner with selectable components (PSO/Ancestry/Constraint).

    When components are disabled the planner falls back to simpler behaviour:
      - No PSO      → uniform random sampling (RRT-style)
      - No Ancestry → standard RRT* ChooseParent/Rewire
      - No Constraint → skip deflection checks
    """

    def __init__(
        self,
        use_pso: bool,
        use_ancestry: bool,
        use_constraint: bool,
        seed: int = 0,
    ):
        self.use_pso = use_pso
        self.use_ancestry = use_ancestry
        self.use_constraint = use_constraint
        self.seed = seed

    @property
    def label(self) -> str:
        parts = []
        parts.append("PSO" if self.use_pso else "noPSO")
        parts.append("Anc" if self.use_ancestry else "noAnc")
        parts.append("Con" if self.use_constraint else "noCon")
        return "-".join(parts)

    def build(self):
        from src.algorithms import RRT, RRTStar, QRRTStar, PSOQRRTStar, CQRRTStar, CPQRRTStar

        common_2d = dict(delta=20.0, tol=20.0, k_max=5000, p_bias=0.1, seed=self.seed)
        common_radius = dict(radius=50.0)
        common_depth = dict(depth=2)
        common_pso = dict(s=10, n_iter=10, w=0.7, c1=1.5, c2=1.5, w_damping=0.99, p_pso=0.5)
        common_constraint = dict(phi_max_deg=33.53, p_bias=0.15)

        if not self.use_pso and not self.use_ancestry and not self.use_constraint:
            return RRT(**common_2d)
        if not self.use_pso and not self.use_ancestry and self.use_constraint:
            from src.algorithms.base import PlannerBase
            from src.geometry.constraint import apply_constraint
            from src.geometry.steer import steer
            from ..maps.base import Map

            class ConstrainedRRT(PlannerBase):
                def __init__(self, **kw):
                    kw.setdefault("name", "RRT+Constraint")
                    super().__init__(**kw)
                    self.phi_max_deg = common_constraint["phi_max_deg"]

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
                    cost = x_near.cost + float(np.linalg.norm(x_new_pos - x_near.position))
                    return self.tree.add(x_new_pos, parent=x_near, cost=cost)  # type: ignore

            return ConstrainedRRT(**common_2d, **common_constraint)

        if not self.use_pso and self.use_ancestry and not self.use_constraint:
            return QRRTStar(**common_2d, **common_radius, **common_depth)
        if not self.use_pso and self.use_ancestry and self.use_constraint:
            return CQRRTStar(**common_2d, **common_radius, **common_depth, **common_constraint)
        if self.use_pso and not self.use_ancestry and not self.use_constraint:
            # PSO-RRT*: PSO sampling + RRT* (no ancestry, no constraint)
            from src.geometry.steer import steer
            from src.maps.base import Map

            class PSORRTStar(RRTStar):
                def __init__(self, **kw):
                    kw.setdefault("name", "PSO-RRT*")
                    super().__init__(**kw)
                    self._pso = None
                    self.p_pso = common_pso["p_pso"]

                def _sample(self, map_: Map):
                    if self.rng.random() < self.p_bias:
                        return map_.goal.copy()
                    if self.rng.random() < self.p_pso:
                        if self._pso is None:
                            omega1 = 1.0
                            omega2 = 10000.0
                            def fit(x):
                                d = float(np.linalg.norm(x - map_.goal))
                                if not map_.is_point_free(x):
                                    return omega1 * d + omega2
                                return omega1 * d
                            from src.sampling.pso import ParticleSwarmOptimizer
                            self._pso = ParticleSwarmOptimizer(
                                n_particles=common_pso["s"],
                                n_iter=common_pso["n_iter"],
                                w=common_pso["w"],
                                c1=common_pso["c1"],
                                c2=common_pso["c2"],
                                w_damping=common_pso["w_damping"],
                                fitness_fn=fit,
                                bounds=map_.bounds,
                            )
                        return self._pso.optimize(self.rng)
                    return map_.random_free_point(self.rng)

            return PSORRTStar(**common_2d, **common_radius)
        if self.use_pso and self.use_ancestry and not self.use_constraint:
            return PSOQRRTStar(**common_2d, **common_radius, **common_depth, **common_pso)
        if self.use_pso and self.use_ancestry and self.use_constraint:
            return CPQRRTStar(
                **{k: v for k, v in common_2d.items() if k != "k_max"},
                k_max=2000,
                **common_radius,
                **common_depth,
                **common_constraint,
                **common_pso,
                p_pso=0.2,
            )
        # Fallback (shouldn't reach)
        return RRTStar(**common_2d, **common_radius)


ABLATION_GROUPS = [
    (False, False, False),
    (True, False, False),
    (False, True, False),
    (True, True, False),
    (False, False, True),
    (True, False, True),
    (False, True, True),
    (True, True, True),
]


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=5)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=str, default="results/ablation.csv")
    args = parser.parse_args()

    map_ = Map1()
    rows = []
    for use_pso, use_ancestry, use_constraint in ABLATION_GROUPS:
        ab = _AblationPlanner(use_pso, use_ancestry, use_constraint, seed=args.seed)
        results = []
        for t in range(args.trials):
            ab.seed = args.seed + t
            algo = ab.build()
            r = algo.run(map_)
            results.append(r)
        summary = summarize_results(results, args.trials)
        row = {
            "group": ab.label,
            "PSO": use_pso,
            "Ancestry": use_ancestry,
            "Constraint": use_constraint,
            **summary,
        }
        rows.append(row)
        print(
            f"{ab.label:20s} | "
            f"succ={row['successes']}/{row['requested_trials']}  "
            f"len={row['path_length_mean']}  "
            f"time={row['time_mean']}  "
            f"defl={row['deflection_mean']}"
        )

    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    with open(args.output, "w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    print(f"Saved to {args.output}")


if __name__ == "__main__":
    main()
