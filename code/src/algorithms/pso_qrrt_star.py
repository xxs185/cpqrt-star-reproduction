"""PSO-QRRT*: Quick-RRT* with PSO-guided sampling (paper Algorithm 1)."""
from __future__ import annotations
import numpy as np
from typing import Callable, List, Tuple
from ..maps.base import Map
from ..geometry.steer import steer
from .qrrt_star import QRRTStar
from ..sampling.pso import ParticleSwarmOptimizer


class PSOQRRTStar(QRRTStar):
    """PSO-QRRT* uses PSO to bias the random sample toward the goal.

    Fitness = omega1 * dist_to_goal + omega2 (collision penalty).
    omega2 should exceed the map diagonal to ensure collision-aware sampling.
    The best particle (gBest) becomes the candidate ``x_rand``.
    """

    def __init__(
        self,
        radius: float,
        depth: int = 2,
        s: int = 20,
        n_iter: int = 20,
        w: float = 0.7,
        c1: float = 1.5,
        c2: float = 1.5,
        w_damping: float = 0.99,
        omega1: float = 1.0,
        omega2: float = 10000.0,
        p_pso: float = 0.5,
        **kwargs,
    ) -> None:
        kwargs.setdefault("name", "PSO-QRRT*")
        super().__init__(radius=radius, depth=depth, **kwargs)
        self._s = s
        self._n_iter = n_iter
        self._w = w
        self._c1 = c1
        self._c2 = c2
        self._w_damping = w_damping
        self._omega1 = omega1
        self._omega2 = omega2
        self.p_pso = p_pso
        self._pso: ParticleSwarmOptimizer = None  # built lazily per map

    def _build_fitness(self, map_: Map) -> Callable[[np.ndarray], float]:
        goal = map_.goal
        omega1, omega2 = self._omega1, self._omega2

        def fitness(x: np.ndarray) -> float:
            d = float(np.linalg.norm(x - goal))
            if not map_.is_point_free(x):
                return omega1 * d + omega2
            return omega1 * d

        return fitness

    def _sample(self, map_: Map) -> np.ndarray:
        if self.rng.random() < self.p_bias:
            return map_.goal.copy()
        if self.rng.random() < self.p_pso:
            if self._pso is None:
                self._pso = ParticleSwarmOptimizer(
                    n_particles=self._s,
                    n_iter=self._n_iter,
                    w=self._w,
                    c1=self._c1,
                    c2=self._c2,
                    w_damping=self._w_damping,
                    fitness_fn=self._build_fitness(map_),
                    bounds=map_.bounds,
                )
            return self._pso.optimize(self.rng)
        return map_.random_free_point(self.rng)
