"""Particle Swarm Optimization (Kennedy & Eberhart 1995).

Implements LDIW (Shi & Eberhart 1998) inertia-weight decay and the
canonical velocity/position update used in CP-QRRT*'s GetSample function.
"""
from __future__ import annotations
import numpy as np
from typing import Callable, List, Tuple


class ParticleSwarmOptimizer:
    def __init__(
        self,
        n_particles: int = 20,
        n_iter: int = 20,
        w: float = 0.7,
        c1: float = 1.5,
        c2: float = 1.5,
        w_damping: float = 0.99,
        v_max_ratio: float = 0.5,
        fitness_fn: Callable[[np.ndarray], float] | None = None,
        bounds: List[Tuple[float, float]] | None = None,
    ) -> None:
        self.n_particles = n_particles
        self.n_iter = n_iter
        self.w = w
        self.c1 = c1
        self.c2 = c2
        self.w_damping = w_damping
        self.v_max_ratio = v_max_ratio
        self.fitness_fn = fitness_fn
        self.bounds = bounds

    def optimize(self, rng: np.random.Generator) -> np.ndarray:
        lo = np.array([b[0] for b in self.bounds], dtype=float)
        hi = np.array([b[1] for b in self.bounds], dtype=float)
        dim = len(self.bounds)
        span = hi - lo
        v_max = self.v_max_ratio * span

        pos = rng.uniform(lo, hi, size=(self.n_particles, dim))
        vel = rng.uniform(-v_max, v_max, size=(self.n_particles, dim))

        costs = np.array([self.fitness_fn(p) for p in pos])
        pbest_pos = pos.copy()
        pbest_cost = costs.copy()

        gbest_idx = int(np.argmin(costs))
        gbest_pos = pos[gbest_idx].copy()
        gbest_cost = float(costs[gbest_idx])

        w = self.w
        for _ in range(self.n_iter):
            r1 = rng.random((self.n_particles, dim))
            r2 = rng.random((self.n_particles, dim))
            vel = (
                w * vel
                + self.c1 * r1 * (pbest_pos - pos)
                + self.c2 * r2 * (gbest_pos - pos)
            )
            vel = np.clip(vel, -v_max, v_max)
            pos = pos + vel
            pos = np.clip(pos, lo, hi)

            costs = np.array([self.fitness_fn(p) for p in pos])
            improved = costs < pbest_cost
            pbest_pos[improved] = pos[improved]
            pbest_cost[improved] = costs[improved]

            gbest_idx = int(np.argmin(costs))
            if float(costs[gbest_idx]) < gbest_cost:
                gbest_pos = pos[gbest_idx].copy()
                gbest_cost = float(costs[gbest_idx])

            w *= self.w_damping

        return gbest_pos
