"""Single-algorithm / single-map runner.

Usage:
    python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 10
"""
from __future__ import annotations
import argparse
import json
import os
import sys

# Allow `python -m experiments.run_map` from the code/ directory.
_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import numpy as np

from src.maps import Map1, Map2, Map3
from src.algorithms import (
    RRT,
    RRTStar,
    QRRTStar,
    PSOQRRTStar,
    CQRRTStar,
    CPQRRTStar,
)


MAPS = {"map1": Map1, "map2": Map2, "map3": Map3}
ALGOS = {
    "rrt": RRT,
    "rrt_star": RRTStar,
    "qrrt_star": QRRTStar,
    "pso_qrrt_star": PSOQRRTStar,
    "c_qrrt_star": CQRRTStar,
    "cp_qrrt_star": CPQRRTStar,
}

DEFAULT_2D = dict(delta=20.0, tol=20.0, k_max=5000, p_bias=0.1, seed=0)
DEFAULT_3D = dict(delta=5.0, tol=8.0, k_max=5000, p_bias=0.2, seed=0)


def build_params(algo_cls, is_3d: bool) -> dict:
    base = dict(DEFAULT_3D if is_3d else DEFAULT_2D)
    # PSO-only variants need a smaller k_max for tractable runtime.
    # CP-QRRT* keeps the default k_max=5000 (same as C-QRRT*).
    if algo_cls is PSOQRRTStar:
        base["k_max"] = 2000
    needs_radius = algo_cls is not RRT
    if needs_radius:
        base["radius"] = 20.0 if is_3d else 50.0
    if algo_cls in (QRRTStar, PSOQRRTStar, CQRRTStar, CPQRRTStar):
        base["depth"] = 2
    if algo_cls in (PSOQRRTStar, CPQRRTStar):
        base.update(
            dict(s=10, n_iter=10, w=0.7, c1=1.5, c2=1.5, w_damping=0.99, p_pso=0.5, omega2=10000.0)
        )
        if is_3d:
            base.update(s=10, n_iter=10, p_pso=0.1)
    if algo_cls in (CQRRTStar, CPQRRTStar):
        base["phi_max_deg"] = 33.53
        if not is_3d:
            base["p_bias"] = 0.15
    if algo_cls is CPQRRTStar and not is_3d:
        base.update(s=10, n_iter=10, p_pso=0.2)
    return base


def to_jsonable(r: dict) -> dict:
    out = {}
    for k, v in r.items():
        if isinstance(v, np.ndarray):
            out[k] = v.tolist()
        else:
            out[k] = v
    return out


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True, choices=list(MAPS.keys()))
    parser.add_argument("--algo", required=True, choices=list(ALGOS.keys()))
    parser.add_argument("--trials", type=int, default=1)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=str, default=None)
    args = parser.parse_args()

    MapCls = MAPS[args.map]
    AlgoCls = ALGOS[args.algo]
    map_ = MapCls()
    is_3d = map_.dim == 3
    params = build_params(AlgoCls, is_3d)

    results = []
    for trial in range(args.trials):
        params["seed"] = args.seed + trial
        algo = AlgoCls(**params)
        r = algo.run(map_)
        results.append(r)
        line = (
            f"[{args.algo}/{args.map} trial {trial + 1}] "
            f"success={r['success']} "
            f"len={r['path_length']} "
            f"time={r['elapsed_s']:.2f}s"
        )
        if r["max_deflection_deg"] is not None:
            line += f" defl={r['max_deflection_deg']}"
        print(line)

    if args.output:
        with open(args.output, "w", encoding="utf-8") as f:
            json.dump([to_jsonable(r) for r in results], f, indent=2)
        print(f"Saved {len(results)} results to {args.output}")


if __name__ == "__main__":
    main()
