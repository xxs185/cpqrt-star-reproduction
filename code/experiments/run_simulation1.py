"""Simulation 1: 4 baselines (RRT, RRT*, QRRT*, PSO-QRRT*) x 3 maps.

Outputs table2.csv-style data: mean path length, mean time, mean max
deflection angle over N trials.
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

from src.maps import Map1, Map2, Map3
from src.algorithms import RRT, RRTStar, QRRTStar, PSOQRRTStar
from experiments.run_map import build_params
from experiments.simulation_stats import summarize_results


MAPS = {"map1": Map1, "map2": Map2, "map3": Map3}
ALGOS = {
    "RRT": RRT,
    "RRT*": RRTStar,
    "QRRT*": QRRTStar,
    "PSO-QRRT*": PSOQRRTStar,
}


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--output", type=str, default="results/table2.csv")
    args = parser.parse_args()

    rows = []
    for map_name, MapCls in MAPS.items():
        map_ = MapCls()
        is_3d = map_.dim == 3
        for algo_name, AlgoCls in ALGOS.items():
            params = build_params(AlgoCls, is_3d)
            results = []
            for t in range(args.trials):
                params["seed"] = args.seed + t
                algo = AlgoCls(**params)
                r = algo.run(map_)
                results.append(r)
            summary = summarize_results(results, args.trials)
            row = {
                "map": map_name,
                "algorithm": algo_name,
                **summary,
            }
            rows.append(row)
            print(
                f"{map_name:6s} | {algo_name:10s} | "
                f"success={row['successes']}/{row['requested_trials']} "
                f"len={row['path_length_mean']} time={row['time_mean']} "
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
