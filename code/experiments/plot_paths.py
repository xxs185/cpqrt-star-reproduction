"""Plot a 2D map with the RRT tree and the final path overlaid.

Saves PNG to results/figures/<map>_<algo>.png.
"""
from __future__ import annotations
import argparse
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle

from src.maps import Map1, Map2, Map3
from src.algorithms import (
    RRT,
    RRTStar,
    QRRTStar,
    PSOQRRTStar,
    CQRRTStar,
    CPQRRTStar,
)
from experiments.run_map import build_params


MAPS = {"map1": Map1, "map2": Map2, "map3": Map3}
ALGOS = {
    "rrt": RRT,
    "rrt_star": RRTStar,
    "qrrt_star": QRRTStar,
    "pso_qrrt_star": PSOQRRTStar,
    "c_qrrt_star": CQRRTStar,
    "cp_qrrt_star": CPQRRTStar,
}


def draw_map(ax, map_):
    """Draw obstacles (walls, circles, cylinder) on a 2D axes."""
    ax.set_xlim(map_.bounds[0])
    ax.set_ylim(map_.bounds[1])
    ax.set_aspect("equal")
    ax.set_title(f"{map_.name}")
    ax.set_xlabel("x")
    ax.set_ylabel("y")

    def draw_thick_line(a, b, t, color="gray"):
        x = [a[0], b[0]]
        y = [a[1], b[1]]
        ax.plot(x, y, color=color, linewidth=t)

    if hasattr(map_, "walls"):
        for (a, b) in map_.walls:
            draw_thick_line(a, b, map_.wall_thickness)
    if hasattr(map_, "diagonal_start") and getattr(map_, "has_diagonal", True):
        draw_thick_line(
            map_.diagonal_start, map_.diagonal_end, map_.diagonal_thickness,
            color="darkgray",
        )
    if hasattr(map_, "circles"):
        for (cx, cy, r) in map_.circles:
            ax.add_patch(Circle((cx, cy), r, color="black"))


def draw_tree(ax, tree):
    """Draw all tree edges as thin blue lines."""
    for node in tree.nodes:
        if node.parent is not None:
            xs = [node.parent.position[0], node.position[0]]
            ys = [node.parent.position[1], node.position[1]]
            ax.plot(xs, ys, color="C0", linewidth=0.2, alpha=0.4)


def draw_path(ax, path_pts):
    if path_pts is None or len(path_pts) < 2:
        return
    ax.plot(path_pts[:, 0], path_pts[:, 1], color="red", linewidth=2.0)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--map", required=True, choices=list(MAPS.keys()))
    parser.add_argument("--algo", required=True, choices=list(ALGOS.keys()))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--output", type=str, default=None)
    args = parser.parse_args()

    MapCls = MAPS[args.map]
    AlgoCls = ALGOS[args.algo]
    map_ = MapCls()
    if map_.dim != 2:
        print(f"Skipping 2D plot for 3D map {args.map}")
        return
    is_3d = False
    params = build_params(AlgoCls, is_3d)
    params["seed"] = args.seed

    algo = AlgoCls(**params)
    result = algo.run(map_)

    fig, ax = plt.subplots(figsize=(8, 6.5))
    draw_map(ax, map_)
    draw_tree(ax, algo.tree)
    draw_path(ax, result["path"])
    ax.plot(map_.start[0], map_.start[1], "go", markersize=10, label="start")
    ax.plot(map_.goal[0], map_.goal[1], "r*", markersize=15, label="goal")
    ax.legend()
    title = f"{args.algo} on {args.map} | "
    if result["success"]:
        title += (
            f"len={result['path_length']:.1f}  "
            f"t={result['elapsed_s']:.2f}s  "
            f"defl={result['max_deflection_deg']:.1f}°"
        )
    else:
        title += "FAILED"
    ax.set_title(title)
    plt.tight_layout()

    if args.output is None:
        out = f"results/figures/{args.map}_{args.algo}.png"
    else:
        out = args.output
    os.makedirs(os.path.dirname(out), exist_ok=True)
    plt.savefig(out, dpi=110)
    plt.close(fig)
    print(f"Saved {out}")


if __name__ == "__main__":
    main()
