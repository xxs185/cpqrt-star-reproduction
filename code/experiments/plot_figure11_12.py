"""Reproduce paper Figures 11 & 12: 2x2 path visualization per map.

Figure 11 = Map1: (a) RRT  (b) RRT*  (c) QRRT*  (d) PSO-QRRT*
Figure 12 = Map2: (a) RRT  (b) RRT*  (c) QRRT*  (d) PSO-QRRT*

Visual style follows the paper: black obstacles, blue tree edges, red path.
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

from src.maps import Map1, Map2
from src.algorithms import RRT, RRTStar, QRRTStar, PSOQRRTStar
from experiments.run_map import build_params

MAPS = {"map1": Map1, "map2": Map2}
ALGO_GRID = [
    ("(a) RRT", RRT),
    ("(b) RRT*", RRTStar),
    ("(c) QRRT*", QRRTStar),
    ("(d) PSO-QRRT*", PSOQRRTStar),
]


def draw_obstacles(ax, map_):
    """Draw walls and circles in the paper's style."""
    if hasattr(map_, "walls"):
        for a, b in map_.walls:
            ax.plot(
                [a[0], b[0]], [a[1], b[1]],
                color="black", linewidth=map_.wall_thickness, solid_capstyle="round",
            )
    if hasattr(map_, "circles"):
        for cx, cy, r in map_.circles:
            ax.add_patch(Circle((cx, cy), r, color="black"))


def draw_tree(ax, tree):
    """Draw tree edges as thin blue lines (paper style)."""
    for node in tree.nodes:
        if node.parent is not None:
            ax.plot(
                [node.parent.position[0], node.position[0]],
                [node.parent.position[1], node.position[1]],
                color="#4477AA", linewidth=0.8, alpha=0.45,
            )


def draw_path(ax, path_pts):
    """Draw final path as thick red line."""
    if path_pts is None or len(path_pts) < 2:
        return
    ax.plot(
        path_pts[:, 0], path_pts[:, 1],
        color="red", linewidth=1.8, zorder=5,
    )


def run_algorithm(algo_cls, map_, seed):
    """Run algorithm and return (algo_instance, result_dict)."""
    is_3d = map_.dim == 3
    params = build_params(algo_cls, is_3d)
    params["seed"] = seed
    algo = algo_cls(**params)
    result = algo.run(map_)
    return algo, result


def plot_panel(ax, algo, result, map_, label):
    """Draw one algorithm panel matching paper style."""
    ax.set_xlim(map_.bounds[0])
    ax.set_ylim(map_.bounds[1])
    ax.set_aspect("equal")

    draw_obstacles(ax, map_)
    draw_tree(ax, algo.tree)
    draw_path(ax, result.get("path"))

    # Start / goal markers
    ax.plot(map_.start[0], map_.start[1], "o", color="white",
            markeredgecolor="black", markersize=7, zorder=6)
    ax.plot(map_.goal[0], map_.goal[1], "o", color="white",
            markeredgecolor="black", markersize=7, zorder=6)

    ax.set_xlabel("X", fontsize=9)
    ax.set_ylabel("Y", fontsize=9)
    ax.tick_params(labelsize=7)
    ax.set_title(label, fontsize=10, fontweight="bold", pad=4)


def generate_figure(map_cls, map_label, fig_num, seed, output_dir):
    """Generate one 2x2 figure for a map."""
    map_ = map_cls()
    fig, axes = plt.subplots(2, 2, figsize=(10, 9))
    fig.suptitle(
        f"Figure {fig_num}. Simulation results of each algorithm for {map_label}",
        fontsize=12, fontweight="bold", y=0.98,
    )

    for idx, (label, algo_cls) in enumerate(ALGO_GRID):
        row, col = divmod(idx, 2)
        ax = axes[row][col]
        algo, result = run_algorithm(algo_cls, map_, seed)
        plot_panel(ax, algo, result, map_, label)
        print(f"  {label}: {'OK' if result['success'] else 'FAIL'}"
              f"  len={result['path_length']:.1f}" if result['success']
              else f"  {label}: FAIL")

    plt.tight_layout(rect=[0, 0, 1, 0.96])
    out_path = os.path.join(output_dir, f"figure{fig_num}_{map_label.lower()}_algorithms.png")
    os.makedirs(output_dir, exist_ok=True)
    fig.savefig(out_path, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {out_path}\n")
    return out_path


def main():
    parser = argparse.ArgumentParser(description="Reproduce paper Figure 11 & 12")
    parser.add_argument("--seed", type=int, default=0, help="Random seed (default: 0)")
    parser.add_argument(
        "--output-dir",
        default=os.path.join(_ROOT, "results", "figures"),
    )
    args = parser.parse_args()

    print(f"=== Reproducing Figure 11 & 12 (seed={args.seed}) ===\n")

    generate_figure(Map1, "Map1", 11, args.seed, args.output_dir)
    generate_figure(Map2, "Map2", 12, args.seed, args.output_dir)

    print("Done.")


if __name__ == "__main__":
    main()
