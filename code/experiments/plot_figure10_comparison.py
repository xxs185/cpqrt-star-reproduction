"""Visual comparison between paper Figure 10 and reconstructed maps.

Left column: extracted paper images. Right column: current map geometry.
This intentionally excludes planner trees and paths so map calibration is clear.
"""
from __future__ import annotations

import argparse
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_HERE)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from src.maps import Map1, Map2, Map3


FIGURE10_IMAGES = {
    "Map1": "20e2e03fb6c7a241437b090814f920e3d6020cf384546ade0e4c4bcdd9832b61.jpg",
    "Map2": "9e7d2b5ac93f0312ef22ebea479f9e65165fe9b6e96c7cc26162b129709afd57.jpg",
    "Map3": "ae049d7413a8e85bec955153d86927bfe7c55c11877bc8440ecf1f4fbf7db844.jpg",
}
FIGURE10_LABELS = {"Map1": "a", "Map2": "b", "Map3": "c"}


def draw_paper_image(ax, image_dir: str, map_name: str) -> None:
    path = os.path.join(image_dir, FIGURE10_IMAGES[map_name])
    img = plt.imread(path)
    ax.imshow(img)
    ax.set_title(f"Paper Figure 10({FIGURE10_LABELS[map_name]})")
    ax.axis("off")


def draw_2d_map(ax, map_) -> None:
    ax.set_xlim(map_.bounds[0][0] - 15, map_.bounds[0][1] + 15)
    ax.set_ylim(map_.bounds[1][0] - 15, map_.bounds[1][1] + 25)
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_title(f"Reconstructed {map_.name}")
    ax.grid(True, color="#e6e6e6", linewidth=0.7)

    for a, b in map_.walls:
        ax.plot([a[0], b[0]], [a[1], b[1]], color="#6f6f6f", linewidth=6)
    if hasattr(map_, "diagonal_start") and getattr(map_, "has_diagonal", True):
        ax.plot(
            [map_.diagonal_start[0], map_.diagonal_end[0]],
            [map_.diagonal_start[1], map_.diagonal_end[1]],
            color="#6f6f6f", linewidth=map_.diagonal_thickness,
        )
    for cx, cy, r in map_.circles:
        ax.add_patch(Circle((cx, cy), r, color="black"))

    ax.plot(map_.start[0], map_.start[1], "o", color="#16a34a", markersize=8)
    ax.plot(map_.goal[0], map_.goal[1], "*", color="#dc2626", markersize=12)
    ax.text(map_.start[0] + 8, map_.start[1] - 18, "start", color="#166534", va="top")
    ax.text(map_.goal[0] + 8, map_.goal[1] + 10, "goal", color="#991b1b")


def cuboid_faces(box_min: np.ndarray, box_max: np.ndarray):
    x0, y0, z0 = box_min
    x1, y1, z1 = box_max
    return [
        [(x0, y0, z0), (x1, y0, z0), (x1, y1, z0), (x0, y1, z0)],
        [(x0, y0, z1), (x1, y0, z1), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x1, y0, z0), (x1, y0, z1), (x0, y0, z1)],
        [(x0, y1, z0), (x1, y1, z0), (x1, y1, z1), (x0, y1, z1)],
        [(x0, y0, z0), (x0, y1, z0), (x0, y1, z1), (x0, y0, z1)],
        [(x1, y0, z0), (x1, y1, z0), (x1, y1, z1), (x1, y0, z1)],
    ]


def draw_cylinder(ax, center: np.ndarray, radius: float, z_min: float, z_max: float) -> None:
    theta = np.linspace(0.0, 2.0 * np.pi, 48)
    z = np.linspace(z_min, z_max, 16)
    theta_grid, z_grid = np.meshgrid(theta, z)
    x_grid = center[0] + radius * np.cos(theta_grid)
    y_grid = center[1] + radius * np.sin(theta_grid)
    ax.plot_surface(x_grid, y_grid, z_grid, color="#2f855a", alpha=0.78, linewidth=0)


def draw_3d_map(ax, map_: Map3) -> None:
    ax.set_title("Reconstructed Map3")
    ax.set_xlim(map_.bounds[0])
    ax.set_ylim(map_.bounds[1])
    ax.set_zlim(map_.bounds[2])
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    ax.set_zlabel("z")
    ax.view_init(elev=20, azim=-118)
    ax.set_box_aspect((1, 1, 1.2))

    for box_min, box_max in map_.wall_boxes:
        faces = cuboid_faces(box_min, box_max)
        poly = Poly3DCollection(faces, facecolors="#7c8f2f", alpha=0.55, linewidths=0.4)
        poly.set_edgecolor("#4b5563")
        ax.add_collection3d(poly)

    draw_cylinder(ax, map_.cylinder_center, map_.cylinder_radius, *map_.cylinder_z)
    ax.scatter(*map_.start, color="#22c55e", s=60)
    ax.scatter(*map_.goal, color="#2563eb", s=60)
    ax.text(*(map_.start + np.array([2.0, 2.0, 2.0])), "start", color="#166534")
    ax.text(*(map_.goal + np.array([2.0, 2.0, 2.0])), "goal", color="#1d4ed8")


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--image-dir",
        default=os.path.abspath(os.path.join(_ROOT, "..", "mineru_extracted", "images")),
    )
    parser.add_argument(
        "--output",
        default=os.path.join(_ROOT, "results", "figures", "figure10_paper_vs_reconstructed.png"),
    )
    args = parser.parse_args()

    maps = [("Map1", Map1()), ("Map2", Map2()), ("Map3", Map3())]
    fig = plt.figure(figsize=(13, 14))
    gs = fig.add_gridspec(3, 2, width_ratios=[1.0, 1.15], hspace=0.22, wspace=0.12)

    for row, (name, map_) in enumerate(maps):
        ax_paper = fig.add_subplot(gs[row, 0])
        draw_paper_image(ax_paper, args.image_dir, name)

        if map_.dim == 2:
            ax_repro = fig.add_subplot(gs[row, 1])
            draw_2d_map(ax_repro, map_)
        else:
            ax_repro = fig.add_subplot(gs[row, 1], projection="3d")
            draw_3d_map(ax_repro, map_)

    os.makedirs(os.path.dirname(args.output), exist_ok=True)
    fig.savefig(args.output, dpi=150, bbox_inches="tight")
    plt.close(fig)
    print(f"Saved {args.output}")


if __name__ == "__main__":
    main()
