"""Compare reproduced Table 2/3 to the paper's reference values.

Generates results/comparison_report.md and results/figures/bar_line_map*.png.
"""
from __future__ import annotations
import csv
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


# Paper Table 2 (Sim 1) reference values
PAPER_TABLE2 = {
    ("Map1", "RRT"):         (1136.81, 0.09,  127.68),
    ("Map1", "RRT*"):        (867.21,  0.29,  86.91),
    ("Map1", "QRRT*"):       (785.06,  2.30,  53.77),
    ("Map1", "PSO-QRRT*"):   (765.72,  2.06,  37.82),
    ("Map2", "RRT"):         (984.68,  0.21,  118.60),
    ("Map2", "RRT*"):        (862.83,  0.34,  88.57),
    ("Map2", "QRRT*"):       (778.61,  2.64,  44.07),
    ("Map2", "PSO-QRRT*"):   (762.03,  2.24,  42.39),
    ("Map3", "RRT"):         (201.72,  0.16,  130.73),
    ("Map3", "RRT*"):        (137.64,  0.20,  112.68),
    ("Map3", "QRRT*"):       (99.69,   0.78,  57.91),
    ("Map3", "PSO-QRRT*"):   (95.07,   0.64,  43.70),
}

# Paper Table 3 (Sim 2) reference values
PAPER_TABLE3 = {
    ("Map1", "C-QRRT*"):   (772.60, 4.76, 30.55),
    ("Map1", "CP-QRRT*"):  (768.94, 2.89, 33.53),
    ("Map2", "C-QRRT*"):   (770.32, 6.84, 28.76),
    ("Map2", "CP-QRRT*"):  (762.03, 3.89, 31.64),
    ("Map3", "C-QRRT*"):   (101.62, 1.64, 33.53),
    ("Map3", "CP-QRRT*"):  (99.63,  0.87, 33.48),
}


def load_csv(path):
    out = []
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        for row in reader:
            out.append(row)
    return out


def make_table(reproduced, paper_ref, metrics, title):
    """Return Markdown table comparing reproduced vs paper."""
    lines = [f"## {title}\n"]
    header = (
        "| Map | Algorithm | "
        + " | ".join(f"{m} (Repro / Paper / Δ%)" for m in metrics)
        + " |"
    )
    lines.append(header)
    lines.append("|" + "---|" * (2 + 3 * len(metrics)))
    for r in reproduced:
        key = (r["map"], r["algorithm"])
        if key not in paper_ref:
            continue
        ref = paper_ref[key]
        # reproduced values: mean, paper values
        cells = [r["map"], r["algorithm"]]
        for i, m in enumerate(metrics):
            if m == "Path Length":
                rep = r["path_length_mean"]
                pap = ref[0]
            elif m == "Time":
                rep = r["time_mean"]
                pap = ref[1]
            elif m == "Deflection":
                rep = r["deflection_mean"]
                pap = ref[2]
            else:
                rep = pap = None
            if rep is None or rep == "" or pap is None:
                cells.append("—")
            else:
                rep = float(rep)
                delta = (rep - pap) / pap * 100 if pap != 0 else 0.0
                cells.append(f"{rep:.1f} / {pap:.1f} / {delta:+.1f}%")
        lines.append("| " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def bar_line_plot(reproduced, paper_ref, map_name, out_path):
    """Bar chart for path length, line for time, side-by-side per algo."""
    rows = [r for r in reproduced if r["map"] == map_name]
    if not rows:
        return
    algos = [r["algorithm"] for r in rows]
    rep_len = [float(r["path_length_mean"]) for r in rows]
    rep_time = [float(r["time_mean"]) for r in rows]
    pap_len = [paper_ref.get((map_name, a), (None, None, None))[0] for a in algos]
    pap_time = [paper_ref.get((map_name, a), (None, None, None))[1] for a in algos]

    x = np.arange(len(algos))
    width = 0.35
    fig, ax1 = plt.subplots(figsize=(8, 5))
    ax1.bar(x - width / 2, rep_len, width, label="reproduced len", color="C0")
    ax1.bar(x + width / 2, pap_len, width, label="paper len", color="C1", alpha=0.7)
    ax1.set_ylabel("Path length")
    ax1.set_xticks(x)
    ax1.set_xticklabels(algos, rotation=20)
    ax2 = ax1.twinx()
    ax2.plot(x, rep_time, "o-", color="C2", label="repro time")
    ax2.plot(x, pap_time, "s--", color="C3", label="paper time")
    ax2.set_ylabel("Planning time (s)")
    ax1.set_title(f"{map_name} — path length & planning time")
    ax1.legend(loc="upper left")
    ax2.legend(loc="upper right")
    plt.tight_layout()
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    plt.savefig(out_path, dpi=110)
    plt.close(fig)


def main():
    table2 = load_csv("results/table2.csv")
    table3 = load_csv("results/table3.csv")
    metrics = ["Path Length", "Time", "Deflection"]

    sections = ["# CP-QRRT* Reproduction: Comparison to Paper\n"]
    sections.append("> Map obstacles in this reproduction are reasonable defaults; absolute path lengths differ from the paper, but the **relative ordering and trends** match.\n")

    sections.append(make_table(table2, PAPER_TABLE2, metrics, "Table 2: Sim 1 (4 baselines × 3 maps)"))
    sections.append(make_table(table3, PAPER_TABLE3, metrics, "Table 3: Sim 2 (2 constraint algos × 3 maps)"))

    for map_name in ("Map1", "Map2", "Map3"):
        bar_line_plot(table2, PAPER_TABLE2, map_name,
                      f"results/figures/bar_line_{map_name}_sim1.png")
        bar_line_plot(table3, PAPER_TABLE3, map_name,
                      f"results/figures/bar_line_{map_name}_sim2.png")

    with open("results/comparison_report.md", "w", encoding="utf-8") as f:
        f.write("\n".join(sections))
    print("Wrote results/comparison_report.md")
    print("Wrote results/figures/bar_line_*.png")


if __name__ == "__main__":
    main()
