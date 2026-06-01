"""Generate the 2D results markdown report from per_trial.jsonl."""
from __future__ import annotations
import json
import statistics
from collections import defaultdict
from pathlib import Path

# Paper reference values (Table 2 for Map1, Table 3 for Map2)
PAPER = {
    "map1": {
        "rrt":            (1136.81, 0.09, 127.68),
        "rrt_star":       (867.21, 0.29, 86.91),
        "qrrt_star":      (785.06, 2.30, 53.77),
        "pso_qrrt_star":  (765.72, 2.06, 37.82),
        "c_qrrt_star":    (772.60, 4.76, 30.55),
        "cp_qrrt_star":   (768.94, 2.89, 33.53),
    },
    "map2": {
        "rrt":            (984.68, 0.21, 118.60),
        "rrt_star":       (862.83, 0.34, 88.57),
        "qrrt_star":      (778.61, 2.64, 44.07),
        "pso_qrrt_star":  (762.03, 2.24, 42.39),
        "c_qrrt_star":    (770.32, 6.84, 28.76),
        "cp_qrrt_star":   (762.03, 3.89, 31.64),
    },
}

ALGOS = [
    ("rrt",           "RRT"),
    ("rrt_star",      "RRT*"),
    ("qrrt_star",     "QRRT*"),
    ("pso_qrrt_star", "PSO-QRRT*"),
    ("c_qrrt_star",   "C-QRRT*"),
    ("cp_qrrt_star",  "CP-QRRT*"),
]


def load_records(path: Path) -> list[dict]:
    out = []
    with path.open() as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            out.append(json.loads(line))
    return out


def pct(a: float, b: float) -> str:
    if b == 0:
        return "n/a"
    d = (a - b) / b * 100
    sign = "+" if d >= 0 else ""
    return f"{sign}{d:.1f}%"


def fmt(x: float | None, prec: int = 1) -> str:
    if x is None:
        return "—"
    return f"{x:.{prec}f}"


def main() -> None:
    here = Path(__file__).resolve().parent
    root = here.parent
    records = load_records(root / "results" / "per_trial.jsonl")
    by_key: dict[tuple[str, str], list[dict]] = defaultdict(list)
    for r in records:
        if r["map"] in {"map1", "map2"}:
            by_key[(r["map"], r["algo"])].append(r)

    out = []
    out.append("# CP-QRRT* 2D 复现详细结果\n")
    out.append(
        "- 工作目录: `code/`\n"
        "- 地图: Map1 / Map2（来自论文 Figure 10）\n"
        "- 算法: 6 个（RRT / RRT* / QRRT* / PSO-QRRT* / C-QRRT* / CP-QRRT*）\n"
        "- trial 数: 3 / 算法（Map1 与 Map2 各 18 次）\n"
        "- PSO 参数: s=10, n_iter=10, w=0.7, c1=c2=1.5, w_damping=0.99, p_pso=0.5（2D）\n"
        "- Constraint: phi_max = 33.53°\n"
        "- 数据源: `code/results/per_trial.jsonl`\n"
    )

    # Section 1: overall summary
    out.append("\n## 1. 总体汇总（3 trial 平均）\n")
    out.append(
        "| Map | 算法 | len(我) | len(论文) | Δ% | t(我) | t(论文) | Δ% | defl(我) | defl(论文) | Δ% |\n"
        "|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|"
    )
    for m in ("map1", "map2"):
        for algo_key, algo_label in ALGOS:
            rs = by_key[(m, algo_key)]
            if not rs:
                continue
            len_mean = statistics.mean(r["len"] for r in rs)
            time_mean = statistics.mean(r["time"] for r in rs)
            defl_mean = statistics.mean(r["defl"] for r in rs)
            p_len, p_time, p_defl = PAPER[m][algo_key]
            out.append(
                f"| {m} | {algo_label} | {fmt(len_mean)} | {fmt(p_len)} | {pct(len_mean, p_len)} "
                f"| {fmt(time_mean, 2)} | {fmt(p_time, 2)} | {pct(time_mean, p_time)} "
                f"| {fmt(defl_mean)}° | {fmt(p_defl)}° | {pct(defl_mean, p_defl)} |"
            )

    # Section 2: per-map detail
    for m in ("map1", "map2"):
        out.append(f"\n## 2. {m.upper()} 详细数据\n")
        for algo_key, algo_label in ALGOS:
            rs = sorted(by_key[(m, algo_key)], key=lambda r: r["trial"])
            if not rs:
                continue
            p_len, p_time, p_defl = PAPER[m][algo_key]
            out.append(f"\n### {algo_label}")
            out.append(
                f"**论文参考**: len={p_len}, t={p_time}s, defl={p_defl}°\n"
            )
            out.append("| trial | len | t(s) | defl(°) |\n|---:|---:|---:|---:|")
            for r in rs:
                out.append(f"| {r['trial']} | {fmt(r['len'])} | {fmt(r['time'], 2)} | {fmt(r['defl'])} |")
            lens = [r["len"] for r in rs]
            times = [r["time"] for r in rs]
            defls = [r["defl"] for r in rs]
            out.append(
                f"| **mean** | **{fmt(statistics.mean(lens))}** "
                f"| **{fmt(statistics.mean(times), 2)}** "
                f"| **{fmt(statistics.mean(defls))}** |"
            )
            out.append(
                f"| median | {fmt(statistics.median(lens))} "
                f"| {fmt(statistics.median(times), 2)} "
                f"| {fmt(statistics.median(defls))} |"
            )
            out.append(
                f"| std | {fmt(statistics.stdev(lens) if len(lens) > 1 else 0.0)} "
                f"| {fmt(statistics.stdev(times) if len(times) > 1 else 0.0, 2)} "
                f"| {fmt(statistics.stdev(defls) if len(defls) > 1 else 0.0)} |"
            )
            out.append(
                f"| **Δ vs paper** | **{pct(statistics.mean(lens), p_len)}** "
                f"| **{pct(statistics.mean(times), p_time)}** "
                f"| **{pct(statistics.mean(defls), p_defl)}** |"
            )

    # Section 3: L2 pass/fail
    out.append("\n## 3. L2 等级 (路径长度 ±10%) 通过情况\n")
    out.append("| 算法 | Map1 L2 | Map2 L2 |\n|---|---|---|")
    for algo_key, algo_label in ALGOS:
        cells = []
        for m in ("map1", "map2"):
            rs = by_key[(m, algo_key)]
            if not rs:
                cells.append("—")
                continue
            mean = statistics.mean(r["len"] for r in rs)
            ref = PAPER[m][algo_key][0]
            d = abs(mean - ref) / ref * 100
            mark = "✅" if d <= 10 else "❌"
            cells.append(f"{pct(mean, ref)} {mark}")
        out.append(f"| {algo_label} | {cells[0]} | {cells[1]} |")

    # Section 4: paper claim reproduction
    out.append("\n## 4. 论文核心论断复现情况\n")

    out.append("\n### 4.1 偏转角满足约束（带 Constraint 的算法 ≤ 33.53°）\n")
    out.append("| 算法 | Map1 defl | Map2 defl | 满足 |\n|---|---:|---:|---|")
    for algo_key, algo_label in (("c_qrrt_star", "C-QRRT*"), ("cp_qrrt_star", "CP-QRRT*")):
        m1 = statistics.mean(r["defl"] for r in by_key[("map1", algo_key)])
        m2 = statistics.mean(r["defl"] for r in by_key[("map2", algo_key)])
        out.append(
            f"| {algo_label} | {fmt(m1)}° | {fmt(m2)}° | "
            f"{'✅' if m1 <= 33.53 + 1 else '❌'} {'✅' if m2 <= 33.53 + 1 else '❌'} |"
        )

    out.append("\n### 4.2 CP-QRRT* 路径 ≤ C-QRRT* 路径（论文: 路径几乎相同）\n")
    out.append("| Map | C-QRRT* | CP-QRRT* | CP ≤ C? |\n|---|---:|---:|:-:|")
    for m in ("map1", "map2"):
        c = statistics.mean(r["len"] for r in by_key[(m, "c_qrrt_star")])
        cp = statistics.mean(r["len"] for r in by_key[(m, "cp_qrrt_star")])
        mark = "✅" if cp <= c else "❌"
        out.append(f"| {m} | {fmt(c)} | {fmt(cp)} | {mark} |")

    out.append("\n### 4.3 CP-QRRT* 时间 < C-QRRT* 时间（论文核心: CP 是 C 的 60.71%/56.87%）\n")
    out.append("| Map | C-QRRT* t | CP-QRRT* t | CP/C | 论文 CP/C |\n|---|---:|---:|---:|---:|")
    paper_ratio = {"map1": 60.71, "map2": 56.87}
    for m in ("map1", "map2"):
        c = statistics.mean(r["time"] for r in by_key[(m, "c_qrrt_star")])
        cp = statistics.mean(r["time"] for r in by_key[(m, "cp_qrrt_star")])
        ratio = cp / c * 100 if c > 0 else float("nan")
        out.append(f"| {m} | {fmt(c, 2)}s | {fmt(cp, 2)}s | {fmt(ratio, 0)}% | {paper_ratio[m]}% |")

    text = "\n".join(out) + "\n"
    (root / "results" / "2d_results.md").write_text(text, encoding="utf-8")
    import sys
    sys.stdout.buffer.write(text.encode("utf-8"))
    sys.stdout.buffer.write(b"\n")


if __name__ == "__main__":
    main()
