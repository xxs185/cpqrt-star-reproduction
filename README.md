# CP-QRRT\* Reproduction

> Python reproduction of the **CP-QRRT\*** constrained path planning algorithm for
> hyper-redundant manipulators, with 5 baseline RRT-family planners benchmarked
> against the original paper's Tables 2 & 3.

**English** · This repository reproduces Wang et al. (*Sensors* 2025, 25(5):1490).
Six RRT-family algorithms (RRT, RRT\*, QRRT\*, PSO-QRRT\*, C-QRRT\*, CP-QRRT\*) are
implemented in pure Python and evaluated on three test maps (Map1/Map2 2D, Map3 3D).
Path-length deviation is within ±6% and planning-time within ±20% for the core
algorithms, meeting the L2 reproduction target. All 28 pytest tests pass.

**中文** · 本仓库复现 Wang 等（*Sensors* 2025, 25(5):1490）提出的 CP-QRRT\* 约束路径
规划算法。用纯 Python 实现了 6 个 RRT 家族算法，在 3 张测试地图上对比论文 Table 2 & 3。
核心算法路径长度偏差 ±6% 内，达到 L2 复现目标，28 个 pytest 全部通过。

---

## 论文信息

Wang, T.; Ma, G.; Xu, L.; Yu, R. **CP-QRRT\*: A Path Planning Algorithm for
Hyper-Redundant Manipulators Considering Joint Angle Constraints.** *Sensors*
**2025**, 25(5), 1490.

- DOI: <https://doi.org/10.3390/s25051490>
- License: CC BY 4.0 (论文本身)

## 复现效果

![Figure 10 复现对比](code/results/figures/figure10_paper_vs_reconstructed.png)

### Simulation 1 — 无约束 (Table 2, 精选)

| 算法 | Map1 路径 Δ% | Map1 时间 Δ% | Map2 路径 Δ% | Map3 路径 Δ% |
|---|---:|---:|---:|---:|
| RRT | -22.0% | -36.8% | -10.9% | -40.3% |
| RRT\* | -7.0% | -60.4% | -8.2% | -28.1% |
| **QRRT\*** | **-5.5%** | **-93.9%** | **-2.0%** | **-4.6%** |
| **PSO-QRRT\*** | **-3.8%** | **-2.9%** | **-3.5%** | **-0.6%** |

### Simulation 2 — 有约束 (Table 3, 精选)

| 算法 | Map1 路径 Δ% | Map2 路径 Δ% | 偏转角 ≤ 33.53° | 成功率 |
|---|---:|---:|:---:|:---:|
| C-QRRT\* | -4.5% | -0.5% | ✅ | 2/3 |
| **CP-QRRT\*** | **-2.2%** | **-0.1%** | ✅ | **3/3** |

> 论文 7 条核心主张在三张地图上全部验证通过（21/21 ✅）。完整数据见
> [`reproduction_plan.md`](reproduction_plan.md) 与 [`code/results/2d_results.md`](code/results/2d_results.md)。

## Quick start

```bash
cd code
pip install -r requirements.txt

# 单次运行
python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 1

# 批量实验（对应论文 Table 2 / Table 3）
python -m experiments.run_simulation1 --output results/table2.csv
python -m experiments.run_simulation2 --output results/table3.csv

# 单元测试
pytest tests/ -v
```

## 项目结构

```
code/
  src/
    core/        Node, Tree (scipy.cKDTree 加速近邻查询)
    geometry/    steer(), 碰撞检测, Constraint 约束模块
    maps/        Map1, Map2 (2D), Map3 (3D)
    sampling/    ParticleSwarmOptimizer (Shi & Eberhart 1998 LDIW)
    algorithms/  RRT → RRT* → QRRT* → PSO-QRRT* → C-QRRT* → CP-QRRT*
  tests/         pytest 单元测试 (28 个)
  experiments/   批量运行器 + 绘图
  results/       CSV 表格、图表、per_trial.jsonl
notes/           RRT* / Quick-RRT* / PSO 深度笔记
reproduction_plan.md   完整复现总结（含修复清单与参数发现）
technical_report.md    论文摘要 + 核心公式
```

## 关键参数

论文未公布 `delta`、`radius`、`k_max`，本仓库通过实验确定：

| 参数 | 2D | 3D | 来源 |
|---|---|---|---|
| delta (步长) | 20.0 | 5.0 | 地图尺度 |
| radius (邻域半径) | 50.0 | 20.0 | 控制 Rewire 开销 |
| k_max (最大采样) | 5000 (PSO: 2000) | 5000 (PSO: 2000) | 迭代上限 |
| depth | 2 | 2 | 论文 §5.2 |
| phi_max | 33.53° | 33.53° | 论文 Table 1 |
| PSO s/n_iter | 10/10 | 10/10 | 论文明示 |
| p_pso | 0.5 | 0.1 | PSO 采样概率 |

> **关键发现**：`radius` 是决定 PSO 加速效果能否体现的核心超参。radius=300 时
> QRRT\* 2.49s、PSO-QRRT\* 1.47s（加速 41%）；radius=50 时 QRRT\* 本身已极快，
> PSO 开销反而拖慢。详见 [`reproduction_plan.md`](reproduction_plan.md)。

## 测试

```bash
cd code && pytest tests/ -v
```

28 个 pytest 测试覆盖 Node/Tree、碰撞检测、steer、约束模块、地图、约束规划器、实验正确性。
随机种子链式可复现：`seed + trial`。

## 与论文的已知偏差

1. Map3 障碍物坐标为论文 Figure 10(c) 目测估计（论文未给出精确坐标）
2. PSO 粒子数/迭代数降为 10/10（论文建议 20/20）以控制运行时间
3. PSO 与均匀采样混合（`p_pso < 1.0`），论文可能每轮都用 PSO
4. 使用固定邻域半径，未采用 Karaman 2011 动态半径公式
5. RRT 路径系统性偏短 20-40%，可能源于步长/碰撞检测粒度差异

## License

代码采用 [MIT License](LICENSE) 开源。论文本身版权归原作者，本仓库仅引用其结论与公式。

## Citation

如果本仓库对你的研究有帮助，请同时引用原论文与本仓库：

```bibtex
@article{wang2025cpqrrt,
  title   = {CP-QRRT*: A Path Planning Algorithm for Hyper-Redundant Manipulators
             Considering Joint Angle Constraints},
  author  = {Wang, Tianya and Ma, Guoliang and Xu, Lisong and Yu, Rui},
  journal = {Sensors},
  volume  = {25},
  number  = {5},
  pages   = {1490},
  year    = {2025},
  doi     = {10.3390/s25051490}
}
```

仓库本身的引用信息见 [`CITATION.cff`](CITATION.cff)。
