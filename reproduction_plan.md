# CP-QRRT\* 复现计划书

> **对应论文**:Wang, T.; Ma, G.; Xu, L.; Yu, R. *CP-QRRT\*: A Path Planning Algorithm for Hyper-Redundant Manipulators Considering Joint Angle Constraints*. Sensors 2025, 25(5), 1490.
> **配套文档**:`technical_report.md`(本目录内)
> **配套笔记**:`notes/quick_rrt_summary.md`、`notes/rrt_star_reference.md`、`notes/pso_canonical.md`
> **默认目标**:L2 数值接近(路径长度 ±10%, 规划时间 ±20%)
> **预计工时**:14 天 + 2 天缓冲

---

## 1. 目标与范围

### 1.1 复现目标

从零实现 **6 个 RRT 系列算法**:
1. RRT
2. RRT\*
3. Quick-RRT\* (QRRT\*)
4. PSO-QRRT\*
5. C-QRRT\*(Constraint-QRRT\*)
6. CP-QRRT\*(Constraint-PSO-QRRT\*,论文核心)

在 **3 张测试地图**(Map1/Map2/Map3)上跑通,每组实验 **10 次平均**,数值与论文 Table 2/3 对比。

### 1.2 复现度等级

| 等级 | 路径长度 | 规划时间 | 最大偏转角 | 工时 |
|---|---|---|---|---|
| L1 量级一致 | ±50% | 同数量级 | 触发 | 5-8 天 |
| **L2 数值接近** | **±10%** | **±20%** | **满足约束** | **10-15 天** |
| L3 论文级 | ±5% | ±5% | 完全一致 | 20+ 天 |

**默认目标:L2**。**停止条件**:达成 L2 即停止,不追求 L3。

### 1.3 范围外(明确不实施)

- **不实现 HRM 正/逆运动学**(论文 §2 末段明确声明只做路径规划,不做跟踪控制)
- **不实现 FTL 跟踪控制**
- **不实施实物实验**(论文 §5.4 仅有定性照片,无量化指标)
- **不实现 OMPL / MoveIt 等工业库的完整 API**(只需实现论文算法)

---

## 2. 依赖项与环境

### 2.1 技术栈选型

| 类别 | 工具 | 理由 |
|---|---|---|
| **语言** | Python 3.10+ | 可读性高、生态成熟、社区方案多 |
| **数学** | NumPy 1.26+ | 向量/矩阵/KDTree |
| **空间查询** | SciPy 1.11+ | `scipy.spatial.cKDTree` 加速 Nearest / Near |
| **可视化** | Matplotlib 3.8+ | 路径图、柱线图 |
| **测试** | pytest 7.4+ | 单元测试 |
| **依赖管理** | pip + `requirements.txt` | 固定版本 |

### 2.2 不使用的库

- **任何机械臂/运动学库**(Robotics Toolbox, Pinocchio, Pyroki)— 论文只做质点规划
- **OMPL / MoveIt** — 过度工程
- **PyBullet / FCL** — 通用碰撞,本场景过度

### 2.3 硬件基线

- **操作系统**:Windows 11(论文平台)
- **CPU**:任意现代多核 CPU
- **内存**:≥ 8 GB
- **GPU**:不需要

### 2.4 依赖锁定

```text
# requirements.txt
numpy>=1.26.0
scipy>=1.11.0
matplotlib>=3.8.0
pytest>=7.4.0
```

---

## 3. 架构与代码组织

### 3.1 目录结构

```
code/
├── src/
│   ├── __init__.py
│   ├── core/
│   │   ├── __init__.py
│   │   ├── node.py            # Node 数据结构
│   │   └── tree.py            # Tree(邻接表 + cKDTree 索引)
│   ├── algorithms/
│   │   ├── __init__.py
│   │   ├── base.py            # Algorithm 抽象基类
│   │   ├── rrt.py             # RRT
│   │   ├── rrt_star.py        # RRT*
│   │   ├── qrrt_star.py       # Quick-RRT*
│   │   ├── pso_qrrt_star.py   # PSO-QRRT*
│   │   ├── c_qrrt_star.py     # C-QRRT*
│   │   └── cp_qrrt_star.py    # CP-QRRT*(论文)
│   ├── sampling/
│   │   ├── __init__.py
│   │   └── pso.py             # PSO 采样(基于 notes/pso_canonical.md)
│   │                           # 注:均匀采样逻辑内嵌在 PlannerBase._sample() 中
│   ├── geometry/
│   │   ├── __init__.py
│   │   ├── steer.py           # Steer
│   │   ├── constraint.py      # Constraint + Reset
│   │   └── collision.py       # CollisionFree(2D/3D)
│   └── maps/
│       ├── __init__.py
│       ├── map1.py            # 800×650,2 墙(缺口) + 对角线 + 4 圆
│       ├── map2.py            # 800×650,继承 Map1 墙壁 + 9 圆
│       └── map3.py            # 100×100×120,3D(2 墙 + 1 圆柱)
├── tests/
│   ├── test_steer.py
│   ├── test_collision.py
│   ├── test_constrained_planners.py
│   ├── test_maps.py
│   ├── test_node_tree.py
│   └── test_experiment_correctness.py
├── experiments/
│   ├── run_map.py             # 单算法单地图入口
│   ├── run_simulation1.py     # Sim1:四算法 × 三地图
│   ├── run_simulation2.py     # Sim2:两算法 × 三地图
│   ├── run_ablation.py        # 消融实验(2^3=8 组)
├── results/
│   ├── table2.csv             # 复现 Table 2
│   ├── table3.csv             # 复现 Table 3
│   ├── ablation.csv           # 消融结果
│   └── figures/               # 18 张路径图 + 柱线图
├── requirements.txt
├── pytest.ini
└── README.md
```

### 3.2 公共接口

```python
class Algorithm(ABC):
    """所有算法共享的接口"""
    def __init__(self, **kwargs): ...
    @abstractmethod
    def run(self, start: np.ndarray, goal: np.ndarray, map: Map) -> Path: ...
    def extract_path(self) -> np.ndarray: ...
```

**统一调用**:

```bash
python -m experiments.run_map \
    --map map1 --algo cp_qrrt_star --trials 10 --seed 0
```

### 3.3 关键设计原则

- **算法可独立运行**:每个算法文件包含 `if __name__ == "__main__"` 入口
- **共享 `core.Node` / `core.Tree`**:避免重复实现
- **cKDTree 加速邻居查询**:从 P1 阶段就集成
- **随机种子可复现**:`np.random.seed(seed)` 在每个 trial 开头设置

---

## 4. 数据与参数(关键章节)

### 4.1 论文明示的参数

| 参数 | 值 | 来源 |
|---|---|---|
| Depth $d$ | **2** | §5.2 |
| PSO 群体 $s$ | **20** | §5.2 |
| $\theta_{max}$ | **35°** (= π/6) | §2.2 + §5.1 |
| $\phi_{max}$ | **33.53°** | 公式 (2) 推算 |
| 实验地图 | 2D 800×650 / 3D 100×100×120 | §5.1 |
| 起点/终点 | 详见 `technical_report.md` §3.2 | §5.1 |
| Map2 障碍 | 6 个圆形障碍(中心/半径列表) | §5.1 |
| 实验次数 | 10 次取平均 | §5.1 |

### 4.2 论文未明示的参数(需自行确定)

| 参数 | 2D 默认 | 3D 默认 | 依据 |
|---|---|---|---|
| **RRT 步长 $\delta$** | 20 | 5 | 地图尺度 800/100 |
| **邻域半径 $r$** | 50 | 15 | $\gamma (\log n / n)^{1/d}$, 详见 `notes/rrt_star_reference.md` §4 |
| **$\gamma$ (2D/3D)** | 30 | 15 | 经验值 |
| **目标容差 $tol$** | 20 | 5 | 与 $\delta$ 一致 |
| **最大采样数 $k_{max}$** | 5000 | 5000 | 兜底 |
| **PSO 惯性 $w$** | 0.7 | 0.7 | Shi & Eberhart 经典值 |
| **PSO 学习因子 $c_1, c_2$** | 1.5, 1.5 | 1.5, 1.5 | 经典值 |
| **PSO 阻尼 $w_{Damping}$** | 0.99 | 0.99 | 经典值 |
| **PSO 迭代数 $n$** | 20 | 20 | 与群体一致 |
| **Fitness 权值 $\omega_1$** | 1.0 | 1.0 | 距离项 |
| **Fitness 权值 $\omega_2$** | 1000.0 | 1000.0 | 碰撞项 |
| **碰撞惩罚 $P$** | 1000 | 1000 | 与 $\omega_2$ 一致 |
| **目标偏置概率 $p_{bias}$** | 0.1 | 0.1 | 工程经验 |

**详细推导**见 `notes/pso_canonical.md` §2(PSO 经典参数表)和 `notes/rrt_star_reference.md` §4(邻域半径公式)。

### 4.3 3D 障碍物位置(需读图估算)

论文 Figure 10c 仅给出 Map3 的示意图,**未明确坐标**。复现时需:
1. 估读 Figure 10c 中"两面墙 + 一个圆柱"的坐标;
2. 在 Map3 上跑 CP-QRRT\*,目视对比 Figure 16 的路径形状;
3. 若差异过大,**微调障碍物坐标**直到路径形态接近。

**估算起点**:
- 墙的 z 范围:[0, 60] 和 [60, 120](推测)
- 圆柱中心:(50, 50, 60)(地图中心)
- 圆柱半径:15-20(待定)

### 4.4 参数敏感性分析(P0 阶段,可选)

在进入 P2 前,在 Map1 上对 $\delta$ 和 $r$ 做 3×3 网格搜索:

| $\delta$ \ $r$ | 30 | 50 | 70 |
|---|---|---|---|
| 10 | 测 | 测 | 测 |
| 20 | 测 | **测** | 测 |
| 30 | 测 | 测 | 测 |

**目标**:找到最接近 Table 2 数据的组合(基线 RRT 路径 ≈ 1136)。若 $\delta=20, r=50$ 已能复现到 L1,**跳过**网格搜索,直接进入 P2。

---

## 5. 实施阶段 P1-P7

### 5.1 P1 — 基础设施(1-2 天)

**产出**:
- `code/src/core/node.py` — Node 类(位置、父指针、累计成本)
- `code/src/core/tree.py` — Tree 类(邻接表 + cKDTree 索引)
- `code/src/geometry/steer.py` — Steer 函数(2D/3D 通用)
- `code/src/geometry/collision.py` — CollisionFree(2D 圆 + 线段,3D 圆柱 + 线段)
- `code/src/maps/map1.py`、`map2.py`、`map3.py` — 3 个地图解析器
- `code/tests/test_*.py` — 单元测试

**验证**:
```bash
pytest code/tests/ -v
```
所有测试通过,Steer 距离正确,CollisionFree 边界判断正确。

### 5.2 P2 — RRT + RRT*(2-3 天)

**产出**:
- `code/src/algorithms/rrt.py`
- `code/src/algorithms/rrt_star.py`(标准 RRT*,无 Ancestry)

**验证**:
- Map1 上 RRT 跑通,路径**连续、避障**
- RRT* 路径 < 900(Map1 论文基线 867.21)
- RRT* 路径比 RRT 短(渐近最优性)

**sanity check**:
- Map1 RRT 路径 ≈ 1136 ± 50
- Map1 RRT* 路径 < 900

### 5.3 P3 — Quick-RRT*(2-3 天)

**产出**:
- `code/src/algorithms/qrrt_star.py`
- 实现 `get_ancestors(node, depth=2)` 函数(基于 `notes/quick_rrt_summary.md` §2)
- 扩展 ChooseParent 加入祖先候选(基于 §3)
- 扩展 Rewire 加入祖先重连(基于 §4)

**验证**:
- QRRT* 路径 < 800(Map1 论文 785.06)
- QRRT* 时间 > RRT*(因为祖先 Rewire 开销)

**风险**:
- Ancestry 实现细节歧义:`notes/quick_rrt_summary.md` 标注 [推断] 的部分是间接推断,若结果不对需调整
- 子树成本更新:祖先 Rewire 后需要递归更新所有后代节点的累计成本

### 5.4 P4 — PSO-QRRT*(3-4 天)

**产出**:
- `code/src/sampling/pso.py` — 完整的 PSO 类(基于 `notes/pso_canonical.md` §7)
- `code/src/algorithms/pso_qrrt_star.py` — Algorithm 1 完整实现(应用论文 Algorithm 1 的**修正版**)

**关键参数**:
- $s=20, n=20, w=0.7, c_1=c_2=1.5, w_{Damping}=0.99$
- $\omega_1=1.0, \omega_2=1000, P=1000$
- `get_sample(obj)` 每次返回 gBest 位置

**验证**:
- Map1 PSO-QRRT* 路径 ≈ 765(论文 765.72)
- Map2 PSO-QRRT* 路径 ≈ 762(论文 762.03)
- PSO 树形**集中**于目标方向(目视 Figure 11d)

**调参**:
- 若 Fitness 行为不对(粒子卡在障碍中),调整 $\omega_1/\omega_2$ 比例
- 若早熟收敛,增大 $n$ 到 50

### 5.5 P5 — Constraint + C-QRRT* + CP-QRRT*(3-4 天)

**产出**:
- `code/src/geometry/constraint.py` — Constraint 函数 + Reset
- `code/src/algorithms/c_qrrt_star.py` — QRRT* + Constraint
- `code/src/algorithms/cp_qrrt_star.py` — PSO-QRRT* + Constraint(**论文核心**)

**Constraint 实现关键**:
```python
def constraint(x_new, x_near, phi_max_deg=33.53):
    d_new = x_new - x_near
    d_near = x_near - x_near.parent
    angle = angle_between(d_new, d_near)  # 度
    if angle > phi_max_deg:
        d_new = reset(d_near, d_new, phi_max_deg)  # 旋转到 ±phi_max 边界
        x_new = x_near + d_new / |d_new| * delta
        if not collision_free(x_near, x_new):
            return None  # 重置后仍碰撞,拒绝
    return x_new
```

**验证**:
- 所有带 Constraint 算法的最大偏转角 ≤ 33.53° + 1°
- Map1 CP-QRRT* 路径 ≈ 768(论文 768.94)
- Map1 CP-QRRT* 时间 < 3.5s(论文 2.89s)

### 5.6 P6 — 3D Map3(2-3 天)

**产出**:
- 3D Steer / CollisionFree(线段-圆柱距离)
- Map3 障碍物坐标(从 Figure 10c 估读)
- 6 个算法的 3D 版本

**验证**:
- Map3 CP-QRRT* 路径 ≈ 99.6(论文 99.63)
- Map3 CP-QRRT* 时间 < 1.5s(论文 0.87s)
- 路径形态与 Figure 16 视觉对齐

**风险**:
- 障碍物坐标估读误差大,可能需要**多次试错**

### 5.7 P7 — 报告与对比(2-3 天)

**产出**:
- `code/results/table2.csv`(36 行,4 算法 × 3 地图 × 3 指标)
- `code/results/table3.csv`(18 行,2 算法 × 3 地图 × 3 指标)
- `code/results/figures/` 下 18 张路径图(2D/3D × 6 算法)
- `code/results/figures/bar_line_map1.png` 等柱线图(复现 Figure 18-19)
- `code/results/ablation.csv`(8 组,PSO × Ancestry × Constraint)

**对比脚本**:
```python
# experiments/compare_to_paper.py
reproduced = pd.read_csv('results/table2.csv')
paper = pd.read_csv('reference/table2_paper.csv')
# 计算 % 误差,生成对比报告
```

---

## 6. 验证策略

### 6.1 单元测试(每阶段)

```python
# test_steer.py
def test_steer_2d():
    p1 = np.array([0, 0])
    p2 = np.array([100, 0])
    assert np.allclose(steer(p1, p2, delta=20), [20, 0])
    assert np.allclose(steer(p1, p2, delta=150), [100, 0])

# test_constraint.py
def test_reset_to_boundary():
    # 父方向 (1,0),新方向 (0,1) -> 90° 违反
    # phi_max = 45° -> 应重置到 45° 边界
    d_near = np.array([1, 0])
    d_new = np.array([0, 1])
    result = reset(d_near, d_new, phi_max_deg=45)
    angle = angle_between(result, d_near)
    assert abs(angle - 45) < 1e-3
```

### 6.2 集成测试(每阶段完成后)

```bash
python -m experiments.run_map --map map1 --algo rrt --trials 10
```

输出:路径长度、规划时间、最大偏转角的 median / mean / std。

### 6.3 关键 sanity check(全文必须通过)

| 测试 | 阈值 | 论文值 |
|---|---|---|
| Map1 RRT 路径 | 1136 ± 50 | 1136.81 |
| Map1 QRRT* 路径 | < 800 | 785.06 |
| Map1 CP-QRRT* 路径 | < 800 | 768.94 |
| Map1 CP-QRRT* 时间 | < 3.5s | 2.89s |
| Map1 CP-QRRT* 偏转角 | ≤ 34.53° | 33.53° |
| Map2 CP-QRRT* 路径 | < 800 | 762.03 |
| Map3 CP-QRRT* 路径 | < 110 | 99.63 |

### 6.4 消融实验(2^3=8 组)

| PSO | Ancestry | Constraint | 预期路径(Map1) | 预期时间(s) |
|---|---|---|---|---|
| ✗ | ✗ | ✗ | ~870 (RRT*) | ~0.3 |
| ✗ | ✗ | ✓ | ~870 (无效) | ~0.3 |
| ✗ | ✓ | ✗ | ~785 (QRRT*) | ~2.3 |
| ✗ | ✓ | ✓ | ~772 (C-QRRT*) | ~4.8 |
| ✓ | ✗ | ✗ | ~770 (PSO-RRT*) | ~0.5 |
| ✓ | ✗ | ✓ | ~770 (CP-RRT*,本次未实现) | ~0.5 |
| ✓ | ✓ | ✗ | ~766 (PSO-QRRT*) | ~2.1 |
| **✓** | **✓** | **✓** | **~769 (CP-QRRT\*)** | **~2.9** |

---

## 7. 风险评估与缓解

| 风险 | 概率 | 影响 | 缓解 |
|---|---|---|---|
| 3D 障碍物位置读错 | 高 | Map3 数值偏 | 与 Figure 13(d) 视觉对齐 + 多次试错 |
| `δ/r/tol` 默认值与论文不一致 | 高 | L1 勉强,L2/L3 失败 | P0 阶段做网格搜索 + 报告里写明"使用默认值" |
| PSO 陷入局部最优 | 中 | 路径偏长 | 增 n 到 50, 加随机重启 20% 粒子 |
| 论文排版错误(Steer vs ChooseParent) | 中 | 主循环逻辑错乱 | 报告中显式标注,代码按修正版实现 |
| 碰撞检测性能瓶颈(2D 像素) | 中 | 时间超标 | 切换到 cKDTree / 离散栅格 hash |
| 10 次平均波动大 | 中 | 表格数值不稳 | 增到 30 次,报 median ± std |
| 缺 Python 环境 | 低 | 无法运行 | P0 阶段先验证 `python --version` 和 `pip install` |
| 路径找不到 | 低 | 完全卡死 | 加超时 + 打印 gBest 收敛过程 |
| Ancestry 子树更新漏更新 | 中 | 累计成本错乱 | 写专门的单元测试 |
| Constraint 二次碰撞检查漏做 | 中 | 偏角违反 | 写专门的单元测试(同角度违反后必须拒绝) |

---

## 8. 交付物清单

### 8.1 文档交付物(本计划书完成后)

- ✅ `technical_report.md` — 论文精读(精简版,3000+ 字)
- ✅ `reproduction_plan.md` — 本文档(5000+ 字)
- ✅ `notes/quick_rrt_summary.md` — Quick-RRT* 精读
- ✅ `notes/rrt_star_reference.md` — RRT* 精读
- ✅ `notes/pso_canonical.md` — PSO 经典参数

### 8.2 代码交付物(实施阶段完成后)

- `code/src/` — 完整实现
- `code/tests/` — 单元测试
- `code/experiments/` — 实验入口
- `code/results/table2.csv` — Table 2 复现
- `code/results/table3.csv` — Table 3 复现
- `code/results/ablation.csv` — 消融结果
- `code/results/figures/*.png` — 18+ 张可视化
- `code/README.md` — 运行说明

### 8.3 最终对比报告

`reproduction_report.md`(P7 阶段产出):
- 复现 Table 2/3 vs 论文 Table 2/3 误差分析
- 关键 sanity check 通过情况
- 消融实验结论
- 与论文差异原因的推测

---

## 9. 时间表

```
M0 ── 计划完成                        [已完成]
M1 ── 3 份 notes                       [已完成]
M2 ── technical_report.md              [已完成]
M3 ── reproduction_plan.md             [已完成]  ← 当前
M4 ── P1 基础设施(Map/Node/Steer)      [1-2 天]
M5 ── P2 RRT + RRT*                    [2-3 天]
M6 ── P3 QRRT* + Ancestry              [2-3 天]
M7 ── P4 PSO-QRRT* + 调参              [3-4 天]
M8 ── P5 Constraint + C/CP             [3-4 天]
M9 ── P6 Map3(3D)                      [2-3 天]
M10 ─ P7 报告与对比                    [2-3 天]
                              总计 ~16 天(L2 目标)
```

**关键里程碑**:
- **M6 结束**:RRT → RRT* → QRRT* 三个 baseline 跑通(占总工作 30%)
- **M8 结束**:CP-QRRT* 跑通(论文核心算法实现)
- **M10 结束**:全数据复现 + 报告完成

---

## 附录 A 参考文献清单

1. **CP-QRRT\***:Wang, T.; Ma, G.; Xu, L.; Yu, R. (2025). Sensors 25(5):1490. DOI:10.3390/s25051490
2. **Quick-RRT\***:Jeong, I.-B.; Lee, S.-J.; Kim, J.-H. (2019). Expert Systems with Applications 123:82-90. DOI:10.1016/j.eswa.2018.10.024
3. **RRT\***:Karaman, S.; Frazzoli, E. (2011). IJRR 30(7):846-894. DOI:10.1177/0278364911406761. arXiv:1105.1186
4. **PSO 经典**:Kennedy, J.; Eberhart, R. (1995). IEEE ICNN.
5. **PSO 惯性权重**:Shi, Y.; Eberhart, R. (1998). IEEE CEC.
6. **PSO 收敛性分析**:Clerc, M.; Kennedy, J. (2002). IEEE Trans. Evol. Comput. 6(1):58-73.
7. **MDA + RRT**(论文 ref 27):Jia, Q. et al. (2022). Expert Systems with Applications 193:116379.

## 附录 B 默认参数完整列表

```yaml
# 2D 默认参数(Map1, Map2)
delta: 20.0              # 步长
radius: 50.0             # 邻域半径
gamma: 30.0              # 邻域半径系数
tol: 20.0                # 目标容差
k_max: 5000              # 最大采样数
p_bias: 0.1              # 目标偏置概率

# 3D 默认参数(Map3)
delta: 5.0
radius: 15.0
gamma: 15.0
tol: 5.0
k_max: 5000
p_bias: 0.1

# PSO 参数(2D/3D 共用)
s: 20                    # 粒子数
n_iter: 20               # 迭代数
w: 0.7                   # 惯性
w_damping: 0.99          # 阻尼
c1: 1.5                  # 个体学习因子
c2: 1.5                  # 全局学习因子
omega1: 1.0              # 距离项权值
omega2: 1000.0           # 碰撞项权值
P: 1000.0                # 碰撞惩罚

# HRM 约束参数
theta_max_deg: 35.0      # 最大关节角
phi_max_deg: 33.53       # 最大路径偏转角
segment_length: 20.0     # 段长(2D,与 delta 一致)

# Quick-RRT* / PSO-QRRT* / CP-QRRT* 共享
depth: 2                 # 祖先回溯深度
```

## 附录 C 实验运行脚本示例

```bash
# 1. 单算法单地图
python -m experiments.run_map --map map1 --algo cp_qrrt_star --trials 10 --seed 0

# 2. Simulation 1 完整(4 算法 × 3 地图)
python -m experiments.run_simulation1 --output results/table2.csv

# 3. Simulation 2 完整(2 算法 × 3 地图)
python -m experiments.run_simulation2 --output results/table3.csv

# 4. 消融实验(8 组)
python -m experiments.run_ablation --output results/ablation.csv

# 5. 单元测试
pytest code/tests/ -v

# 6. 生成对比图
python -m experiments.compare_to_paper --output results/comparison_report.md
```

---

**计划书版本**:v1.0
**作者**:基于 Explore 子代理调研 + 用户决策生成
**最后更新**:M3 完成
