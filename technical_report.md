# CP-QRRT\* 技术报告

> **论文**:Wang, T.; Ma, G.; Xu, L.; Yu, R. *CP-QRRT\*: A Path Planning Algorithm for Hyper-Redundant Manipulators Considering Joint Angle Constraints*. **Sensors** 2025, 25(5), 1490.
> **DOI**:10.3390/s25051490
> **报告版本**:v1.0(基于 minerU vlm 模式抽取的 Markdown 版论文)
> **报告深度**:精简版,聚焦算法核心 + 实验结果

---

## 1. 摘要与贡献

**问题**:超冗余机械臂(HRM)在密闭空间作业时,传统 RRT 系列算法存在三大缺陷——(a) 不能满足最大关节角约束;(b) 路径冗余;(c) 规划时间长。

**方法**:本文提出 **CP-QRRT\***,三阶段集成:
1. **PSO 引导采样**:用粒子群优化 RRT 的随机采样,使树扩展更具方向性;
2. **Quick-RRT\* 祖先回溯**:在 RRT\* 基础上回溯 X_near 的祖先节点作为候选父节点,跳出 RRT\* 的局部最优;
3. **Constraint 模块**:在每次 NewVertex 后检验路径偏转角,若超过阈值 $\phi_{max}=33.53°$ 则用 Reset 函数将方向重定向到边界。

**结果**:在三张测试地图(Map1/Map2/Map3)上,CP-QRRT\* 的路径长度与 C-QRRT\* 相当(差异 < 2%),但**规划时间仅为其 53-61%**,且**满足关节角约束**。

**核心数字快照**:

| 指标 | C-QRRT\* | CP-QRRT\* | 改善 |
|---|---|---|---|
| Map1 规划时间 | 4.76s | 2.89s | **-39.3%** |
| Map2 规划时间 | 6.84s | 3.89s | **-43.1%** |
| Map3 规划时间 | 1.64s | 0.87s | **-47.0%** |
| Map1 路径长度 | 772.60 | 768.94 | -0.5% |
| Map2 路径长度 | 770.32 | 762.03 | -1.1% |
| Map3 路径长度 | 101.62 | 99.63 | -2.0% |
| 最大偏转角 | 30.55° | 33.53° | 满足 ≤ 33.53° |

---

## 2. 算法核心

### 2.1 HRM 结构与几何约束(§2)

HRM 由多节椎骨(vertebral segments)通过万向节(universal joint)串联而成,每节长度 $L_i$,相邻两节通过绳索驱动实现偏转。物理上,**最大偏转角 $\phi_{max}$ 受到机械干涉约束**——若两段间夹角超过阈值,相邻段因机械干涉无法继续旋转。

论文推导了从 $\theta_{max}$(关节最大角度)到 $\phi_{max}$(路径最大偏转角)的几何关系。当步长等于段长($L_{path} = L_i$)时,公式 (2) 化简为:

$$\phi_{max} = 2\left[\phi_{max} - \arcsin\left(\frac{\sin\phi_{max}}{2}\right)\right] \quad (2)$$

论文 Table 1 给出不同比例系数 $k$ 下 $\phi_{max}$ 的数值,**$k=1$ 时 $\phi_{max} \approx 33.53°$**——这是本论文仿真中的**核心约束阈值**。

**FTL 简化**:论文采用 Follow-The-Leader 策略,只规划末端执行器路径,机械臂的跟踪控制不展开(论文 §2 末段明确声明 "this paper focuses exclusively on the path planning aspect")。

### 2.2 RRT → RRT\* → Quick-RRT\* 演进(§3)

| 算法 | 关键改进 | 时间复杂度 | 路径质量 |
|---|---|---|---|
| **RRT** | 随机采样 + 最近邻扩展 + 无碰扩展 | O(n log n) | 次优 |
| **RRT\*** | + ChooseParent(邻域内最小成本父节点) + Rewire(邻域内优化连接) | O(n log n) | 渐近最优 |
| **Quick-RRT\*** | + Ancestry 搜索(X_near 父链 d 步祖先也作候选父节点) | O(n·d) | 路径更短 |

**Quick-RRT\* 关键假设**:三角不等式——$\text{cost}(ancestor, X_{new}) \le \text{cost}(ancestor, X_{near}) + \text{cost}(X_{near}, X_{new})$。当成立时,祖先作为父节点可能比 $X_{near}$ 路径更短。

论文采用 **Depth = 2** 的祖先回溯(见 Algorithm 1 第 9 行)。

### 2.3 PSO-QRRT\* 主算法(§4.1)

PSO-QRRT\* = PSO 采样 + RRT\* + Quick-RRT\* 的 Ancestry 增强。

#### 速度/位置更新(公式 5-6)

$$v_i^{new} = w \cdot v_i^{old} + c_1 r_1 (pbest_i - pos_i) + c_2 r_2 (gbest - pos_i) \quad (5)$$
$$pos_i^{new} = pos_i^{old} + v_i^{new} \quad (6)$$

其中 $r_1, r_2 \sim U(0,1)$。

#### 适应度函数(公式 7-8)

$$Fitness = \omega_1 \cdot DistanceToGoal + \omega_2 \cdot CollisionPenalty \quad (7)$$

$$CollisionPenalty = \begin{cases} P & \text{若发生碰撞} \\ 0 & \text{若不碰撞} \end{cases} \quad (8)$$

#### GetSample 函数(Algorithm 2)

每次 RRT 迭代调用一次 GetSample:
1. 初始化 $s$ 个粒子的位置、速度、pBest、gBest;
2. 迭代 $n$ 次,按公式 (5)(6) 更新;
3. 每代用 Fitness 公式 (7)(8) 评估;
4. 返回 gBest 位置作为 $x_{rand}$。

**PSO 参数**(论文 §5.2 明确):
- 粒子数 $s = 20$
- Depth $d = 2$
- 其他参数($\omega, c_1, c_2$, 迭代数 $n$ 等)未明示,需参考经典 PSO 文献(见 `notes/pso_canonical.md`)。

#### PSO-QRRT* 主循环(Algorithm 1)

```
INPUT: map, x_init, x_goal, k_max, tol, δ, d, r
1.  V ← {x_init}, E ← ∅
2.  for i = 1 to k_max:
3.      x_rand ← GetSample(obj)            # PSO 采样
4.      x_near ← Nearest(V, x_rand)
5.      x_new ← NewVertex(x_near, x_rand, δ)
6.      if CollisionFree(x_near, x_new):
7.          X_neighbor ← Near(x_new, V, r)
8.          X_ancestry ← Ancestry(x_near, V, d)  # 深度 d 祖先
9.          x_p ← ChooseParent(x_new, x_near, X_neighbor ∪ X_ancestry)
10.         σ_p ← Steer(x_p, x_new)        # ⚠️ 论文此处排版错误,原文写 ChooseParent
11.         T ← Reconnect(x_new, x_p, σ_p, T)
12.         T ← Rewire(x_new ∪ X_ancestry, X_neighbor)  # 祖先也参与 Rewire
13.         if Distance(x_new, x_goal) < tol: return T
14. return T
```

> ⚠️ **论文排版错误**:Algorithm 1 第 10 行原文写 `σ_p ← ChooseParent(...)`,**应为 `σ_p ← Steer(x_p, x_new)`**(与 RRT* 伪代码一致,见 `notes/rrt_star_reference.md`)。

### 2.4 Constraint Module(§4.2 + Algorithm 4)

在 PSO-QRRT\* 流程的 `CollisionFree` 与 `Near` 之间插入 Constraint 处理:

```
Algorithm 4 Constraint(x_rand, x_near, T):
1. d_new  = x_new - x_near
2. d_near = T(x_near.parent) - x_near
3. if arccos(d_new · d_near / |d_new||d_near|) > φ_max:
4.     d_new = Reset(d_near, d_new, φ_max)   # 旋转到 ±φ_max 边界
5.     x_new = x_near + d_new · δ
6. return x_new
```

**Reset 行为**(论文 Figure 9 + 文字描述):
- 当新方向与父方向夹角 > $\phi_{max}$ 时,**不允许直接接受 $x_{new}$**;
- 而是将 $d_{new}$ 重置为从 $d_{near}$ 旋转 $\pm\phi_{max}$ 后的方向;
- 重置后必须**再次**做 CollisionFree(防止偏向障碍)。

### 2.5 CP-QRRT\* 主循环(Algorithm 3)

在 Algorithm 1 基础上,在 `CollisionFree` 后、 `Near` 前插入 Constraint 步骤,形成 CP-QRRT\*。论文第 14 行同样存在排版错误(`σ_p ← ChooseParent` 应为 `Steer`)。

### 2.6 三个组件的协同

| 组件 | 角色 | 节省时间的机制 |
|---|---|---|
| **PSO 采样** | 引导 $x_{rand}$ 接近目标,减少无效扩展 | 树的方向性提升 → 收敛更快 |
| **Ancestry 回溯** | 候选父节点跨邻域边界,提升路径质量 | 不直接节省时间,但降低 Rewire 频率 |
| **Constraint** | 拒绝违规方向,避免后段修正 | 早期约束 → 后期 Rewire 命中更多可行方向 |

**CP-QRRT\* 时间优势的来源**:PSO 的方向性使树在地图中**集中**于目标方向,Rewire 触发率显著降低(见论文 Table 2/3 数值)。

---

## 3. 实验与结果(§5)

### 3.1 实验环境

- **平台**:Windows 11, Intel Core i9-8950HK @ 2.90 GHz, 16 GB RAM
- **编程语言**:论文**未明确声明**(基于 2D 圆形障碍渲染与 Figure 18/19 的柱状图样式,推测为 MATLAB)
- **每组实验**:10 次独立试验取平均

### 3.2 三张测试地图

| 地图 | 维度 | 尺寸 | 起点 | 终点 | 障碍物 |
|---|---|---|---|---|---|
| **Map1** | 2D | 800 × 650 | (200, 650) | (600, 40) | 两条水平墙 + 一条对角线 |
| **Map2** | 2D | 800 × 650 | (200, 650) | (600, 40) | 6 个圆形障碍(详见下表) |
| **Map3** | 3D | 100 × 100 × 120 | (30, 0, 60) | (30, 90, 60) | 两面墙 + 一个圆柱(具体位置需读图估算) |

**Map2 圆形障碍(中心, 半径)**:

| 序号 | X | Y | 半径 |
|---|---|---|---|
| 1 | 200 | 550 | 100 |
| 2 | 400 | 350 | 150 |
| 3 | 500 | 250 | 50 |
| 4 | 600 | 150 | 100 |
| 5 | 700 | 50 | 50 |
| 6 | 800 | 250 | 100 |

**关键参数**(§5.2 明示):
- Depth $d = 2$
- PSO 群体 $s = 20$
- 关节角 $\theta_{max} = 35°$ → 路径偏转角 $\phi_{max} = 33.53°$
- 隐含参数($\delta, r, tol, w, c_1, c_2$ 等)需自行确定(见 `reproduction_plan.md` 第 5 章)

### 3.3 Simulation 1(Table 2,无 Constraint)

| Map | 指标 | RRT | RRT* | QRRT* | PSO-QRRT* |
|---|---|---|---|---|---|
| **Map1** | 路径长度 | 1136.81 | 867.21 | 785.06 | **765.72** |
| | 规划时间(s) | **0.09** | 0.29 | 2.30 | 2.06 |
| | 最大偏转角(°) | 127.68 | 86.91 | 53.77 | 37.82 |
| **Map2** | 路径长度 | 984.68 | 862.83 | 778.61 | **762.03** |
| | 规划时间(s) | **0.21** | 0.34 | 2.64 | 2.24 |
| | 最大偏转角(°) | 118.60 | 88.57 | 44.07 | 42.39 |
| **Map3** | 路径长度 | 201.72 | 137.64 | 99.69 | **95.07** |
| | 规划时间(s) | 0.16 | **0.20** | 0.78 | 0.64 |
| | 最大偏转角(°) | 130.73 | 112.68 | 57.91 | 43.70 |

**关键观察**:
- PSO-QRRT* 路径最短,规划时间优于 QRRT* 约 10-15%;
- **但所有四种算法的最大偏转角均超过 33.53°** → **不能直接用于 HRM**,必须引入 Constraint。

### 3.4 Simulation 2(Table 3,带 Constraint)

| Map | 指标 | C-QRRT* | CP-QRRT* | 改善 |
|---|---|---|---|---|
| **Map1** | 路径长度 | 772.60 | **768.94** | -0.5% |
| | 规划时间(s) | 4.76 | **2.89** | **-39.3%** |
| | 最大偏转角(°) | 30.55 | 33.53 | **满足约束** |
| **Map2** | 路径长度 | 770.32 | **762.03** | -1.1% |
| | 规划时间(s) | 6.84 | **3.89** | **-43.1%** |
| | 最大偏转角(°) | 28.76 | 31.64 | **满足约束** |
| **Map3** | 路径长度 | 101.62 | **99.63** | -2.0% |
| | 规划时间(s) | 1.64 | **0.87** | **-47.0%** |
| | 最大偏转角(°) | 33.53 | 33.48 | **满足约束** |

**核心结论**:
- CP-QRRT* 路径 ≈ C-QRRT*(差异 < 2%),**时间仅 53-61%**;
- 所有带 Constraint 的算法偏转角 ≤ 33.53°,**满足 HRM 可行性**;
- Map1/Map2 中 CP-QRRT* 偏转角接近 33.53° 上限,说明 Constraint 模块**被频繁触发**(因 PSO 推动树向目标生长,易逼近角度极限)。

### 3.5 实物实验(§5.4)

- **平台**:真实 HRM 系统(白色封闭实验台 + 内部机械臂)
- **实验**:沿 CP-QRRT* 规划路径做 path tracking,在 $t=0/15/30/45s$ 记录四帧
- **结果**:仅定性描述(末端轨迹"与规划路径有微小偏差"),**没有量化指标**

---

## 4. 复现疑点(关键风险)

### 4.1 论文未提供代码

- **Data Availability Statement**:"For further inquiries, please contact the corresponding author."(无外部数据/代码)
- 复现**完全依赖伪代码** + Table 2/3 + 论文 Figure 10 的障碍物坐标

### 4.2 缺失参数(论文未明示)

| 参数 | 复现影响 | 推断依据 |
|---|---|---|
| 步长 $\delta$ | 路径长度、时间 | 地图尺度(2D=800, 3D=100) |
| 邻域半径 $r$ | 时间、收敛速度 | Karaman 2011 公式 $\gamma(\log n/n)^{1/d}$ |
| 目标容差 $tol$ | 终止时间 | 与 $\delta$ 一致 |
| PSO $w, c_1, c_2$ | 采样方向性 | 经典值(0.7/1.5/1.5) |
| PSO 迭代数 $n$ | 单次采样时间 | 群体 20 → n=20 |
| $\omega_1, \omega_2, P$ | Fitness 行为 | 距离归一化, 碰撞强惩罚 |

详见 `reproduction_plan.md` 第 5 章。

### 4.3 论文排版错误

- **Algorithm 1 第 10 行** + **Algorithm 3 第 14 行**:`σ_p ← ChooseParent(...)` 应为 `Steer(x_p, x_new)`(高置信度)
- 复现时按**修正版**实现

### 4.4 3D 障碍物位置(未明确)

- 论文只给 Figure 10c 的示意图,未提供 Map3 障碍物的精确坐标
- 复现时需要**目测估算** + 与 Figure 13(d) 路径视觉对齐

### 4.5 复现度等级

| 等级 | 路径长度 | 规划时间 | 最大偏转角 | 工时 |
|---|---|---|---|---|
| L1 量级一致 | ±50% | 同数量级 | 触发 | 5-8 天 |
| **L2 数值接近** | **±10%** | **±20%** | **满足** | **10-15 天** |
| L3 论文级 | ±5% | ±5% | 完全一致 | 20+ 天 |

**默认目标:L2**。

---

## 5. 关键图表索引

| 编号 | 内容 | 用途 |
|---|---|---|
| Figure 1 | HRM 机械结构(驱动系统/本体/末端) | 背景图,无需复现 |
| Figure 2 | 椎体段 + 万向节连接细节 | 几何约束直观图 |
| Figure 3 | 路径偏角与关节角几何关系 | 配合公式 (1)(2) |
| Figure 4-7 | RRT/RRT\*/QRRT\* 流程与对比 | 概念图 |
| Figure 8 | Fitness 评估流程 | 概念图 |
| Figure 9 | Constraint 模块几何示意 | 配合 Algorithm 4 |
| **Figure 10** | **Map1/2/3 障碍物布局** | **必须复现** |
| **Figure 11-13** | **各算法路径可视化(Sim1)** | **必须复现** |
| **Figure 14-16** | **C-QRRT\*/CP-QRRT\* 路径(Sim2)** | **必须复现** |
| Figure 17 | 实物实验照片 | 硬件部分,无需复现 |
| **Figure 18-19** | **柱线对比图** | **必须复现** |
| **Table 1** | **(k, N, $\phi_{max}$) 关系** | 必须复现公式 (2) |
| **Table 2** | **Sim1 四算法三地图三十六数据** | **核心复现目标** |
| **Table 3** | **Sim2 两算法三地图十八数据** | **核心复现目标** |

---

## 附录 A 公式速查

| 编号 | 公式 | 说明 |
|---|---|---|
| (1) | $\theta_{max} = 2\phi_{max} - \beta_2 - \beta_1$ | 关节角与偏转角基础关系 |
| (2) | $\theta_{max} = 2[\phi_{max} - \arcsin(\sin\phi_{max}/2)]$ | k=1 化简式 |
| (3) | $\theta_{end} = ...$ | k<1 端点情形 |
| (4) | $\theta_{mid} = ...$ | k<1 中点情形 |
| (5) | $v_i^{new} = w v_i^{old} + c_1 r_1 (pbest_i - pos_i) + c_2 r_2 (gbest - pos_i)$ | PSO 速度更新 |
| (6) | $pos_i^{new} = pos_i^{old} + v_i^{new}$ | PSO 位置更新 |
| (7) | $Fitness = \omega_1 \cdot DistanceToGoal + \omega_2 \cdot CollisionPenalty$ | 适应度函数 |
| (8) | $CollisionPenalty = P$ if 碰撞 else 0 | 碰撞惩罚 |

---

## 附录 B 参考资料

1. **CP-QRRT\* 主论文**:`C:\Users\Xxs\Desktop\复现CPQRT\sensors-25-01490_vlm.md`
2. **Quick-RRT\* 精读**:`C:\Users\Xxs\Desktop\复现CPQRT\notes\quick_rrt_summary.md`
3. **RRT\* 精读**:`C:\Users\Xxs\Desktop\复现CPQRT\notes\rrt_star_reference.md`
4. **PSO 经典参数**:`C:\Users\Xxs\Desktop\复现CPQRT\notes\pso_canonical.md`
5. 论文 DOI:10.3390/s25051490
6. Quick-RRT\* DOI:10.1016/j.eswa.2018.10.024
7. RRT\* arXiv:1105.1186
