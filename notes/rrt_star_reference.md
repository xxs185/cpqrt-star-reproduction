# RRT* 精读笔记:Karaman & Frazzoli, 2011

> 来源:Sampling-based algorithms for optimal motion planning, *International Journal of Robotics Research* 30(7):846-894, 2011, DOI: 10.1177/0278364911406761;arXiv preprint 1105.1186。
> 用途:支撑复现 CP-QRRT* 论文(MDPI Sensors 2025, sensors-25-01490)对 RRT* 子过程的实现细节。
> 抽取范围:Algorithm 4(RRT\* 主体)、Algorithm 2(Near / Steer / CollisionFree 等原语)、Definition 3(Asymptotic Optimality)、Theorem 38(RRT* 渐近最优条件)、k-nearest RRT* 条件、邻域半径推导。

---

## 1. RRT* 完整算法(算法 4,原文 §3.3)

RRT* 在 RRT 的 Sample → Nearest → Steer → Insert 框架上,加入两个增量操作:ChooseParent(在 x_new 的邻域内选累计代价最小的父节点)和 Rewire(以 x_new 为中转缩短邻域内节点的路径)。主循环的伪代码直接对应原文 Algorithm 4:

```python
def RRT_star(V, E, x_init, x_goal, N, eta, gamma_RRTstar, obstacle_free):
    """N: 最大采样数;eta: 步长上限;gamma_RRTstar: 邻域半径系数。
    V/E 以 x_init 初始化,空边集;Cost(v)=0 for v=x_init.
    返回图 G = (V, E)。"""
    V = {x_init}
    E = set()
    cost = {x_init: 0.0}
    parent = {x_init: x_init}

    for i in range(1, N + 1):
        x_rand  = sample_free(i)            # 在 X_free 均匀采样
        x_near  = nearest(G, x_rand)        # 欧氏距离最近节点
        x_new   = steer(x_near, x_rand, eta)# 沿 x_near→x_rand 不超过 eta
        if not obstacle_free(x_near, x_new):
            continue

        V.add(x_new)
        # --- ChooseParent:在 x_new 的邻域内挑代价最小的父节点 ---
        r_n = min(gamma_RRTstar * (math.log(len(V)) / len(V)) ** (1.0 / d), eta)
        X_near = near(G, x_new, r_n)

        x_min   = x_near
        c_min   = cost[x_near] + line_cost(x_near, x_new)
        for x_near_node in X_near:
            if (obstacle_free(x_near_node, x_new)
                and cost[x_near_node] + line_cost(x_near_node, x_new) < c_min):
                x_min = x_near_node
                c_min = cost[x_near_node] + line_cost(x_near_node, x_new)

        E.add((x_min, x_new))
        parent[x_new] = x_min
        cost[x_new]   = c_min

        # --- Rewire:检查 X_near 中是否经 x_new 中转能缩短 ---
        for x_near_node in X_near:
            if (obstacle_free(x_new, x_near_node)
                and cost[x_new] + line_cost(x_new, x_near_node) < cost[x_near_node]):
                x_parent = parent[x_near_node]
                E.discard((x_parent, x_near_node))  # 删除旧边
                E.add((x_new, x_near_node))
                parent[x_near_node] = x_new
                cost[x_near_node]   = cost[x_new] + line_cost(x_new, x_near_node)

    return G
```

注意三处实现要点:
- 父节点候选是 `X_near` ∪ {x_nearest}——起点一定是 Nearest,这样可以处理 X_near 为空(或只有 x_nearest)的退化情形。
- ChooseParent 与 Rewire 的比较是**严格小于**(`<`),首次 `x_nearest` 即被覆盖。
- Rewire 删除的是 `(x_parent, x_near_node)` 这条边并替换为 `(x_new, x_near_node)`,在 E 是有向集合时务必保证删除成功,否则需维护 parent 字典自检。

---

## 2. ChooseParent(关键函数)

对应原文 ChooseParent 段(Algorithm 4 中 5–8 行)。规范表述:对 x_new 的邻域 `X_near` 中**每一个**节点都评估是否能成为更优父节点,选累计代价 `Cost(x_near) + c(Line(x_near, x_new))` 最小者;若没有任何 x_near 满足(全部碰撞或全部更贵),则用 `x_nearest` 作父。**必须**在评估前做碰撞检测(原文中为 `CollisionFree(x_near, x_new)`,论文中笔误作 `ObtacleFree`——以 CollisionFree 为准)。

```python
def choose_parent(X_near, x_nearest, x_new, cost, line_cost, collision_free):
    """返回 (x_min, c_min)。"""
    x_min = x_nearest
    c_min = cost[x_nearest] + line_cost(x_nearest, x_new)
    for x_n in X_near:
        if not collision_free(x_n, x_new):
            continue
        c_candidate = cost[x_n] + line_cost(x_n, x_new)
        if c_candidate < c_min:
            x_min = x_n
            c_min = c_candidate
    return x_min, c_min
```

边界:
- 当 X_near 为空(初版 RRT 阶段 / 节点数极少),退化为 RRT,选 x_nearest。
- `Cost` 默认为**从 start 的累计路径代价**(加法形式),论文中假设可加路径成本 `c(Line(u,v))`。
- 选择**不需要**额外计算可达性——`Cost(v)` 本身是已维护的字段,Rewire 过程中实时更新。

---

## 3. Rewire(关键函数)

对应原文 Rewire 段(Algorithm 4 中 10–14 行)。对**邻域内每个**节点,若 `Cost(x_new) + c(Line(x_new, x_near)) < Cost(x_near)` 且无碰撞,则把 x_near 的父节点重置为 x_new。规范 Python 伪代码:

```python
def rewire(X_near, x_new, E, parent, cost, line_cost, collision_free):
    """原地修改 E/parent/cost。"""
    for x_n in X_near:
        if not collision_free(x_new, x_n):
            continue
        c_via_new = cost[x_new] + line_cost(x_new, x_n)
        if c_via_new < cost[x_n]:
            x_parent = parent[x_n]   # 原父节点
            E.discard((x_parent, x_n))
            E.add((x_new, x_n))
            parent[x_n] = x_new
            cost[x_n]   = c_via_new
```

要点:
- **每个邻域节点都要检查**(论文明确写 `ForEach x_near ∈ X_near`)。
- **重连条件**:经 x_new 中转的累计代价严格更小。复现时**不要**写 `<=`,否则会出现同 cost 反复重连导致不稳定。
- 删边:必须用 E 的有向删除(RRT* 树是有向树,边方向为 parent → child)。
- 论文中先做 `CollisionFree(x_new, x_near)`,**方向写反但等价**,因为直线段碰撞检测是双向的。
- Rewire 中被更新的 `cost` 会作为后续节点的 `Cost(x_near)`,因此 Rewire 后再做一次 Rewire 理论上仍可能更优——但论文对每个 x_near 只检查一次;复现按原文实现即可。

---

## 4. 邻域半径公式

原文行 \ref{line:RRT*neighbors}:

$$
r(|V|) = \min\!\left\{\gamma_{\mathrm{RRT}^*}\left(\frac{\log|V|}{|V|}\right)^{1/d},\ \eta\right\}
$$

- $d$:配置空间维度(2D 时 $d=2$,3D 时 $d=3$)。
- $|V|$:**当前树节点数**(注意是树节点总数,不是采样数 i;论文中 $i=1,\ldots,N$ 循环, $N$ 次循环后 $|V| = N+1$,复现用 `len(V)` 即可)。
- $\eta$:`Steer` 步长上限(即 RRT 经典步长 $\delta$);当半径超过 $\eta$ 时按 $\eta$ 截断——这是 RRT* 与 RRG 的关键区别(防过远跳跃)。
- $\gamma_{\mathrm{RRT}^*}$:常数,论文 Theorem 38 要求

$$
\gamma_{\mathrm{RRT}^*} > \gamma_{\mathrm{RRT}^*}^* = \bigl(2(1+1/d)\bigr)^{1/d}\left(\frac{\mu(\X_{\mathrm{free}})}{\zeta_d}\right)^{1/d}
$$

其中 $\mu(\X_{\mathrm{free}})$ 是自由空间体积,$\zeta_d$ 是 $d$ 维单位球体积($\zeta_2 = \pi$,$\zeta_3 = 4\pi/3$)。

**复现常用经验值**(论文未直接给数值,基于理论下界简化):
- 2D:常取 $\gamma_{\mathrm{RRT}^*} = 2.0 \cdot \sqrt{\mu(\X_{\mathrm{free}})/\pi}$ 或在 `[2·sqrt(area), 6·sqrt(area)]` 区间;若地图面积归一化为 1,则 $\gamma \in [1.0, 3.0]$ 是常见选择。
- 3D:$\gamma \approx 2.0 \cdot (\mu(\X_{\mathrm{free}})/(4\pi/3))^{1/3}$ 的数量级,常取 $\gamma \in [3.0, 6.0]$。
- **CP-QRRT* 复现的实用近似**:很多实现(包括原论文后续工作)直接用 $\gamma = 2$ 或将 $\eta$ 设得足够大,令 `min{...}` 的第一项起决定作用;若 $\eta$ 较小,则需相应放大 $\gamma$。

由于 $\mu(\X_{\mathrm{free}})$ 难求,实践中**常把 $\gamma$ 当作可调超参**——只要它"足够大"满足渐近最优即可。原论文理论值只是下界,实际中略大更稳。

---

## 5. 终止条件

原论文以固定迭代 $N$ 作为终止(行 \ref{line:iteration_start} `For i = 1, …, N`),为统一分析。但实际 RRT* 实现中标准终止:

1. **达到最大采样数 $k_{\max}$**:论文中的 $N$。
2. **找到目标容差内节点**:若 $\exists x_v \in V$ 使 $\|x_v - x_{\text{goal}}\| \le \varepsilon$(goal region),即返回路径。
3. **目标偏置采样(goal biasing)**:为加速,常以概率 $p_{\text{goal}} \in [0.05, 0.20]$ 直接把 $x_{\text{rand}}$ 设为 $x_{\text{goal}}$。原文没有强制要求,但在 RRT/RRT* 实际工程中是标准做法——论文中 RRT 算法本身允许 `SampleFree` 包含 goal。

**复现 CP-QRRT\* 时**:沿用 RRT* 主循环 + 目标容差退出;CP-QRRT* 加入 PSO 采样和约束采样(ConstrainedSample),termination 不变,只是采样步骤被替换。

---

## 6. 渐近最优性(Definition 3 + Theorem 38)

**定义**(Definition 3, §4.2):设 $Y_N^{\Alg}$ 为算法 N 次迭代后返回图中最低代价解的成本。算法 $\Alg$ 是**渐近最优**的,若对任何存在 $\delta$-弱间隙最优解的路径规划问题,

$$
\Pr\!\left(\limsup_{N \to \infty} Y_N^{\Alg} = c^*\right) = 1,
$$

其中 $c^*$ 是最优路径成本。

**RRT\* 的渐近最优定理**(Theorem 38, §4.2):若

$$
\gamma_{\mathrm{RRT}^*} > \bigl(2(1+1/d)\bigr)^{1/d}\bigl(\mu(\X_{\mathrm{free}})/\zeta_d\bigr)^{1/d},
$$

则 RRT* 渐近最优,即**采样数 $N \to \infty$ 时,返回路径代价几乎必然收敛到 $c^*$**。

**k-nearest RRT***(Theorem 39):若 $k_{\mathrm{RRT}^*} > 2^{d+1} e (1+1/d)$,则 k-nearest 版本渐近最优。

**复现意义**:只需知道"$N$ 足够大时路径收敛到最优",**不要重证**。当 $\gamma$ 满足条件时,实践上 $N \in [1000, 20000]$ 即可在 2D/3D benchmark 看到明显收敛。

**对比**:Theorem 32 证明标准 RRT **不是**渐近最优(最优解代价的 limsup 严格大于 $c^*$,概率 1)——这正是 RRT* 存在的动机。

---

## 7. 复现默认参数(2D 与 3D)

| 参数 | 2D 经验值 | 3D 经验值 | 论文来源 |
|---|---|---|---|
| 步长 $\eta$ (Steer 上限) | $1.0\text{-}5.0$(环境尺度归一化后) | $1.0\text{-}3.0$ | Algorithm 4 中作为 $\eta$ 截断;原论文未给具体值 |
| 邻域半径系数 $\gamma_{\mathrm{RRT}^*}$ | $\gamma = 2\sqrt{\mu(\X_{\mathrm{free}})/\pi}$,量级 $\sim 1\text{-}3$ | $\gamma = 2(\mu(\X_{\mathrm{free}})/(4\pi/3))^{1/3}$,量级 $\sim 3\text{-}6$ | Theorem 38 下界,常作为超参 |
| 邻域半径 $r$ | $\min\{\gamma\sqrt{\log n/n},\ \eta\}$ | $\min\{\gamma(\log n/n)^{1/3},\ \eta\}$ | Algorithm 4 行 \ref{line:RRT*neighbors} |
| 最大采样 $k_{\max}=N$ | $2000\text{-}10000$(取决于地图) | $3000\text{-}20000$ | 原文以 $N$ 截止;复现为预算 |
| 目标容差 $\varepsilon$ | $0.5\text{-}2.0$(尺度归一化) | $1.0\text{-}3.0$ | 工程实践,原文未给具体值 |
| 目标偏置概率 $p_{\text{goal}}$ | $0.05\text{-}0.20$ | $0.05\text{-}0.20$ | 原文允许,工程标准做法 |
| 初始 cost | $\text{Cost}(x_{\text{init}}) = 0$ | 同 | §3.3 Definition `Cost` |
| 父节点初始 | $\text{Parent}(x_{\text{init}}) = x_{\text{init}}$ | 同 | §3.3 |
| 线段代价 $c(\text{Line}(u,v))$ | $\|u-v\|$ | $\|u-v\|$ | 假设可加路径成本(§3.3) |

**典型复现初始化**(2D, 单位正方形 $[0,1]^2$):
$\eta = 0.05$, $\gamma_{\mathrm{RRT}^*} = 1.0$, $k_{\max} = 5000$, $\varepsilon = 0.05$, $p_{\text{goal}} = 0.10$。
(3D 类似但 $\eta = 0.1$, $\gamma \approx 1.5$, $k_{\max} = 8000$。)

---

## 8. 关键原语(来自 §3.1)

复现时除主算法外,需实现以下原语:

- `Nearest(G, x) := argmin_{v ∈ V} ‖x - v‖`(欧氏距离)。
- `kNearest(G, x, k)`:返回最近 $k$ 个节点(用于 k-nearest RRT*)。
- `Near(G, x, r) := { v ∈ V : ‖x - v‖ ≤ r }`(邻域查询,可用 KD-Tree 加速)。
- `Steer(x, y, η) := argmin_{z ∈ B(x,η)} ‖z - y‖`:在 x→y 方向上、不超过距离 $\eta$ 的点;若 `‖x - y‖ ≤ η` 则 `Steer = y`,否则 `Steer = x + η · (y - x)/‖y - x‖`。
- `CollisionFree(x, x')`:直线段 `[x, x']` 完全在 $\X_{\mathrm{free}}$ 中,返回 True/False。
- `SampleFree(i)`:在 $\X_{\mathrm{free}}$ 中均匀采样(论文中允许任意 $i$ 维概率分布)。

---

## 9. 复现 CP-QRRT* 时的对接要点

- CP-QRRT* 替换 `SampleFree` 为 `ConstrainedSample`(用 PSO 在可行域内搜索)+ 部分概率直接用 $x_{\text{goal}}$(goal biasing)。
- ChooseParent / Rewire **完全继承** RRT*,无需修改。
- 邻域半径 $r$ 的 `log n` 项在 PSO 阶段不变(PSO 粒子视作"采样点"加入 V,仍然满足渐近最优的 $n \to \infty$ 前提)。
- 终止条件:达到 $k_{\max}$ 或首个 $\varepsilon$-close-to-goal 节点出现。
- 路径提取:沿 `parent` 链从目标节点回溯到 $x_{\text{init}}$。

---

## 参考资料

1. Karaman, S., & Frazzoli, E. (2011). Sampling-based algorithms for optimal motion planning. *International Journal of Robotics Research*, 30(7), 846-894. DOI: 10.1177/0278364911406761.
2. arXiv preprint: <https://arxiv.org/abs/1105.1186> (上述论文的 arXiv 版本,作者公开提供完整 LaTeX 源)。
3. 论文官方主页(Sertac Karaman, MIT):<http://karaman.mit.edu/publications.html>。
4. 引用补充:LaValle, S. M. (2006). *Planning Algorithms*. Cambridge University Press(对 $\eta$、Steer、SampleFree 等原语的补充描述)。

> 注:本笔记所有公式、伪代码、定理号均直接来自 arXiv:1105.1186 的 LaTeX 源(Algorithm 4 在原文中编号 4,即 §3.3 的 "Optimal RRT (RRT$^*$)";Theorem 38 即 §4.2 的 "Asymptotic optimality of RRT$^*$")。如需更详细的证明,见原文附录 C–E。
