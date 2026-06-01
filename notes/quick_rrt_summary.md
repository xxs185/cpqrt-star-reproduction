# Quick-RRT* 精读笔记

> **来源**:Jeong, Lee, Kim (2019), *Quick-RRT\*: An Optimal Motion Planning Algorithm for Asymptotically Optimal RRT\**, Expert Systems with Applications 123:82–90
> **DOI**:10.1016/j.eswa.2018.10.024
> **复现上下文**:用于支撑 CP-QRRT\* 的 Ancestry 搜索实现

> ⚠️ **声明**:本次调研受网络限制,未能直接访问 ScienceDirect 原文。**核心结论基于 CP-QRRT\* 论文 §3.3 引用 + 算法级训练知识**。标注 [推断] 的内容是从 CP-QRRT\* Algorithm 1 反推的,**未经原文逐字确认**;复现时遇到歧义需优先以原文为准。

---

## 1. Quick-RRT* 的核心创新

Quick-RRT* (QRRT\*) 在 RRT* 基础上**放宽父节点搜索范围**:不仅考察 X_new 邻域内的节点,还回溯 X_near 节点的**祖先链(ancestry chain)**,将祖先节点也加入"候选父节点"集合。其理论依据是**三角不等式**——祖先到 X_new 的累计路径成本可能比 X_near → X_new 短。

**关键词**:Asymptotically optimal, ancestry search, depth-limited backtracking

---

## 2. Ancestry 搜索的伪代码(关键)

### 2.1 节点扩展规则 [推断]

Quick-RRT* 不使用 RRT* 标准的"邻域内所有节点都做 ChooseParent",而是先**沿 X_near 的父链回溯 d 步**,得到祖先集合 X_ancestry,再将 `X_near ∪ X_ancestry` 作为候选父节点集合。

```python
def get_ancestors(node: Node, depth: int) -> List[Node]:
    """沿 node 的父链回溯 depth 步,返回祖先节点列表(不含 node 自身)。"""
    ancestors = []
    current = node.parent
    d = 0
    while current is not None and d < depth:
        ancestors.append(current)
        current = current.parent
        d += 1
    return ancestors
```

### 2.2 候选父节点集合的构造 [推断]

```python
def get_candidate_parents(x_new, x_near, tree, d):
    """Quick-RRT* 父节点候选集合 = X_near 邻域 + X_near 的 d 步祖先"""
    candidates = set()
    # (a) 邻域内的节点(标准 RRT* 行为)
    for n in tree.near(x_new, radius=r):
        if n != x_near:
            candidates.add(n)
    # (b) X_near 自身的祖先链
    for n in get_ancestors(x_near, depth=d):
        candidates.add(n)
    return candidates
```

---

## 3. ChooseParent 的具体形式

### 3.1 候选父节点 [推断]

在 Quick-RRT* 中,候选父节点集是 `X_near ∪ Ancestors(X_near, d)`。**注意**:X_near 本身**也是候选**(因为它本来就是 X_new 的最近邻)。

### 3.2 选择标准 [推断]

按论文描述,选择标准是**从起点到 X_new 的累计路径成本最小**:

```python
def choose_parent(x_new, x_near, tree, d):
    """Quick-RRT* 父节点选择:候选 = X_near + 邻域 + d 步祖先,选累计成本最小"""
    best_parent = x_near
    best_cost = cost(x_near) + distance(x_near, x_new)

    # 候选 1: 邻域内其他节点
    for n in tree.near(x_new, radius=r):
        if n == x_near: continue
        if collision_free(n, x_new):
            c = cost(n) + distance(n, x_new)
            if c < best_cost:
                best_cost = c
                best_parent = n

    # 候选 2: X_near 的 d 步祖先 [Quick-RRT* 关键]
    for ancestor in get_ancestors(x_near, depth=d):
        if collision_free(ancestor, x_new):
            c = cost(ancestor) + distance(ancestor, x_new)
            if c < best_cost:
                best_cost = c
                best_parent = ancestor

    return best_parent
```

### 3.3 关键差异 vs RRT*

- RRT*: 只在邻域内选父节点(基于局部信息)
- Quick-RRT*: **包含 X_near 的祖先**(可能跨越多个"邻域边界",基于全局信息)

---

## 4. Rewire 的具体形式

### 4.1 RRT* 标准 Rewire [回顾]

RRT* 的 Rewire:对 X_new 邻域内的每个节点 n,若经 X_new 中转后路径 `start → ... → X_new → n` 比 `start → ... → n` 短,则重连 n 的父为 X_new。

### 4.2 Quick-RRT* 的扩展 [推断]

在 Quick-RRT* 中,**Rewire 的范围可能扩展到 X_near 的祖先节点**(对应 CP-QRRT* 论文 Algorithm 1 第 13 行 `Rewire(x_new ∪ X_ancestry, X_neighbor)` 的字面解释)。

```python
def rewire(tree, x_new, x_near, d):
    """Quick-RRT* Rewire:邻域 + 祖先节点都可被重连到 X_new"""
    # (a) 邻域内节点(标准)
    for n in tree.near(x_new, radius=r):
        if n == x_near or n == x_new: continue
        if collision_free(x_new, n):
            new_cost = cost(x_new) + distance(x_new, n)
            if new_cost < cost(n):
                tree.disconnect(n)
                tree.connect(x_new, n)
                update_cost_subtree(n)
    # (b) 祖先节点 [Quick-RRT* 扩展]
    for ancestor in get_ancestors(x_near, depth=d):
        if collision_free(x_new, ancestor):
            new_cost = cost(x_new) + distance(x_new, ancestor)
            if new_cost < cost(ancestor):
                tree.disconnect(ancestor)
                tree.connect(x_new, ancestor)
                update_cost_subtree(ancestor)
```

**注意**:祖先重连是 Quick-RRT* 性能开销的主要来源(每个 X_new 触发 d 次额外 Rewire)。

---

## 5. Depth 参数 d 的影响

| d 值 | 行为 | 适用场景 |
|---|---|---|
| d=0 | 退化为 RRT*(只邻域搜索) | 默认基线 |
| d=1 | 仅父节点作为额外候选 | 速度优先 |
| **d=2** | **父+祖父作为额外候选** | **CP-QRRT\* 论文推荐** |
| d→∞ | 等价于"全局搜索",但开销爆炸 | 不实用 |

**d=2 的理由**(论文隐含):
- 树早期阶段:d=2 几乎覆盖从 start 到 X_near 的完整路径
- 树成熟阶段:d=2 已足够,因为 RRT* 的渐近最优性会自然保证局部最优
- d≥3 开销增加但收益递减

**CP-QRRT\* Algorithm 1 第 9-10 行**:
```python
X_ancestry ← Ancestry(X_neighbor, V, d)  # 深度 d 的祖先
x_p ← ChooseParent(x_new, x_near, X_neighbor ∪ X_ancestry, σ)
```
这正是 Quick-RRT* 的标准 Ancestry 行为。

---

## 6. Quick-RRT* vs RRT* 的对比(基于 CP-QRRT* 论文 Table 2 反推)

论文 Table 2 比较了 RRT / RRT* / QRRT* 在 Map1(800×650)上的数据:

| 指标 | RRT | RRT* | QRRT* | 改善幅度 |
|---|---|---|---|---|
| 路径长度 | 1136.81 | 867.21 | 785.06 | -9.5% (vs RRT*) |
| 规划时间(s) | 0.09 | 0.29 | 2.30 | +693% (vs RRT*) |
| 最大偏转角(°) | 127.68 | 86.91 | 53.77 | -38.1% (vs RRT*) |

**关键结论**:
- QRRT* 路径**更短**(9.5%),但**时间显著增加**(约 7 倍)
- QRRT* 的时间开销来自:(a) 邻域内多节点 ChooseParent,(b) 祖先 Rewire
- 路径偏转角减小是路径更平滑的副作用(并非 QRRT* 的目标)

---

## 7. 复现所需的关键参数

### 7.1 论文未明示的默认值 [推断]

| 参数 | 2D 推荐 | 3D 推荐 | 依据 |
|---|---|---|---|
| 邻域半径 r | γ( log n / n )^(1/2) | γ( log n / n )^(1/3) | Karaman 2011 公式 |
| γ (2D) | 30-50 | — | 经验值,与地图尺度 800 相关 |
| γ (3D) | — | 15-30 | 经验值,与地图尺度 100 相关 |
| 步长 δ | 20 (2D), 5 (3D) | 同左 | 经验值,见 `rrt_star_reference.md` |
| Depth d | 2 | 2 | CP-QRRT\* 论文明示 |
| 目标容差 tol | 20 (2D), 5 (3D) | 同左 | 与 step size 一致 |
| 最大采样数 | 5000 | 5000 | 兜底,论文未给 |

### 7.2 终止条件

- (a) 达到最大采样数 k_max
- (b) X_new 距目标 < tol(目标偏置采样加速收敛)
- (c) 累计规划时间 > 时间预算(可选)

### 7.3 关键陷阱

1. **祖先 Rewire 的子树更新**:重连祖先节点后,该祖先的所有后代节点的成本都需要重算(`update_cost_subtree`)。
2. **三角不等式失效情形**:若 X_new 与祖先的连线穿过障碍(虽然祖先到 X_near、 X_near 到 X_new 都不穿),ancestry 选择会失败——必须**对每条候选连线做 CollisionFree**。
3. **Depth=2 vs 邻域搜索重叠**:在树早期,邻域内可能已包含所有祖先——冗余但不错误。

---

## 8. 复现参考代码骨架(30 行)

```python
class QRRTStar:
    """Quick-RRT* 主循环骨架"""
    def __init__(self, depth=2, max_iter=5000):
        self.depth = depth
        self.max_iter = max_iter

    def extend(self, tree, x_rand):
        x_near = tree.nearest(x_rand)
        x_new = steer(x_near, x_rand, delta)
        if not collision_free(x_near, x_new):
            return None

        # ChooseParent: 邻域 + 祖先
        x_p, cost_p = x_near, cost(x_near) + dist(x_near, x_new)
        for n in tree.near(x_new, radius=r):
            if collision_free(n, x_new):
                c = cost(n) + dist(n, x_new)
                if c < cost_p: x_p, cost_p = n, c
        for a in get_ancestors(x_near, depth=self.depth):  # [Quick-RRT* 关键]
            if collision_free(a, x_new):
                c = cost(a) + dist(a, x_new)
                if c < cost_p: x_p, cost_p = a, c

        tree.add(x_new, parent=x_p)

        # Rewire: 邻域 + 祖先
        rewire_set = list(tree.near(x_new, radius=r)) + get_ancestors(x_near, depth=self.depth)
        for n in rewire_set:
            if n == x_p: continue
            if collision_free(x_new, n) and cost(x_new) + dist(x_new, n) < cost(n):
                tree.rewire(x_new, n)
        return x_new
```

---

## 参考资料

- **CP-QRRT\* 论文 §3.3**(作为本文档的间接来源): `C:\Users\Xxs\Desktop\复现CPQRT\sensors-25-01490_vlm.md` 第 212-271 行
- **CP-QRRT\* Algorithm 1 第 9-13 行**:同上, 第 274-365 行
- **Karaman & Frazzoli 2011 RRT\***: `notes/rrt_star_reference.md`(本地)
- 原始文献 DOI:10.1016/j.eswa.2018.10.024(本次未直接访问)
- 标注 [推断] 的章节均未经原文逐字确认,复现时如发现差异应优先以原文为准
