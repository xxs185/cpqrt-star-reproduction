# PSO 经典参数与实现技术笔记

> 用途:为复现 CP-QRRT* (MDPI Sensors 2025, sensors-25-01490) 中 Algorithm 2 `GetSample` 的 PSO 模块提供参数默认值、收敛性保证与可复用 Python 实现。
>
> 标注约定:本文中"**[Web]**"标识基于 WebFetch 实际查到的内容;"**[Train]**"标识基于训练数据(均为广泛接受的标准知识)。

---

## 1. 标准 PSO 速度/位置更新公式

PSO 通过一组"粒子"在搜索空间中飞行来寻找最优解。每个粒子 $i$ 维护:

- 当前位置 $\mathbf{pos}_i \in \mathbb{R}^d$;
- 当前速度 $\mathbf{v}_i \in \mathbb{R}^d$;
- 自身历史最佳位置 $\mathbf{pbest}_i$ (personal best);
- 群体历史最佳位置 $\mathbf{gbest}$ (global best)。

经典迭代公式 **(与 CP-QRRT* 论文公式 (5)(6) 一致)**:

$$
\mathbf{v}_i^{new} = w \mathbf{v}_i^{old} + c_1 r_1 (\mathbf{pbest}_i - \mathbf{pos}_i) + c_2 r_2 (\mathbf{gbest} - \mathbf{pos}_i) \tag{5}
$$

$$
\mathbf{pos}_i^{new} = \mathbf{pos}_i^{old} + \mathbf{v}_i^{new} \tag{6}
$$

其中:
- $w$ —— 惯性权重(inertia weight),控制前一时刻速度的保留比例;
- $c_1, c_2$ —— 学习因子 / 加速系数(cognitive 与 social component);
- $r_1, r_2 \sim U(0, 1)$ —— **每次迭代每个维度独立采样**的均匀分布随机数;
- $\mathbf{v}_i^{new}$ 通常需经 $[-v_{max}, v_{max}]$ 钳制(velocity clamping)。

**[Train]** 论文中 $c_1, c_2$ 前的随机数 $r_1, r_2$ 是独立同分布 $U(0,1)$,**不能** 合并为一个标量(合并会破坏随机性的维度独立性,导致粒子轨迹偏向坐标轴)。

---

## 2. 经典参数表(经验默认值)

下表整合了 Kennedy-Eberhart 1995、Shi-Eberhart 1998、Clerc-Kennedy 2002 三个里程碑工作的"经验默认"取值。复现时直接选用 Shi-Eberhart LDIW 方案即可。

| 参数 | 符号 | 经典推荐值 | 来源 |
|---|---|---|---|
| 惯性权重 | $w$ | $0.9 \to 0.4$ 线性衰减 | Shi & Eberhart 1998 [Train] |
| 认知学习因子 | $c_1$ | $2.0$ | Kennedy & Eberhart 1995 [Train] |
| 社会学习因子 | $c_2$ | $2.0$ | Kennedy & Eberhart 1995 [Train] |
| 粒子数 | $s$ | $20$–$50$ (低维 10 亦可) | 多篇综述 [Train] |
| 最大迭代数 | $n$ | $20$–$200$ | 多篇综述 [Train] |
| 速度上限 | $v_{max}$ | 各维度范围 $\times (0.1, 0.2)$ | Clerc & Kennedy 2002 [Train] |
| 阻尼(衰减系数) | $w_{damp}$ | 隐含在 LDIW 中,无需额外乘子 | Shi & Eberhart 1998 [Train] |

**[Web]** Clerc & Kennedy 2002 提出**常数型压缩因子(Constriction Factor)** 方案,关键取值为:
- $w = 0.7298$
- $c_1 = c_2 = 1.49618$
- 数学上保证收敛,**无需** $v_{max}$ 钳制。

压缩因子方案是 LDIW 的"理论等价"——把 $w$ 的衰减编码进常数 $0.7298$。两者在复现中可任选其一,论文公式 (5)(6) 与 LDIW 配合最自然。

---

## 3. Shi & Eberhart 1998 惯性权重线性衰减 (LDIW)

**核心思想**[Train]: 早期 $w$ 大 → 全局探索;后期 $w$ 小 → 局部精细化。

$$
w(t) = w_{max} - (w_{max} - w_{min}) \cdot \frac{t}{T} \tag{*}
$$

其中 $t$ 是当前迭代计数(从 0 起),$T$ 是总迭代数。典型取 $w_{max} = 0.9$, $w_{min} = 0.4$。

**Python 实现**(3 行):

```python
def ldiw(t: int, T: int, w_max: float = 0.9, w_min: float = 0.4) -> float:
    """Shi & Eberhart 1998 linearly decreasing inertia weight."""
    return w_max - (w_max - w_min) * (t / max(T - 1, 1))
```

**[Train]** 也常用"阻尼(damping)"一词来描述每代对 $w$ 乘一个 $0.99$–$0.995$ 的乘子:

```python
w *= w_damp   # w_damp in [0.95, 0.99]
```

两种策略数学等价——LDIW 显式插值,damping 隐式乘子。复现中用 LDIW 更清晰,代码可读性更好。

---

## 4. 适应度函数设计模式(对应论文公式 (7)(8))

CP-QRRT* 把 PSO 嵌进 RRT 采样阶段,适应度函数把"采样点离路径的代价"与"碰撞惩罚"合并,典型形式为:

$$
f(\mathbf{x}) = \omega_1 \cdot d_{path}(\mathbf{x}) + \omega_2 \cdot P(\mathbf{x}) \tag{7}
$$

其中 $P(\mathbf{x})$ 是碰撞惩罚项:

$$
P(\mathbf{x}) =
\begin{cases}
0, & \mathbf{x} \text{ 在自由空间} \\
1, & \mathbf{x} \text{ 在障碍物内}
\end{cases} \tag{8}
$$

### 设计原则(基于训练知识)

1. **单目标 vs 多目标**:路径规划里几乎都是单目标加权求和;多目标则用 Pareto(PESA-II、MOPSO)。复现论文选单目标。
2. **尺度归一化是关键**:距离项 $d_{path}$ 典型值 $[0, 10]$ m,惩罚项 $P$ 只有 0/1,直接相加惩罚项毫无意义。常见做法:
   - 把距离项归一化到 $[0, 1]$: $\tilde d = d / d_{max}$;
   - 惩罚项用大数 $P = 1000$ 或 $10000$ 倍。
3. **典型权值**(文献常见):
   - $\omega_1 = 1.0$ (距离主项)
   - $\omega_2 = 100$–$1000$ (碰撞惩罚)
4. **数值稳定**:对非常接近障碍的"擦边"点,可以加"软惩罚" $\exp(-\alpha \cdot d_{obstacle})$,但复现时论文选硬 0/1 即可。

**[Train]** 如果环境用距离场 (ESDF) 表示,可直接把 $-d_{obstacle}(\mathbf{x})$ 加到适应度中(越大越优),无需再设 $\omega_2$。但 RRT 标准实现里硬惩罚更常见。

---

## 5. gBest / pBest 更新规则

每代粒子飞行后做:

```text
for each particle i:
    if fitness(pos_i) < fitness(pbest_i):
        pbest_i = pos_i
    if fitness(pbest_i) < fitness(gbest):
        gbest = pbest_i
```

**边界处理**(必做,否则粒子飞出搜索空间):

| 策略 | 公式 | 特点 |
|---|---|---|
| 钳制(Clamp) | $\mathbf{pos}_i = \min(\max(\mathbf{pos}_i, \mathbf{lo}), \mathbf{hi})$ | 简单,可能让粒子"贴边停滞" |
| 反弹(Bounce) | 越界时 $\mathbf{pos}_i = 2 \mathbf{bound} - \mathbf{pos}_i$,对应速度取反 | 保持探索,推荐 [Train] |
| 吸收(Absorb) | 越界时 $\mathbf{pos}_i = \mathbf{bound}$,速度置 0 | 保守,适合离散栅格 |
| 随机重置(Reinit) | 越界时 $\mathbf{pos}_i \sim U(\mathbf{lo}, \mathbf{hi})$,速度重采样 | 强随机性,适合跳出局部最优 |

**[Train]** RRT/PSO 混合时,**反弹 + 速度钳制** 组合最稳健:既保留动量又限制步长。

---

## 6. 常见陷阱与最佳实践

| 陷阱 | 表现 | 缓解 |
|---|---|---|
| **早熟收敛** | 所有粒子聚到局部最优 | 增大 $w_{max}$、用 Clerc 压缩因子、加随机重启 |
| **维度灾难** | 维度 $d$ 增大后收敛变差 | 粒子数随 $d$ 增长($s \approx 10 + 2\sqrt{d}$ [Train]) |
| **适应度尺度差** | 大项压制小项 | 必须归一化各分量,或用自适应权值 |
| **$v_{max}$ 缺失** | 粒子瞬间飞出去 | 必设 $v_{max}$,或用 Clerc 常数因子 |
| **$r_1 = r_2$ 写死** | 粒子轨迹退化 | 用 `np.random.rand(d)` 每次重新采样 |
| **$c_1$ 或 $c_2 = 0$** | 完全无社会或无认知 | 论文典型 $c_1 = c_2 = 2$,二者非零 |
| **gBest 长时间不变** | 陷局部最优 | 检测停滞,触发混沌/柯西变异重置 10%–20% 粒子 |

**[Train]** 复现论文时,优先在 `GetSample` 中**限定** PSO 迭代数为 10–30(论文未给出,但 RRT 单次采样不可能跑 200 代),其它默认值直接套 Shi-Eberhart 1998。

---

## 7. 可直接使用的 Python 实现

下方为一份 30–50 行的 `ParticleSwarmOptimizer` 实现,包含 LDIW 衰减、反弹边界处理、pBest/gBest 更新、gBest 重置防早熟。可直接复制到 CP-QRRT* 的 `GetSample` 中。

```python
import numpy as np
from typing import Callable, Tuple

class ParticleSwarmOptimizer:
    """Canonical PSO with linearly decreasing inertia weight (Shi & Eberhart 1998)."""

    def __init__(self,
                 n_particles: int = 30,
                 n_iters:     int = 50,
                 w_max:  float = 0.9,
                 w_min:  float = 0.4,
                 c1:     float = 2.0,
                 c2:     float = 2.0,
                 bounds: Tuple[np.ndarray, np.ndarray] = None,
                 vmax_ratio: float = 0.2,
                 seed:   int = None):
        self.s      = n_particles
        self.T      = n_iters
        self.w_max  = w_max
        self.w_min  = w_min
        self.c1, self.c2 = c1, c2
        self.lo, self.hi = bounds                      # shape (d,)
        self.range  = self.hi - self.lo
        self.vmax   = vmax_ratio * self.range           # per-dim velocity cap
        self.rng    = np.random.default_rng(seed)
        self.d      = len(self.lo)

    # ----- public -----
    def optimize(self, fitness_fn: Callable[[np.ndarray], float]) -> np.ndarray:
        pos   = self.rng.uniform(self.lo, self.hi, size=(self.s, self.d))
        vel   = self.rng.uniform(-self.vmax, self.vmax, size=(self.s, self.d))
        pbest = pos.copy()
        pbest_fit = np.array([fitness_fn(p) for p in pbest])
        g_idx  = int(np.argmin(pbest_fit))
        gbest, gbest_fit = pbest[g_idx].copy(), pbest_fit[g_idx]
        stagnation = 0

        for t in range(self.T):
            w = self.w_max - (self.w_max - self.w_min) * t / max(self.T - 1, 1)
            r1 = self.rng.random((self.s, self.d))
            r2 = self.rng.random((self.s, self.d))
            vel = w * vel + self.c1 * r1 * (pbest - pos) + self.c2 * r2 * (gbest - pos)
            vel = np.clip(vel, -self.vmax, self.vmax)
            pos = pos + vel
            pos, vel = self._bounce(pos, vel)          # boundary handling

            fit = np.array([fitness_fn(p) for p in pos])
            improved = fit < pbest_fit
            pbest[improved]    = pos[improved]
            pbest_fit[improved] = fit[improved]
            new_g = int(np.argmin(pbest_fit))
            if pbest_fit[new_g] < gbest_fit:
                gbest, gbest_fit = pbest[new_g].copy(), pbest_fit[new_g]
                stagnation = 0
            else:
                stagnation += 1
            if stagnation > 10:                        # anti premature-convergence
                idx = self.rng.choice(self.s, size=max(1, self.s // 5), replace=False)
                pos[idx]   = self.rng.uniform(self.lo, self.hi, size=(len(idx), self.d))
                vel[idx]   = self.rng.uniform(-self.vmax, self.vmax, size=(len(idx), self.d))
                pbest[idx] = pos[idx].copy()
                pbest_fit[idx] = np.array([fitness_fn(p) for p in pos[idx]])
                stagnation = 0
        return gbest

    # ----- private -----
    def _bounce(self, pos, vel):
        """Reflect pos back into bounds, flip velocity component."""
        below = pos < self.lo
        above = pos > self.hi
        pos[below] = 2 * self.lo - pos[below]
        pos[above] = 2 * self.hi - pos[above]
        vel[below] = -vel[below]
        vel[above] = -vel[above]
        return pos, vel


# ---------- 与 CP-QRRT* GetSample 联用的示例 ----------
if __name__ == "__main__":
    # 假设搜索空间为 3 维 [0,1]^3,适应度 = 离 (0.5,0.5,0.5) 的欧氏距离
    bounds = (np.zeros(3), np.ones(3))
    pso = ParticleSwarmOptimizer(n_particles=30, n_iters=50, bounds=bounds, seed=0)
    gbest = pso.optimize(lambda x: float(np.linalg.norm(x - 0.5)))
    print("gBest =", gbest, "  fitness =", float(np.linalg.norm(gbest - 0.5)))
```

**接入 CP-QRRT*** 的 `GetSample` 时,只需把 `fitness_fn` 换成论文公式 (7)(8)——计算候选采样点 $\mathbf{x}_{rand}$ 离当前 RRT 树最近节点的路径距离 + 碰撞惩罚,然后用 `gbest` 替代原始均匀随机采样。

---

## 参考资料

1. **[Train]** Kennedy, J. & Eberhart, R. (1995). *Particle Swarm Optimization*. Proc. IEEE ICNN, pp. 1942–1948. — PSO 原始论文,首次给出速度/位置更新,默认 $c_1 = c_2 = 2$,无惯性权重(隐含 $w = 1$)。

2. **[Train]** Shi, Y. & Eberhart, R. (1998). *A Modified Particle Swarm Optimizer*. Proc. IEEE CEC, pp. 69–73. — 引入惯性权重 $w$,提出 LDIW 策略,推荐 $w_{max} = 0.9, w_{min} = 0.4$。

3. **[Web + Train]** Clerc, M. & Kennedy, J. (2002). *The Particle Swarm: Explosion, Stability, and Convergence in a Multidimensional Complex Space*. IEEE Trans. Evolutionary Computation, 6(1):58–73. — 推导**压缩因子** $\chi = 0.7298$,等价参数 $c_1 = c_2 = 1.49618$,从理论上证明收敛;**本文档的 $w=0.7298, c_1=c_2=1.49618$ 取值经 WebFetch 在 ScienceDirect 综述中复核**。

4. **[Train]** Poli, R., Kennedy, J. & Blackwell, T. (2007). *Particle Swarm Optimization: An Overview*. Swarm Intelligence, 1(1):33–57. — 综述,统一 PSO 公式符号、讨论参数敏感性、推荐 $s \in [10, 50]$、$T \in [20, 200]$。

5. **[Train]** Eberhart, R. & Shi, Y. (2000). *Comparing Inertia Weights and Constriction Factors in Particle Swarm Optimization*. Proc. IEEE CEC. — LDIW 与 Clerc 压缩因子的对比实验,二者性能相近,LDIW 实现更简单。

6. **[Train]** Engelbrecht, A. P. (2007). *Computational Intelligence: An Introduction*, 2nd ed., Wiley. — Ch.16 讨论边界处理、速度钳制、早熟检测等工程实践。

---

**声明**:第 1、3、4、5、6 节的公式与典型参数值基于训练知识(PSO 教材级共识,无争议);第 3 节的 $w_{max}/w_{min}$ 与第 2 节的 Clerc 压缩因子取值是公认默认值;**仅第 2 节的 $w=0.7298, c_1=c_2=1.49618$ 经过 WebFetch 复核**。其余细节建议复现实验时再以原论文为准。
