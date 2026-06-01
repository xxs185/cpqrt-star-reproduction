Article

# CP-QRRT\*: A Path Planning Algorithm for Hyper-Redundant Manipulators Considering Joint Angle Constraints

Tianya Wang, Guoliang Ma \*, Lisong Xu and Rui Yu

School of Energy and Power Engineering, Nanjing University of Science and Technology, Nanjing 210094, China; skyedge03@njust.edu.cn (T.W.)

\* Correspondence: mgl@njust.edu.cn

Abstract: A novel algorithm (CP-QRRT\*) is proposed for the path planning tasks of hyperredundant manipulators (HRMs) in confined spaces, addressing the issues of unmet joint angle constraints, redundant planning paths, and long planning times present in previous algorithms. First, the PSO algorithm is introduced to optimize the random sampling process of the RRT series algorithms, enhancing the directionality of the random tree expansion. Subsequently, the method of backtracking ancestor nodes from the Quick-RRT\* algorithm is combined to avoid getting trapped in local optima. Finally, a constraint module designed based on the maximum joint angle constraints of the HRM is implemented to limit the path deflection angles. Simulation experiments demonstrate that the proposed algorithm can satisfy the joint angle constraints of the HRM, and the planned paths are shorter and require less time.

Keywords: hyper-redundant manipulators; path planning; joint angle constraints; RRT; PSO

![](images/5233de3e0f053c378fdd874b7708f33382b64116084ee331062d6bc8ca9bdbd5.jpg)

check for updates

Academic Editor: Sergio Toral Marín

Received: 11 January 2025

Revised: 21 February 2025

Accepted: 26 February 2025

Published: 28 February 2025

Citation: Wang, T.; Ma, G.; Xu, L.; Yu,

R. CP-QRRT\*: A Path Planning

Algorithm for Hyper-Redundant

Manipulators Considering Joint Angle

Constraints. Sensors 2025, 25, 1490.

https://doi.org/10.3390/s25051490

Copyright: © 2025 by the authors.

Licensee MDPI, Basel, Switzerland.

This article is an open access article

distributed under the terms and

conditions of the Creative Commons

Attribution (CC BY) license

(https://creativecommons.org/

licenses/by/4.0/).

# 1. Introduction

Due to the continuous advancement of science and technology, the structures of devices such as aircraft engines and nuclear power plants have become increasingly complex, making it difficult for traditional manipulators to access them [1]. Snake-like manipulators, inspired by the flexible and resilient characteristics of snakes in nature, have become powerful tools for operations in confined spaces and hazardous environments, thanks to their compact structure, flexible movement, and ability to operate in narrow spaces [2]. The technology related to snake-like manipulators designed for unstructured environments has become one of the key research directions in robotics [3,4]. Among these, hyper-redundant manipulators (HRM) with a spinal structure are a common configuration [5].

The HRM features a slender arm and redundant degrees of freedom, enabling it to perform complex tasks in confined spaces [6]. As a result, it is widely used in fields such as aerospace, facility maintenance, and healthcare [7]. However, since HRMs often operate in narrow, constrained environments filled with obstacles, traditional inverse kinematics [8] methods (such as pseudo-inverse solutions based on the Jacobian matrix) are no longer applicable [9]. Consequently, ensuring that the HRM avoids collisions with the surrounding environment during operation becomes a challenge. However, the Follow-The-Leader [10] (FTL) strategy addresses this challenge by designating the HRM’s end effector as the "leader" with the remaining segments following its movement [11]. This effectively transforms the problem into a path planning issue in space. It is sufficient to plan the path of the end effector within the confined workspace and then have the HRM follow that path, thereby ensuring collision-free operation for the entire system. Compared to traditional methods, this approach offers significant advantages when navigating narrow spaces [12].

Common path planning algorithms include A\* algorithm [13], Dijkstra’s algorithm [14], Artificial Potential Field algorithm [15] and Model-based algorithm [16]. However, these algorithms have certain limitations and suboptimal performance when applied to path planning in confined workspaces: The A\* algorithm and Dijkstra algorithm require traversing of the map structure, resulting in poor performance in high-dimensional spaces. The Artificial Potential Field algorithm suffers from high computational complexity in complex environments and is prone to falling into local optima. Meanwhile, the Model-based algorithm exhibits limited scenario adaptability, necessitating manual adjustment of modal functions. In contrast, the Rapidly-exploring Random Tree (RRT) algorithm, which explores complex environments through random sampling and expansion, can quickly navigate such spaces [17]. Additionally, RRT performs exceptionally well in high-dimensional state spaces, providing an effective solution for path planning in complex environments [18].

In recent years, numerous scholars have conducted research on RRT-based algorithms. In 2000, Kuffner and LaValle introduced vertex sampling optimization [19]. In 2003, Urmson and Simmons presented the sampling heuristic RRT algorithm [20]. In 2016, Li et al. proposed stable sparse RRT (S-RRT) based on a drain function to remove unnecessary nodes, thus improving planning speed. In 2020, Liu, Feng proposed a step-size optimization strategy [21] to improve the performance of the RRT algorithm. In 2019, Chao, Liu, and others integrated the RRT\* algorithm with the D\*Lite algorithm, resulting in the DL-RRT\* algorithm [22], which continuously refines the existing path by sampling the search graph obtained during grid search, thus improving path planning efficiency in highly dynamic environments. In 2021, Wang, Li, and collaborators introduced a rapid bidirectional path planning algorithm, the Bidirectional Rapidly-exploring Random Tree (KB-RRT\*) [23], which effectively prunes the random tree. In 2023, Ji et al. proposed ERRT\* algorithm [24], which replaces traditional RRT\* line segment connections with ellipsoid-shaped connections between nodes. And the ellipsoid dimensions are designed based on manipulator arm dimensions. In 2024, Ganesan and colleagues proposed a hybrid sampling-based path planning method, termed Hybrid-RRT\*, which generates samples using both non-uniform and uniform samplers, effectively addressing the slow convergence issue of uniform sampling and the exploration limitations of non-uniform sampling [25].

Although significant progress has been made in research on RRT-based algorithms, several limitations remain when applying them to path planning for HRMs. These include the inability to satisfy joint angle constraints, path redundancy, and long planning time. To address these issues, this paper proposes a novel Constraint-PSO-QRRT\* algorithm (CP-QRRT\*), which builds upon the ancestor node backtracking method originally proposed by Quick-RRT\*. The algorithm innovatively integrates the Particle Swarm Optimization (PSO) algorithm [26] to optimize the random sampling process and designs a Constraint module to impose a limit on the maximum deflection angle of the path. Finally, the effectiveness of the proposed algorithm is demonstrated through simulation comparison experiments conducted in a confined environment.

# 2. Preliminaries

The overall structural design of the HRM is shown in Figure 1, which consists of the drive system, the manipulator body, and the end effector. The drive system includes a multi-channel, ring-arranged motor control system, communication equipment, and edge computing devices. The body of the HRM is composed of multiple vertebral segments, with each pair of adjacent segments connected by universal joints. The deflection of these segments is achieved through the retraction and extension of ropes. The end effector, in this case, is a gripper, but it can be replaced with task-specific equipment according tooperational requirements. operational requirements.

![](images/3f64cc1368569c6b36c669ed8a62d094f647c52477526756f7bd90c346edc162.jpg)

<details>
<summary>text_image</summary>

Drive system
The body of the manipulator
End effector
</details>

Figure 1. Structural design of the HRM.

# 2.1. Structural Characteristics of HRMs

The details of the connection between two adjacent vertebral segments are shown in Figure 2. Due to the structural characteristics, when the joint angle between the two segments exceeds a certain threshold, the adjacent segments are constrained from further ments exceeds a certain threshold, the adjacent segments are constrained from further rotation due to interference, thereby imposing a maximum angular constraint on the joint.

![](images/db7ae28a7fb7c43772318939c545c6f0b053b90351e720164acadb5264680460.jpg)

<details>
<summary>natural_image</summary>

3D mechanical assembly diagram showing two blue components connected by yellow rods with metal brackets and a central component (no text or symbols visible)
</details>

Figure 2. The details of the connection between two segmentsFigure 2. The details of the connection between two segments.

# Figure 2. The details of the connection between two segments. 2.2. Geometric Analysis of Path Limitations Induced by Joint Angle Constraints

Due to the adoption of the Follow-the-Leader strategy, once the path of the end effector fector is planned, the HRM must track this path to complete the motion planning taskis planned, the HRM must track this path to complete the motion planning task. During path tracking, the HRM can be equivalently treated as a polyline. Consequently, given the maximum angular constraints of the joints, the planned path must also adhere to specific angular limitations. The geometric relationship between the maximum joint angle and the maximum path deflection angle is illustrated in Figure 3, where the solid line represents line represents the HRM, the dashed line rethe HRM, the dashed line represents the path, $\theta _ { m a x }$ nts the path, ?? is the maxim is the maximum joint angle, and $\phi _ { m a x }$ oin is angle and the maximum path defle??the maximum path deflection angle.

represents the HRM, the dashed line represents the path, ௠௔௫ is the maximum jointWhen the step length of the path and the length of the HRM’s segments are equal, i.e., ${ \cal L } _ { p a t h } = { \cal L } _ { i - 1 } = { \cal L } _ { i } ,$ the geometric relationship can be expressed as follows:

$$
\left\{ \begin{array}{l} \theta_ {\text { max }} = 2 \phi_ {\text { max }} - \beta_ {2} - \beta_ {1} \\ \frac {a}{\sin \beta_ {1}} = \frac {L _ {i - 1}}{\sin \phi_ {\text { max }}} \\ \frac {b}{\sin \beta_ {2}} = \frac {L _ {i}}{\sin \phi_ {\text { max }}} \\ a + b = L _ {\text { path }} \\ L _ {\text { path }} = L _ {i - 1} = L _ {i} \end{array} \right. \tag {1}
$$

![](images/00853388247a2dffda81fe8e0333f6879ba95d468bcb6cf2a2be352365d34423.jpg)

<details>
<summary>text_image</summary>

L_{path} \beta_1 \beta_2 \quad L_{i-1} \quad \theta_{max} \quad \phi_{max} \quad b \quad a
</details>

Figure 3. Geometrical schematic of the movement of the HRM along the patFigure 3. Geometrical schematic of the movement of the HRM along the path.

When the step length of the path and the length of the HRM’s segments are equalThe simplified relationship between the maximum joint angle and the maximum path i.e., ?? = ?? = ?? , the gdeflection angle is given by:

$$
\theta_ {m a x} = 2 \left[ \phi_ {m a x} - \arcsin \left(\frac {\sin \phi_ {m a x}}{2}\right) \right] \tag {2}
$$

?? ??௜ (1When the step length of the path is shorter than the length of the HRM’s segment, i.e., $L _ { p a t h } = k L _ { i - 1 } = k L _ { i } .$ , where $k \in ( 0 , 1 )$ sin ??ଶ sin ??௠௔௫, there are two cases that will cause the HRM to reach ⎪ ?? + ?? = ??௣௔௧௛the maximum joint angle constraint: the first case is when the end of the segment moves to the endpoint of the path $( { \bf i . e . , \ : a = 0 \mathrm { o r } b = 0 } )$ ??௜ିଵ = ??௜, and the second case is when the end of the segment moves to the midpoint of the path $( \mathrm { i . e . , a = b } )$ . The geometric relationship can be expressed as follows, according to the research by Jia et al. [27]:

$$
\theta_ {\text { end }} = (2 N _ {\text { end }} + 1) \phi_ {m a x} - 2 \arcsin \left[ k \sin \left(\frac {N _ {\text { end }} + 1}{2} \phi_ {m a x}\right) \sin \left(\frac {N _ {\text { end }} \phi_ {m a x}}{2}\right) / \sin \left(\frac {\phi_ {m a x}}{2}\right) \right] \tag {3}
$$

$$
\theta_ {\mathrm{mid}} = 2 N _ {\mathrm{mid}} \phi_ {m a x} - 2 \arcsin \left[ k \sin^ {2} \left(\frac {N _ {\mathrm{mid}} \phi_ {m a x}}{2}\right) / \tan \left(\frac {\phi_ {m a x}}{2}\right) \right] \tag {4}
$$

where $N _ { \mathrm { e n d } }$ indicates the number of turning points contained between the two ends of the HRM in the first case above; $N _ { \mathrm { m i d } }$ indicates the number of turning points contained between the two ends of the HRM in the second case.

\+ 1ሻ?? െ 2arcsin ൤??sin ൬??end + 1 ?? ൰ sin ൬??end ??௠௔௫ ൰ /sin ൬??௠௔௫ ൰൨The greater of the two angles is considered the maximum joint angle, i.e., $\theta _ { m a x } =$ max $( \theta _ { \mathrm { { e n d } } } , \theta _ { \mathrm { { m i d } } } )$ 2 . Given the maximum joint angle $\theta _ { m a x . }$ 2 2 , the maximum deflection angle of the ?? ??path can be obtained under different path steps $( \mathrm { i . e . , }$ ?? different k values), as shown in Table 1:

Table 1. Maximum deflection angle of the path under different k values $( \theta _ { m a x } = 3 5 ^ { \circ } )$ . 

<table><tr><td>k</td><td>0.1</td><td>0.3</td><td>0.5</td><td>0.7</td><td>1.0</td></tr><tr><td> $N_{\text{end}}$ </td><td>10</td><td>3</td><td>2</td><td>1</td><td>0</td></tr><tr><td> $N_{\text{mid}}$ </td><td>10</td><td>3</td><td>2</td><td>1</td><td>1</td></tr><tr><td> $\phi_{max}$ </td><td>3.44°</td><td>10.13°</td><td>17.11°</td><td>21.64°</td><td>33.53°</td></tr></table>

ble 1: Through theoretical analysis, when the path step length is equal to the length of the manipulator segment, the maximum path deflection angle of the planned path should be Table 1. less than $\phi _ { m a x }$ mum deflection angle of the path under different k values (??௠௔௫ = 35°). . In this case, the maximum joint angle of the HRM will not exceed $\theta _ { m a x . }$ , resulting in a feasible path for the HRM.

For the HRM, in order to perform operations in confined spaces, the Follow-the-Leader end strategy is employed, with the end effector as the leader and the first n-1 segments of the ୫୧ୢ manipulator as followers. This transforms the problem into a path planning issue for a point within the confined space, which simplifies the motion planning process and divides it into two components: end effector path planning and path tracking. It is only necessary3. Related Works to plan the path of the end effector within the confined workspace, and by implementing3.1. RRT path tracking control for the manipulator, it ensures that the manipulator as a whole avoids collisions during operation. This paper focuses exclusively on the path planning aspect, aiming to plan a feasible path for subsequent path tracking, and does not delve into the details of path tracking methods.

# 3. Related WorksAs shown in Fi

# 3.1. RRT

The RRT algorithm is a widely used path planning method in fields such as robotics and unmanned aerial vehicles (UAVs) [28]. Its main idea is to construct a tree that spans the entire space by randomly sampling points in the environment, with the goal of findingotherwise, generate the new node ?? directly at the position of ?? . a path from the start point to the target.

As shown in Figure 4, the steps of the RRT algorithm are as follows:

![](images/c8e59a33af4840187185976ffec015478b5338374cc325fa62f13abb8a4dcb6e.jpg)

<details>
<summary>flowchart</summary>

```mermaid
graph TD
    A["x_init"] --> B["X_near"]
    B --> C["X_new"]
    C --> D["X_rand"]
    style A fill:#000,stroke:#000
    style B fill:#000,stroke:#000
    style C fill:#000,stroke:#000
    style D fill:#000,stroke:#000
```
</details>

Figure 4. Schematic diagram of RRT algorithmFigure 4. Schematic diagram of RRT algorithm.

The input to the RRT algo1. Randomly sample a point $X _ { r a n d }$ includes the initiin the free space.   
while the output is2. Find the node $X _ { n e a r }$ ph containing a feasible path. The clasin the random tree T that is closest to $X _ { r a n d } .$   
r3. dom sampling throughout the enCalculate the distance between $X _ { n e a r }$ pace,and $X _ { r a n d }$ ding good robustness, particularly i. If the distance is greater than the h-dimensional spaces. However, thstep size u, move a distance u from $X _ { n e a r }$ generattowards $X _ { r a n d }$ the classic RRT is geto obtain a new node $X _ { n e w } ;$ optimal, and it lacks a subsequent otherwise, generate the new node $X _ { n e w }$ ization process. As a resudirectly at the position of $X _ { r a n d }$ c.   
as low vertex utilization, slow convergen4. If there is a straight-line path between $X _ { n e w }$ d paand $X _ { n e a r } ,$ tabili add $X _ { n e w }$ to the random tree T, with $X _ { n e a r }$ as its parent; otherwise, proceed to the next iteration.

The input to the RRT algorithm includes the initial point, the goal point, and the map, while the output is a graph containing a feasible path. The classic RRT algorithm performs random sampling throughout the entire space, providing good robustness, particularly in high-dimensional spaces. However, the path generated by the classic RRT is generally suboptimal, and it lacks a subsequent optimization process. As a result, it faces issues such as low vertex utilization, slow convergence, and path instability.

# 3.2. RRT\*

The RRT\* algorithm proposed by Karaman et al. [29] is an extension of the RRT algorithm that introduces two additional procedures:

1. Parent Search: This procedure identifies a suitable low-cost parent node for the candidate node.   
2. Rewire: This procedure reconnects existing nodes to the candidate node to improve the overall path quality.

The RRT\* algorithm is an improvement over the RRT algorithm. Unlike the classic RRT, which focuses solely on connecting the start and goal points, RRT\* also considers the reconnection of neighboring nodes during the expansion of new nodes to minimize path costs. RRT\* is asymptotically optimal, meaning that, with a sufficiently large number of samples, it can converge onto the optimal solution.

The RRT\* algorithm includes a rewiring procedure (Rewire) when selecting the parent node. Specifically, within a neighborhood centered at $X _ { n e w }$ with radius $r ,$ the algorithm identifies the node that, when connected to $X _ { n e w } ,$ results in the minimum path cost $( \mathrm { i . e . , }$ the length of the path from the start to $X _ { n e w } )$ . This node $X _ { m i n }$ is then selected as the new parent node for $X _ { n e w } ,$ replacing the previous nearest node Xnear. A diagram illustrating the rewiring process is shown in Figure 5.

![](images/c4bd4e6e7ffcaf4f104cb742fc57fbcb40a9ba5867f803b16206b3500e8744c5.jpg)

<details>
<summary>flowchart</summary>

```mermaid
graph TD
    A["x_init"] --> B["X_min"]
    B --> C["X_new"]
    C --> D["X_rand"]
    D -.-> C
    style A fill:#000,stroke:#000
    style B fill:#000,stroke:#000
    style C fill:#000,stroke:#000
    style D fill:#000,stroke:#000
```
</details>

Figure 5. Schematic diagram of the rewiring process of RRT\* algorithmFigure 5. Schematic diagram of the rewiring process of RRT\* algorithm.

# 3.3. Quick-RRT\*

The Quick-RRT\* (QRRT\*) algorithm, proposed by Jeong et al. [30], combines RRT\* with an additional search procedure that examines the ancestors of the selected parent node. node. Compared to the paths generated by RRT\*, this algorithm utilizes the triangle ineCompared to the paths generated by RRT\*, this algorithm utilizes the triangle inequality property to expand the set of potential parent nodes, thereby producing paths with lower costs [31].

When the state $X _ { n e w }$ is added to the tree, QRRT\* searches the set of nearby vertices $X _ { n e a r }$ to find the vertex that, like in RRT\*, offers the lowest-cost path to $X _ { n e w }$ . However, it also considers the ancestors of $V _ { n e a r }$ :based on the depth parameter: Depth, as illustrated in Figure 6 (where Depth is set to 2). If the triangle inequality holds for the cost function, and as long as the path is collision-free, the parent node of any vertex EW $X _ { n e a r } \in V _ { n e a r }$ ∈ ??will always7 of 20 always generate a lower-cost pgenerate a lower-cost path than $X _ { n e a r }$ h.

![](images/464756e94c4b7228b7ceb89fe8fd0c7b076f5435970f9eb3e6aa11c553e0e3a9.jpg)

<details>
<summary>text_image</summary>

Xnear
Xnew
</details>

Figure 6. Schematic diagram of backtracking ancestor node process of QRRT\* algorithm (Depth = 2)Figure 6. Schematic diagram of backtracking ancestor node process of QRRT\* algorithm (Depth = 2).

Figure 6 illustrates the working principle of QRRT\* (Depth = 2), compared to RRT\*. When a new sample $X _ { n e w }$ (the red star in Figure 7) is added, RRT\* only searches the nearby vertices $X _ { n e a r }$ (the gray points) and connects ?? $X _ { n e w }$ to one of them. However, QRRT\* searches?? both $X _ { n e a r }$ and the ancestors of $X _ { n e a r } ,$ as shown in Figure 7b. As a result, QRRT\* finds a better path compared to RRT\*. Figure 7c,d show the significant differences in the Rewire procedure between RRT\* and QRRT\*, where QRRT\* not only straightens the path to in the Rewire procedure between RRT\* and QRRT\*, where QRRT\* not only straighten $X _ { n e w }$ but also straightens the paths to the nearby vertices.

![](images/cdca11e65ea82a928a0a60e9dedd4dd198b02b71c2f3333e1404960eaf917020.jpg)

<details>
<summary>natural_image</summary>

Geometric diagram showing a circle with internal points and connecting lines, featuring a red star at the center (no text or symbols)
</details>

(a)

![](images/4458ab65c890272d5b1413e62b067fd83f05b5c8893814ba08183df9b37878b4.jpg)

<details>
<summary>natural_image</summary>

Geometric diagram showing a circle with internal points and connecting lines, featuring a red star at the center (no text or symbols)
</details>

(b)

![](images/2b0336f6a44f5d2b4bb1f083d52b3204eee49f08094c84bbe93d817c543899b3.jpg)

<details>
<summary>natural_image</summary>

Abstract diagram with a circle, star, and connected nodes (no text or symbols)
</details>

(c)

![](images/d17ca578af1e984b4e4873fdde5cd3c2df13d16e92dbb78b24cc44fb9ef9eb45.jpg)

<details>
<summary>natural_image</summary>

Geometric diagram showing a circle with internal points and connecting lines, featuring a red star at the center (no text or symbols)
</details>

(d)   
Figure 7. Schematic diagram of RRT\*, QRRT\* algorithms. (a) ChooseParent procedure of RRT\* algo-Figure 7. Schematic diagram of RRT\*, QRRT\* algorithms. (a) ChooseParent procedure of RRT\* rithm; (b) ChooseParent procedure of QRRT\* algorithm; (c) Rewire procedure of RRT\* algorithm; (d) algorithm; (b) ChooseParent procedure of QRRT\* algorithm; (c) Rewire procedure of RRT\* algorithm; Rewire procedure of QRRT\* algorithm. (d) Rewire procedure of QRRT\* algorithm.

# 4. Proposed Algorithm

# 4.1. PSO-QRRT\* Algorithm

The basic principles of the existing RRT series algorithms have been introduced earlier. In these algorithms, the tree is expanded by performing random sampling in the feasible space, and the expansion of the random tree lacks directionality. Therefore, this paper proposes a sampling procedure to improve the random sampling process and optimize the expansion of the path random tree. The proposed method uses the PSO algorithm [26] to optimize the sampling process, utilizing PSO-optimized sampling points to expand the tree rather than relying entirely on random sampling, thus making the expansion of the random tree more directional. However, through theoretical analysis, it is not difficult to find that since only the next sampling point is considered, this method is prone to getting stuck in local optima, whereas the QRRT\* algorithm considers ancestor nodes. By combining the QRRT\* algorithm with the PSO-optimized random sampling method and using QRRT\*’s ancestor search procedure to select better parent nodes for candidate nodes, this issue can be avoided. The pseudocode for the PSO-QRRT\* algorithm is shown in Algorithm 1.

Algorithm 1: PSO-QRRT\*

INPUT: Environment map; Initial point $x _ { i n i t } ;$ Goal $x _ { g o a l } ;$ Maximum number of samples k; Threshold tol; Step size δ; Depth d; Neighborhood radius r.

OUTPUT: Random tree T.   
1. $V \leftarrow x_{init}; E \leftarrow \varnothing; T \leftarrow (V, E)$ 2. for i = 1 to k do
3. $x_{rand} \leftarrow GetSample(obj)$ 4. $x_{near} \leftarrow Nearest(V, x_{rand})$ 5. $x_{new} \leftarrow NewVertex(x_{near}, x_{rand}, \delta)$ 6. $\sigma \leftarrow Steer(x_{near}, x_{new})$ 7. if CollisionFree( $\sigma, map$ ) then
8. $X_{neighbor} \leftarrow Near(x_{new}, V, r)$ 9. $X_{ancestry} \leftarrow Ancestry(X_{neightbor}, V, d)$ 10. $x_p \leftarrow ChooseParent(x_{new}, x_{near}, X_{neighbor} \cup X_{ancestry}, \sigma)$ 11. $\sigma_p \leftarrow ChooseParent(x_{new}, x_{near}, X_{neighbor} \cup X_{ancestry}, \sigma)$ 12. $T = (V, E) \leftarrow Reconnect(x_{new}, x_p, \sigma_p, T = (V, E))$ 13. $T \leftarrow Rewire(x_{new} \cup X_{ancestry}, X_{neighbor})$ 14. if $Distance(x_{new}, x_{goal}) < tol$ then
15. return T
16. end if
17. end if
18. end for
19. return T

To optimize the random sampling process, the algorithm proposed in this paper designs the GetSample function, which utilizes the PSO algorithm to optimize the sampling points. The pseudocode for the GetSample function is shown in Algorithm 2.

Algorithm 2: GetSample(obj)

INPUT: Population size s; Inertia weight w; Number of iterations n; Damping coefficient wDamping; Learning coefficient $c _ { 1 } , c _ { 2 } ;$ Fitness function fitness().

OUTPUT: Random state randState.   
1. samplelist ← SampleInit (s)
2. Initialize pos, vel, pBest, gBest
3. for i = 1 to n do
4.    vel ← vUpdate(pos, vel, pBest, gBest, w, c1, c2)
5.    pos ← pos + vel
6.    cost ← cUpdate(pos, x_goal, fitness())
7.    pBest ← pBUdate(pos, cost, pBest)
8.    gBest ← gBUdate(pos, cost, gBest)
9.    w ← w * wDamping
10. end for
11. randState ← gBest.Pos
12. return randState

In this function, firstly, particles are randomly initialized in the sampling space, with their positions representing potential sampling points. Subsequently, a user-defined fitness function, referred to as $' f i t n e s s ^ { \prime } ,$ , is utilized to evaluate both pbest and gbest. Finally, iterative updates are conducted, and the optimized sampling points are generated at the end.

The update rules for the velocity and position of the particles are described by the following equations:

$$
v e l _ {i} ^ {\text { new }} = w \cdot v e l _ {i} ^ {\text { old }} + c _ {1} \cdot r _ {1} \cdot (p b e s t _ {i} - p o s _ {i}) + c _ {2} \cdot r _ {2} \cdot (g b e s t - p o s _ {i}) \tag {5}
$$

$$
\operatorname{pos} _ {i} ^ {\text { new }} = \operatorname{pos} _ {i} ^ {\text { old }} + \operatorname{vel} _ {i} ^ {\text { new }} \tag {6}
$$

where $v e l _ { i }$ is the velocity of the particle, $p o s _ { i }$ is the position of the particle, w is the inertia weight, $c _ { 1 }$ and $c _ { 2 }$ are the learning coefficient, $r _ { 1 }$ and௜ $r _ { 2 }$ are random numbers, $p b e s t _ { i }$ is the individual best position of the particle, and gbest is the global best position.ଵ ଶ ଵ ଶ

The fitness function should comprehensively consider the following two factors to௜ balance directionality and feasibility, as illustrated in Figure 8:

1. The distance to the goal.   
2. Collision penalty: This involves checking whether the line connecting the current particle to the goal intersects with any obstacles. If a collision occurs, it indicates that extending in this direction will inevitably lead to a collision with an obstacle. Therefore, a penalty value should be imposed to encourage the particle to deviate from this point.point.

![](images/fb4ad49972d8ef9e9ac269eb7aa3472e2347c089933ab901f8764d8702e4cec0.jpg)

<details>
<summary>flowchart</summary>

```mermaid
graph TD
    A["Start"] --> B{obstacle}
    B --> C{directionality ✓}
    B --> D{collision ✓}
    B --> E{feasibility ✓}
    C --> F["Goal"]
    D --> F
    E --> F
    B --> G{obstacle}
    G --> H["Goal"]
    G --> I{directionality ✓}
    G --> J{collision ✓}
```
</details>

Figure 8. Schematic diagram of the fitness function operation process.

Consequently, the fitness function can be represented as follows:

$$
\text { Fitness } = \omega_ {1} \cdot \text { DistanceToGoal } + \omega_ {2} \cdot \text { CollisionPenalty } \tag {7}
$$

$$
\text { CollisionPenalty } = \left\{ \begin{array}{l l} P & \text { if   collision   occurs } \\ 0 & \text { if   no   collision } \end{array} \right. \tag {8}
$$

where $\omega _ { 1 }$ and $\omega _ { 2 }$ are weights that adjust the relative importance of DistanceToGoal and CollisionPenalty in the fitness function.

# 4.2. Constraint Module

Based on the method of ancestor node backtracking of the QRRT\* algorithm and utilizing the PSO algorithm to optimize the random sampling process, the PSO-QRRT\* algorithm was proposed. However, as previously discussed, for HRMs, due to the existence of joint angle constraints, the path planner should satisfy certain deflection angle constraints to ensure that the path is feasible for the HRMs. To meet this constraint, this paper proposes a maximum deflection angle constraint module (Constraint module) to improve the PSO-QRRT\* algorithm, thereby proposing a Constraint-PSO-QRRT\* algorithm (CP-QRRT\*). The pseudocode for the CP-QRRT\* algorithm is shown in Algorithm 3.

To limit the maximum deflection angle of the path, the Constraint module should include both the calculation of the deflection angle and the decision criteria. The principle is as follows:

1. First, calculate the direction vector $\pmb { d } _ { n e w }$ of the line connecting $\boldsymbol { x } _ { n e w }$ and $x _ { n e a r } ,$ as well as the direction vector $\pmb { d } _ { n e a r }$ of the line connecting $x _ { n e a r }$ and its parent node.   
2. Calculate whether the angle between the two vectors satisfies the maximum path deviation angle constraint. If it does not, replan the direction using the Reset function (i.e., deflect $\pmb { d } _ { n e a r }$ by $\phi _ { m a x }$ to obtain a new direction vector $d _ { n e w } ^ { ' } )$ . Finally, return the expansion direction of the new node $\boldsymbol { x } _ { n e w }$ . This process is illustrated in Figure 9.

Algorithm 3: CP-QRRT\*   
INPUT: Environment map; Initial point $x _ { i n i t } ;$ Goal $x _ { g o a l } ;$ Maximum number of samples k; Threshold tol; Step size δ; Depth d; Neighborhood radius r.   
OUTPUT: Random tree T.

1. $V \leftarrow x_{init}; E \leftarrow \varnothing; T \leftarrow (V, E)$ 2. for i = 1 to k do

3. $x_{rand} \leftarrow GetSample(obj)$ 4. $x_{near} \leftarrow Nearest(V, x_{rand})$ 5. $x_{new} \leftarrow NewVertex(x_{near}, x_{rand}, \delta)$ 6. $\sigma \leftarrow Steer(x_{near}, x_{new})$ 7. if CollisionFree( $\sigma, map$ ) then

8. $x_{new} \leftarrow Constraint(x_{rand}, x_{near}, T)$ 9. $\sigma \leftarrow Steer(x_{near}, x_{new})$ 10. if CollisionFree( $\sigma, map$ ) then

11. $X_{neighbor} \leftarrow Near(x_{new}, V, r)$ 12. $X_{ancestry} \leftarrow Ancestry(X_{neighbor}, V, d)$ 13. $x_p \leftarrow ChooseParent(x_{new}, x_{near}, X_{neighbor} \cup X_{ancestry}, \sigma)$ 14. $\sigma_p \leftarrow ChooseParent(x_{new}, x_{near}, X_{neighbor} \cup X_{ancestry}, \sigma)$ 15. $T = (V, E) \leftarrow Reconnect(x_{new}, x_p, \sigma_p, T = (V, E))$ 16. $T \leftarrow Rewire(x_{new} \cup X_{ancestry}, X_{neighbor})$ 17. if Distance( $x_{new}, x_{goal}$ ) < tol then

18. return T

19. end if

20. end if

21. end if

22. end for

23. return T

![](images/10bc2ebe2a668627aa3ed80ade017e44df8242ca9e49634d04666b74f8539035.jpg)

<details>
<summary>flowchart</summary>

```mermaid
graph TD
    A["X_parent"] --> B["X_near"]
    B --> C["X_new'"]
    B --> D["X_new"]
    C --> E["d_new'"]
    D --> F["d_new"]
    style A fill:#000,stroke:#000,color:#fff
    style B fill:#000,stroke:#000,color:#fff
    style C fill:#000,stroke:#000,color:#fff
    style D fill:#000,stroke:#000,color:#fff
    style E fill:#000,stroke:#000,color:#fff
    style F fill:#000,stroke:#000,color:#fff
```
</details>

??Figure 9. Schematic diagram of expanding $\boldsymbol { d } _ { n e w }$ .

The pseudocode for the Constraint module is shown in Algorithm 4:

ሺAlgorithm 4: Constraint $( x _ { r a n d } , x _ { n e a r } , T )$   
1. $d_{new} = x_{new} - x_{near}$ 2. $d_{near} = T(near, parent)$ 3. if $\arccos\left(\frac{\mathbf{d}_{rand}\cdot\mathbf{d}_{near}}{|\mathbf{d}_{rand}|\cdot|\mathbf{d}_{rand}|}\right) > \phi_{max}$ 4. $d_{new} = Reset(d_{near}, d_{new}, \phi_{max})$ 5. end if
6. return $d_{new}$

# . return ??5. Simulations and Experiment

# 5.1. Environment

ulations and Experiment HRMs are capable of operating in confined spaces, accessing environments where 1. Environment human intervention is challenging, and navigating around obstacles to accurately reach the desired position, making them well-suited for tasks in narrow and hazardous areas. To validate the effectiveness of the proposed algorithm, this section constructs two 2D obstacle maps and one 3D map that simulate confined spaces, as shown in Figure 10. The 2D obstacle maps measure $8 0 0 \times 6 5 0$ and feature two walls (top and bottom), as well as some black circular obstacles of varying sizes to simulate obstacles found in real-world operational scenarios. Meanwhile, the 3D obstacle map measures $1 0 0 \times 1 0 0 \times 1 2 0$ and features two walls, as well as a cylinder to simulate obstacles found in real-world operational scenarios. The start and goal positions of the 2D maps are (200, 650) and (600, 40), respectively, and the start and goal positions of the 3D map are (30, 0, 60) and (30, 90, 60), respectively. The res two walls, as well as a cylinder to simulate obstacles found in real-world operational simulation experiments presented in this paper were conducted on a Windows 11 operating system equipped with an Intel Core i9-8950HK processor (clock speed: 2.90 GHz) and 16 GB of RAM.

![](images/20e2e03fb6c7a241437b090814f920e3d6020cf384546ade0e4c4bcdd9832b61.jpg)  
(a)

![](images/9e7d2b5ac93f0312ef22ebea479f9e65165fe9b6e96c7cc26162b129709afd57.jpg)

<details>
<summary>bubble</summary>

| X    | Y    | Size |
|------|------|------|
| 200  | 550  | 100  |
| 400  | 350  | 150  |
| 500  | 250  | 50   |
| 600  | 150  | 100  |
| 700  | 50   | 50   |
| 800  | 250  | 100  |
</details>

(b)

![](images/ae049d7413a8e85bec955153d86927bfe7c55c11877bc8440ecf1f4fbf7db844.jpg)

<details>
<summary>bar</summary>

| Point | X    | Y    |
|-------|------|------|
| goal  | 40   | 100  |
| start | -10  | 60   |
</details>

(c)   
Figure 10. Different maps used for simulations. (a) Map1; (b) Map2; (c) Map3Figure 10. Different maps used for simulations. (a) Map1; (b) Map2; (c) Map3.(a) (b) (c)

# 5.2. Simulation 15.2. Simulation 1

First, path planning was conducted using the RRT, RRT\*, QRRT\*, and PSO-QRRT\*First, path planning was conducted using the RRT, RRT\*, QRRT\*, and PSO-QRRT\*5.2. Simulation 1 algorithms on the obstacle maps. The parameter Depth for both the QRRT\* and PSOalgorithms on the obstacle maps. The parameter Depth for both the QRRT\* and PSO-QRRT\*First, path planning was conducted using the RRT, RRT\*, QRRT\*, and PSO-QRRT\* QRRT\* algorithms was set to 2, while the population size for the PSO-QRRT\* algorithmalgorithms was set to 2, while the population size for the PSO-QRRT\* algorithm wasalgorithms on the obstacle maps. The parameter Depth for both the QRRT\* and PSOwas configured to 20. The paths obtained by each algorithm are shown in Figures 11–13,configured to 20. The paths obtained by each algorithm are shown in Figures 11–13, where where the red line denotes the final planned path, and the blue lines represent the randomthe red line denotes the final planned path, and the blue lines represent the random trees trees generated during the planning process. A comparison of the performance metrics ogenerated during the planning process. A comparison of the performance metrics of eachtrees generated during the planning process. A comparison of the performance metrics of each algorithm is provided in Talgorithm is provided in Table 2.each algorithm is provi

![](images/d054c99c010c4d542238bd20de1d57ded94c7c3454f854a5d683dbd948887d4d.jpg)

<details>
<summary>line</summary>

| X   | Y    |
| --- | ---- |
| 200 | 600  |
| 300 | 500  |
| 400 | 400  |
| 500 | 300  |
| 600 | 200  |
| 700 | 100  |
</details>

(a)

![](images/037336a3abecebffae060c590c5f0c7e828e71be6f409c3aeeda2567bfa35b5a.jpg)

<details>
<summary>line</summary>

| X    | Y    |
| ---- | ---- |
| 200  | 600  |
| 300  | 500  |
| 500  | 400  |
| 600  | 300  |
</details>

(b)

![](images/1b1eac8d6d1567524fab2f3b4b32d71ef54ad096833a02790c8b21e545e6f6fb.jpg)

<details>
<summary>line</summary>

| X=  | Y    |
| --- | ---- |
| 200 | 600  |
| 300 | 500  |
| 400 | 400  |
| 500 | 300  |
| 600 | 200  |
| 700 | 100  |
| 800 | 0    |
</details>

(c)

![](images/2ad20586a531a0e0201cf46d121642fe79e54cd72124aca24f2851b5b9fa6468.jpg)

<details>
<summary>line</summary>

| X    | Y    |
| ---- | ---- |
| 200  | 600  |
| 300  | 500  |
| 400  | 200  |
| 500  | 100  |
| 600  | 50   |
| 700  | 25   |
| 800  | 10   |
</details>

(d)   
Figure 11. Simulation results of each algorithm for Map1. (a) RRT algorithm; (b) RRT\* algorithm; (c) Figure 11. Simulation results of each algorithm for Map1. (a) RRT algorithm; (b) RRT\* algorithm; QRRT\* algorithm; (d) PSO-QRRT\* algor(c) QRRT\* algorithm; (d) PSO-QRRT\* algorithm.

![](images/d6fd164d3455cd3396939735dcefdd294b05201a458ad3975322ad34303fcbfe.jpg)

<details>
<summary>bubble</summary>

| x    | y    | size |
| ---- | ---- | ---- |
| 200  | 600  | 10   |
| 300  | 500  | 15   |
| 400  | 400  | 20   |
| 500  | 300  | 25   |
| 600  | 200  | 30   |
| 700  | 100  | 35   |
| 800  | 50   | 40   |
</details>

(a)

![](images/6b86f5bf54a65e80d293f59ad5e672e236174a53253c7b3cdbfc93b3392687f8.jpg)  
(b)

![](images/b000ad6f8b719e5c02563f141ba6df6a94ce0c52790e2f02bfe9929bf4205374.jpg)

<details>
<summary>bubble</summary>

| X | Y | Size (Relative) |
|---|---|---|
| 200 | 600 | Small |
| 300 | 500 | Medium |
| 400 | 400 | Medium |
| 500 | 300 | Small |
| 600 | 200 | Small |
| 700 | 100 | Small |
| 800 | 0 | Small |
The chart displays a network of blue vectors radiating from the origin to the right, with a red line connecting them to the center. Black circles are scattered across the plane, likely representing outliers or key observations. No explicit title or legend is present.
</details>

(c)

![](images/1967c80f64964337297a7cef51c8a9b328b88587393542c419d1d6a11db652a4.jpg)

<details>
<summary>bubble</summary>

| X    | Y    | Size |
|------|------|------|
| 200  | 600  | Large |
| 300  | 500  | Medium |
| 400  | 400  | Small |
| 500  | 300  | Medium |
| 600  | 200  | Small |
| 700  | 100  | Small |
| 800  | 0    | Small |
</details>

(d)

Figure 12. Simulation results of each algorithm for Map2. (a) RRT algorithm; (b) RRT\* algorithm; (c) Figure 12. Simulation results of each algorithm for Map2. (a) RRT algorithm; (b) RRT\* algorithm; QRRT\* algorithm; (d) PSO-QRRT\* algori(c) QRRT\* algorithm; (d) PSO-QRRT\* algorithm.   
![](images/d9a68990e26fbf8b17f788a0b313b0bbddbc54407cb45bb923a5b5c9f20cafe1.jpg)

<details>
<summary>network</summary>

| x  | y  | node |
|----|----|------|
| 40 | 100| goal |
| -20| 60 | start |
</details>

(a)

![](images/2051b3a60e8a60e2ad2d78e1889f180eebc751e223e32e8a86cc4a55137c86d0.jpg)

<details>
<summary>line</summary>

| x  | y  |
|----|----|
| -5 | 60 |
| 0  | 100|
| 5  | 60 |
| 10 | 40 |
| 15 | 20 |
| 20 | 0  |
</details>

(b)

![](images/f8605ac47e15dfca44233b61c9ee954baf2735ef0b516fb22833ca9b2c84f4df.jpg)

<details>
<summary>line</summary>

| x  | y  |
|----|----|
| 0  | 60 |
| 20 | 50 |
| 40 | 40 |
| 60 | 30 |
| 80 | 20 |
| 100| 10 |
</details>

(c)

![](images/70041cd5be8016cc1fcb0d858fd63e0a5713956d5abf839daf99c13fd2aebff9.jpg)

<details>
<summary>other</summary>

| X  | Y  | Z  |
|----|----|----|
| 0  | 120| 0  |
| -20| 60 | 0  |
| 0  | 0  | 120|
</details>

(d)   
Figure 13. Simulation results of each algorithm for Map3. (a) RRT algorithm; (b) RRTFigure 13. Simulation results of each algorithm for Map3. (a) RRT algorithm; (b) RRT\* algorithm; QRRT\* algorithm; (d) PSO-QRR(c) QRRT\* algorithm; (d) PSO-QRRT\* algorithm.

Table 2. Comparison of the performance metrics of each algorithm. (The data of path length and planning time in each group represent the average of 10 experimental trials). 

<table><tr><td>Map</td><td>Performance Metrics</td><td>RRT</td><td>RRT*</td><td>QRRT*</td><td>PSO-QRRT*</td></tr><tr><td rowspan="3">Map1</td><td>Path Length</td><td>1136.81</td><td>867.21</td><td>785.06</td><td>765.72</td></tr><tr><td>Planning Time/s</td><td>0.09</td><td>0.29</td><td>2.30</td><td>2.06</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>127.68</td><td>86.91</td><td>53.77</td><td>37.82</td></tr><tr><td rowspan="3">Map2</td><td>Path Length</td><td>984.68</td><td>862.83</td><td>778.61</td><td>780.03</td></tr><tr><td>Planning Time/s</td><td>0.21</td><td>0.34</td><td>2.64</td><td>2.24</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>118.60</td><td>88.57</td><td>44.07</td><td>42.39</td></tr><tr><td rowspan="3">Map3</td><td>Path Length</td><td>201.72</td><td>137.64</td><td>99.69</td><td>95.07</td></tr><tr><td>Planning Time/s</td><td>0.16</td><td>0.20</td><td>0.78</td><td>0.64</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>130.73</td><td>112.68</td><td>57.91</td><td>43.70</td></tr></table>

The simulation results above indicate that, within the obstacle maps, both the RRT and RRT\* algorithms exhibit relatively short planning times; however, the paths they generate are longer and exhibit redundancy. The QRRT\* algorithm significantly enhances the quality of the planned path, resulting in a shorter path; however, it requires a longer planning time. In contrast, the PSO-QRRT\* algorithm proposed in this paper effectively balances path length with planning speed. It produces the shortest path among the four algorithms while also demonstrating shorter planning times compared to QRRT\*.

As mentioned earlier, there is a certain relationship between the maximum joint angle and the maximum path deflection angle. When the path step size is equal to the length of the manipulator segment, the calculation of the maximum path deflection angle is as follows: Given that the maximum joint angle $\theta _ { m a x }$ is 35◦, substituting $\begin{array} { r } { \theta _ { m a x } = \frac { \pi } { 6 } } \end{array}$ into Equation (2) yields a maximum path deflection angle $\phi _ { m a x }$ of approximately 33.53◦.

However, as shown in Table 2, the maximum deflection angles of the paths planned by all four algorithms exceed the limit of 33.53◦, rendering them infeasible for the HRM. Therefore, it is necessary to incorporate a maximum deflection angle constraint into the path planning algorithm to ensure that the maximum deflection angle of the final planned path does not exceed 33.53◦. Consequently, improvements should be made to the existing path planning algorithms by introducing the maximum deflection angle constraint module (Constraint module) previously mentioned.

# 5.3. Simulation 2

Based on the simulation results and Table 2, it can be observed that the paths generated by RRT and RRT\* algorithms exhibit considerable redundancy, making the introduction of the Constraint module into these algorithms impractical. Therefore, the Constraint module is introduced into the QRRT\* and PSO-QRRT\* algorithms for simulation, allowing for a comparison of the performance of the C-QRRT\* and CP-QRRT\* algorithms.

Simulations were conducted in the same environment, and the final planned path along with the random tree is illustrated in Figures 14–16. A comparison of the performance metrics of the two algorithms is provided in Table 3.

![](images/3d1a68657099d512ceb2a25089a580a299f02ddb16bd57e40c7cf204d70d19be.jpg)

<details>
<summary>line</summary>

| X    | Y    |
| ---- | ---- |
| 200  | 600  |
| 300  | 500  |
| 400  | 400  |
| 500  | 300  |
| 600  | 200  |
| 700  | 100  |
| 800  | 0    |
</details>

(a)

![](images/01e4a1e0140c80bcc7deb86ee81b50bd62809b9e30b2f0e400c84f51e05ae4be.jpg)

<details>
<summary>other</summary>

| X    | Y    |
|------|------|
| 200  | 600  |
| 300  | 500  |
| 500  | 250  |
| 600  | 100  |
</details>

(b)

Figure 14. Simulation results of each algorithm considering maximum deflection anFigure 14. Simulation results of each algorithm considering maximum deflection angle constraintsfor Map1. (a) C-QRRT algorithm; (b) CP-QRRT\* algorithm. for Map1. (a) C-QRRT algorithm; (b) CP-QRfor Map1. (a) C-QRRT algorithm; (b) CP-QRRT\* algorithm.   
![](images/70d7a56f0e57bfdffb5f50df308953109ba8c3e1ab4e698331a69bc9ef27f104.jpg)

<details>
<summary>bubble</summary>

| X    | Y    | Size |
|------|------|------|
| 200  | 600  | Large |
| 300  | 500  | Medium |
| 400  | 400  | Small |
| 500  | 300  | Medium |
| 600  | 200  | Small |
| 700  | 100  | Small |
| 800  | 0    | Small |
</details>

(a)

![](images/2b57237b45b08f309a33f872fcb82529adff6674e6de091e9040cded6fd745ba.jpg)

<details>
<summary>line</summary>

| x    | y    |
| ---- | ---- |
| 200  | 650  |
| 300  | 500  |
| 400  | 400  |
| 500  | 300  |
| 600  | 100  |
</details>

(b)

Figure 15. Simulation results of each algorithm considering maximum deflection angle constraintsfor Map2. (a) C-QRRT algorithm; (b) CP-QRRT\* algorithm. for Map2. (a) C-QRRT algorithm; (b) CP-QRRT\* algorithm.   
![](images/71e937c88adfacc01f49f5c382ee2653c007db885d6ce6997b2c40549beb3eda.jpg)

<details>
<summary>scatter</summary>

| X  | Y  | Vector Field |
|----|----|--------------|
| -20| 60 | Start        |
</details>

(a)

![](images/78d78b4422dc93ce55325336cccc5130272230f284903edf8208ae0e07c59361.jpg)

<details>
<summary>bar</summary>

| x    | y    |
| ---- | ---- |
| 0    | 65   |
| 40   | 120  |
</details>

(b)   
Figure 16. Simulation results of each algorithm considering maximum deflection aFigure 16. Simulation results of each algorithm considering maximum deflection angle constraints for Map3. (a) C-QRRT algorithm; (b) CP-Qfor Map3. (a) C-QRRT algorithm; (b) CP-QRRT\* algorithm.

Table 3. Comparison of the performance metrics of the two algorithms. (The data of path length and planning time in each group represent the average of 10 experimental trials). 

<table><tr><td>Map</td><td>Performance Metrics</td><td>C-QRRT*</td><td>CP-QRRT*</td></tr><tr><td rowspan="3">Map1</td><td>Path Length</td><td>772.60</td><td>768.94</td></tr><tr><td>Planning Time/s</td><td>4.76</td><td>2.89</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>30.55</td><td>33.53</td></tr><tr><td rowspan="3">Map2</td><td>Path Length</td><td>770.32</td><td>762.03</td></tr><tr><td>Planning Time/s</td><td>6.84</td><td>3.89</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>28.76</td><td>31.64</td></tr><tr><td rowspan="3">Map3</td><td>Path Length</td><td>101.62</td><td>99.63</td></tr><tr><td>Planning Time/s</td><td>1.64</td><td>0.87</td></tr><tr><td>Maximum Path Deflection Angle/°</td><td>33.53</td><td>33.48</td></tr></table>

The simulation results indicate that after the introduction of the Constraint module, the maximum deflection angle of the paths planned by the two algorithms does not exceed 33.53◦, rendering them feasible for the HRM. This result demonstrates the effectiveness of the proposed Constraint module in keeping the joint angles within the allowable range and highlights its potential for broader applications.

# 5.4. Experiment

The experiment in this section is designed to verify that the path planned by the proposed algorithm is practically trackable for HRMs. The experimental scenario is consistent with the 3D map constructed in the simulation part of the paper. In practical applications, it is necessary to ensure that the end-effector reaches the target position with a specific orientation, and given the inherent errors in path tracking, the actual motion trajectory of the HRM may exhibit minor deviations from the planned path. However, these deviations do not affect the validation of the path’s feasibility. As stated at the end of Section 2, this paper focuses exclusively on the path planning aspect, aiming to generate a feasible path for subsequent path tracking, and does not explore the specifics of path tracking methods. The experimental results at different times are shown in Figure 17, which demonstrate that the path planned by the proposed algorithm in this paper is practically trackable for the HRM.

![](images/50cb9118e4dfa94686e26f144e99951e97a91c1f873b718fa242a8aa5b035fad.jpg)

<details>
<summary>natural_image</summary>

Interior view of a lab or testing setup with a white enclosure, equipment, and a computer monitor (no visible text or symbols)
</details>

(a)

![](images/b6e650e13d70eae5f6959fa116932b82644b304fead28ceb68ec60d184927b91.jpg)

<details>
<summary>natural_image</summary>

Interior view of a white modular device with a star-shaped star on the left side, connected by a mechanical arm (no visible text or symbols)
</details>

(b)

![](images/bbeaa5acb59cefd227cc6eb9c364cdab74b71c5e6ada98ea2f88b69bac20e22c.jpg)

<details>
<summary>natural_image</summary>

Interior view of a laboratory apparatus with metal frame and mechanical components (no visible text or symbols)
</details>

![](images/57427e29b3ae8aea9e545bfb1eb2afe4238ff876790cd431f5f0228a168a34c7.jpg)

<details>
<summary>natural_image</summary>

Interior view of a mechanical testing apparatus with transparent enclosure and metal components (no visible text or symbols)
</details>

Figure 17. Experimental results at different times. (a) t = 0 s; (b) t = 15 s ; (c) t = 30 s; (d) t = 45 s. Figure 17. Experimental results at different times. (a) t = 0 s; (b) t = 15 s; (c) t = 30 s; (d) t = 45 s.

# 6. Discussion6. Discussion

The comparison of planning time and path length of the four algorithms is presentedThe comparison of planning time and path length of the four algorithms is presented in Figure 18. Simulation 1 demonstrates that both RRT and RRT\* exhibit path redundancy,in Figure 18. Simulation 1 demonstrates that both RRT and RRT\* exhibit path redundancy, whereas QRRT\* is capable of generating shorter paths but requires a longer planning time.whereas QRRT\* is capable of generating shorter paths but requires a longer planning time. However, the PSO-QRRT\* algorithm proposed in this paper effectively balances path lengthHowever, the PSO-QRRT\* algorithm proposed in this paper effectively balances path with planning speed. It produces the shortest path among the four algorithms while alsolength with planning speed. It produces the shortest path among the four algorithms demonstrating shorter planning times compared to QRRT\*.while also demonstrating shorter planning times compared

![](images/0abc59bc2eca02974fcbfa38cf9c816df8711f7f277e109a3c2d054cc185d5e3.jpg)

<details>
<summary>bar_line</summary>

| Model | Path Length | Planning Times |
| :--- | :--- | :--- |
| RRT | 1140 | 0.1 |
| RRT* | 870 | 0.3 |
| QRRT* | 790 | 2.2 |
| PSO-QRRT* | 770 | 2.0 |
</details>

(a)

![](images/3608b56429cce402c95366afca6df0760f9939d1ffd69a8ed00341e653955af9.jpg)

<details>
<summary>bar_line</summary>

| Model | Path Length | Planning Time/s |
|---|---|---|
| RRT | 980 | 0.2 |
| RRT* | 860 | 0.3 |
| QRRT* | 780 | 2.7 |
| PSO-QRRT* | 780 | 2.3 |
</details>

(b)

![](images/92ad149b0fdfda48df2291b57f54494926fbe77f6fc1948fe8359d5a3fd0565f.jpg)

<details>
<summary>bar_line</summary>

| Model | Path Length | Planning Time/s |
| :--- | :--- | :--- |
| RRT | 200 | 0.15 |
| RRT* | 140 | 0.2 |
| QRRT* | 100 | 0.8 |
| PSO-QRRT* | 95 | 0.65 |
</details>

(c)   
Figure 18. Results of Simulation1. (a) Map1; (b) Map2; (c) Map3. Figure 18. Results of Simulation1. (a) Map1; (b) Map2; (c) Map3.

However, as shown in Table 2, the maximum deflection angles of the paths plannedHowever, as shown in Table 2, the maximum deflection angles of the paths planned by by all four algorithms exceed the limit of 33.53°, rendering them infeasible for the HRM. all four algorithms exceed the limit of 33.53◦, rendering them infeasible for the HRM. There-Therefore, this paper introduces the previously mentioned Constraint module and com-fore, this paper introduces the previously mentioned Constraint module and compares the pares the performance of C-QRRT\* and CP-QRRT\* algorithms in Simperformance of C-QRRT\* and CP-QRRT\* algorithms in Simulation 2.W

The comparison of planning time and path length between the C-QRRT\* and CP-The comparison of planning time and path length between the C-QRRT\* and CP-QRRT\* algorithms is presented in Figure 19. After introducing the maximum deflection QRRT\* algorithms is presented in Figure 19. After introducing the maximum deflection angle constraint, the planning time of CP-QRRT\* is only 60.71% of that of C-QRRT\* inangle constraint, the planning time of CP-QRRT\* is only 60.71% of that of C-QRRT\* in Map1, 56.87% in Map2, and 53.05% in Map3, significantly reducing the overall planningMap1, 56.87% in Map2, and 53.05% in Map3, significantly reducing the overall planning time. The path lengths obtained by both algorithms are nearly identical, with no pathtime. The path lengths obtained by both algorithms are nearly identical, with no path reredundancy observed. Therefore, based on the simulation results and analysis above, it candundancy observed. Therefore, based on the simulation results and analysis above, it can be concluded that the CP-QRRT\* algorithm proposed in this paper not only meets the jointbe concluded that the CP-QRRT\* algorithm proposed in this paper not only meets the joint angle constraints but also achieves shorter planning times and path lengths.angle constraints but also achieves shorter planning times and path lengths.

![](images/8d83b2bb2ad314730c729c6f8fd702c957d71fadd7ab88842f44fdfd1de35bee.jpg)

<details>
<summary>bar</summary>

| Method    | Path Length | Planning Time |
| --------- | ----------- | ------------- |
| C-QRRT*   | 780         | 5.5           |
| CP-QRRT*  | 780         | 3.5           |
</details>

![](images/72b9fb9f350b7dc51b6a559ae31e2588c3a4a0075a6d52a481a568ad2eecbe6d.jpg)

<details>
<summary>bar_line</summary>

| Category | Path Length | Planning Time/s |
|---|---|---|
| C-QRRT* | 780 | 6.5 |
| CP-QRRT* | 770 | 4.0 |
</details>

(b)

![](images/e6690e3ab5f947c99f1dc68cf22ba3caa5cbcbd170e11e37de304659e1d05c5a.jpg)

<details>
<summary>bar</summary>

| Method   | Path Length | Planning Time's |
| -------- | ----------- | --------------- |
| C-QRRT*  | 100         | 2.0             |
| CP-QRRT* | 100         | 1.0             |
</details>

(c)   
Figure 19. Results of Simulation2. (a) Map1; (b) Map2; (c) Map3. Figure 19. Results of Simulation2. (a) Map1; (b) Map2; (c) Map3.

# 7. Conclusions 7. Conclusions

When HRMs operate in confined spaces, RRT-based algorithms often encounter chal-When HRMs operate in confined spaces, RRT-based algorithms often encounter challenges such as path redundancy, lengthy planning times, and difficulties in satisfying joint lenges such as path redundancy, lengthy planning times, and difficulties in satisfying joint angle constraints. This paper proposes two key improvements: integrating the PSO algo-angle constraints. This paper proposes two key improvements: integrating the PSO algorithm rithm to optimize the random sampling process of RRT-based algorithms and designing to optimize the random sampling process of RRT-based algorithms and designing a module (Constraint module) to limit the maximum deflection angle of the path. Through these enhancements, the Constraint-PSO-QRRT\* algorithm (CP-QRRT\*) is ultimately proposed.

The simulation analysis indicates that, through the integration of the PSO algorithm to optimize the random sampling process, the proposed CP-QRRT\* algorithm generates a more directional expansion tree, leading to shorter paths without redundancy. Moreover, due to the enhanced directionality of the expansion tree, the frequency of the Rewire procedure is reduced compared to QRRT\*, resulting in shorter planning times. Furthermore, the re-planning step introduced by the Constraint module makes the planning speed advantage of CP-QRRT\* over C-QRRT\* even more apparent.

Consequently, the CP-QRRT\* algorithm proposed in this paper is capable of planning paths that adhere to the joint angle constraints of the HRM, with reduced planning times and shorter path lengths, thereby demonstrating its potential for broader applications.

Additionally, in our future work, we intend to explore and investigate more stateof-the-art algorithms. By comprehensively analyzing the strengths and limitations of these algorithms, we aim to develop a novel path planning algorithm with enhanced performance metrics. This endeavor will involve a rigorous evaluation of state-of-the-art algorithms, with the objective of synthesizing their advantageous features while mitigating their respective shortcomings, ultimately contributing to the advancement of the field.

Author Contributions: Conceptualization, T.W.; methodology, T.W.; software, T.W.; validation, T.W.; formal analysis, T.W.; investigation, T.W. and R.Y.; resources, T.W. and L.X.; data curation, T.W. and R.Y.; writing—original draft preparation, T.W.; writing—review and editing, T.W. and G.M.; visualization, T.W. and L.X.; supervision, G.M.; project administration, L.X. and G.M.; funding acquisition, G.M. All authors have read and agreed to the published version of the manuscript.

Funding: This research was funded by Jiangsu Provincial Agricultural Science and Technology Independent Innovation Fund, grant number CX(24)1023.

Institutional Review Board Statement: Not applicable.

Informed Consent Statement: Not applicable.

Data Availability Statement: The original datasets of this study are outlined within the article. For further inquiries, please contact the corresponding author.

Conflicts of Interest: The authors declare no conflicts of interest.

# Abbreviations

The following abbreviations are used in this manuscript:

<table><tr><td>HRM</td><td>Hyper-redundant manipulator</td></tr><tr><td>FTL</td><td>Follow-The-Leader</td></tr><tr><td>RRT</td><td>Rapidly-exploring Random Tree</td></tr><tr><td>QRRT*</td><td>Quick-RRT*</td></tr><tr><td>P-QRRT*</td><td>PSO-Quick-RRT*</td></tr><tr><td>CP-QRRT*</td><td>Constraint-PSO-Quick-RRT*</td></tr></table>

# References

1. Buckingham, R.; Graham, A. Nuclear Snake-arm Robots. Ind. Robot Int. J. 2012, 39, 6–11. [CrossRef]   
2. Jing, Z.; Qiao, L.; Pan, H.; Yang, Y.; Chen, W. An Overview of the Configuration and Manipulation of Soft Robotics for On-Orbit Servicing. Sci. China Inf. Sci. 2017, 60, 050201. [CrossRef]   
3. Wang, M.; Palmer, D.; Dong, X.; Alatorre, D.; Axinte, D.; Norton, A. Design and Development of a Slender Dual-Structure Continuum Robot for In-Situ Aeroengine Repair. In Proceedings of the 2018 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS), Madrid, Spain, 1–5 October 2018; pp. 5648–5653.

4. Du, Y.; Zhang, S.; Zhang, Z.; Wang, H. Shape Deformation Analysis and Dynamic Modeling of a Switchable Rigid-Continuum Robot. Robotica 2024, 42, 3934–3956. [CrossRef]   
5. Trivedi, D.; Rahn, C.D.; Kier, W.M.; Walker, I.D. Soft Robotics: Biological Inspiration, State of the Art, and Future Research. Appl. Bionics Biomech. 2008, 5, 99–117. [CrossRef]   
6. Pistone, A.; Ludovico, D.; Dal Verme, L.D.M.C.; Leggieri, S.; Canali, C.; Caldwell, D.G. Modelling and Control of Manipulators for Inspection and Maintenance in Challenging Environments: A Literature Review. Annu. Rev. Control 2024, 57, 100949. [CrossRef]   
7. Mu, Z.; Zhang, L.; Yan, L.; Li, Z.; Dong, R.; Wang, C.; Ding, N. Hyper-Redundant Manipulators for Operations in Confined Space: Typical Applications, Key Technologies, and Grand Challenges. IEEE Trans. Aerosp. Electron. Syst. 2022, 58, 4928–4937. [CrossRef]   
8. Xie, H.; Wang, C.; Li, S.; Hu, L.; Yang, H. A Geometric Approach for Follow-the-Leader Motion of Serpentine Manipulator. Int. J. Adv. Robot. Syst. 2019, 16, 1729881419874638. [CrossRef]   
9. Meng, B.H.; Godage, I.S.; Kanj, I. RRT\*-Based Path Planning for Continuum Arms. IEEE Robot. Autom. Lett. 2022, 7, 6830–6837. [CrossRef] [PubMed]   
10. Choset, H.; Henning, W. A Follow-the-Leader Approach to Serpentine Robot Motion Planning. J. Aerosp. Eng. 1999, 12, 65–73. [CrossRef]   
11. Wei, H.; Zheng, Y.; Gu, G. RRT-Based Path Planning for Follow-the-Leader Motion of Hyper-Redundant Manipulators. In Proceedings of the 2021 IEEE/Rsj International Conference on Intelligent Robots and Systems (Iros), Prague, Czech Republic, 27 September–1 October 2021; IEEE: Piscataway, NJ, USA, 2021; pp. 3198–3204.   
12. Luo, M.; Tian, Y.; Li, E.; Chen, M.; Tan, M. A Local Obstacle Avoidance and Global Planning Method for the Follow-the-Leader Motion of Coiled Hyper-Redundant Manipulators. IEEE Trans. Ind. Inform. 2024, 20, 6591–6602. [CrossRef]   
13. Hart, P.E.; Nilsson, N.J.; Raphael, B. A Formal Basis for the Heuristic Determination of Minimum Cost Paths. IEEE Trans. Syst. Sci. Cybern. 1968, 4, 100–107. [CrossRef]   
14. Dijkstra, E.W. A Note on Two Problems in Connexion with Graphs. In Edsger Wybe Dijkstra; Apt, K.R., Hoare, T., Eds.; ACM: New York, NY, USA, 2022; pp. 287–290, ISBN 978-1-4503-9773-5.   
15. Khatib, O. Real-Time Obstacle Avoidance for Manipulators and Mobile Robots. Int. J. Robot. Res. 1986, 5, 90–98. [CrossRef]   
16. Su, H.; Liu, M.; Liu, H.; Huo, J.; Gou, S.; Su, Q. Path Planning of Hyper-redundant Manipulators for Narrow Spaces. IET Cyber-Syst. Robot. 2022, 4, 251–263. [CrossRef]   
17. Ding, J.; Zhou, Y.; Huang, X.; Song, K.; Lu, S.; Wang, L. An Improved RRT\* Algorithm for Robot Path Planning Based on Path Expansion Heuristic Sampling. J. Comput. Sci. 2023, 67, 101937. [CrossRef]   
18. Liu, L.; Wang, X.; Yang, X.; Liu, H.; Li, J.; Wang, P. Path Planning Techniques for Mobile Robots: Review and Prospect. Expert Syst. Appl. 2023, 227, 120254. [CrossRef]   
19. Kuffner, J.J.; LaValle, S.M. RRT-Connect: An Efficient Approach to Single-Query Path Planning. In Proceedings of the Proceedings 2000 ICRA. Millennium Conference. IEEE International Conference on Robotics and Automation. Symposia Proceedings (Cat. No. 00CH37065), San Francisco, CA, USA, 24–28 April 2000; IEEE: Piscataway, NJ, USA, 2000; Volume 2, pp. 995–1001.   
20. Urmson, C.; Simmons, R. Approaches for Heuristically Biasing RRT Growth. In Proceedings of the Proceedings 2003 IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS 2003) (Cat. No. 03CH37453), Las Vegas, NV, USA, 27–31 October 2003; IEEE: Piscataway, NJ, USA, 2003; Volume 2, pp. 1178–1183.   
21. Liu, B.; Feng, W.; Li, T.; Hu, C.; Zhang, J. A Variable-Step RRT\* Path Planning Algorithm for Quadrotors in below-Canopy. IEEE Access 2020, 8, 62980–62989. [CrossRef]   
22. Chao, N.; Liu, Y.K.; Xia, H.; Peng, M.J.; Ayodeji, A. DL-RRT\* Algorithm for Least Dose Path Re-Planning in Dynamic Radioactive Environments. Nucl. Eng. Technol. 2019, 51, 825–836. [CrossRef]   
23. Wang, J.; Li, B.; Meng, M.Q.-H. Kinematic Constrained Bi-Directional RRT with Efficient Branch Pruning for Robot Path Planning. Expert Syst. Appl. 2021, 170, 114541. [CrossRef]   
24. Ji, H.; Xie, H.; Wang, C.; Yang, H. E-RRT\*: Path Planning for Hyper-Redundant Manipulators. IEEE Robot. Autom. Lett. 2023, 8, 8128–8135. [CrossRef]   
25. Ganesan, S.; Ramalingam, B.; Mohan, R.E. A Hybrid Sampling-Based RRT\* Path Planning Algorithm for Autonomous Mobile Robot Navigation. Expert Syst. Appl. 2024, 258, 125206. [CrossRef]   
26. Kennedy, J.; Eberhart, R. Particle Swarm Optimization. In Proceedings of the Proceedings of ICNN’95—International Conference on Neural Networks, Perth, WA, Australia, 27 November–1 December; 1995; Volume 4, pp. 1942–1948.   
27. Jia, L.; Huang, Y.; Chen, T.; Guo, Y.; Yin, Y.; Chen, J. MDA + RRT: A General Approach for Resolving the Problem of Angle Constraint for Hyper-Redundant Manipulator. Expert Syst. Appl. 2022, 193, 116379. [CrossRef]   
28. Gugan, G.; Haque, A. Path Planning for Autonomous Drones: Challenges and Future Directions. Drones 2023, 7, 169. [CrossRef]   
29. Karaman, S.; Frazzoli, E. Sampling-Based Algorithms for Optimal Motion Planning. Int. J. Robot. Res. 2011, 30, 846–894. [CrossRef]

30. Jeong, I.-B.; Lee, S.-J.; Kim, J.-H. Quick-RRT\*: Triangular Inequality-Based Implementation of RRT\* with Improved Initial Solution and Convergence Rate. Expert Syst. Appl. 2019, 123, 82–90. [CrossRef]   
31. Loganathan, A.; Ahmad, N.S. A Systematic Review on Recent Advances in Autonomous Mobile Robot Navigation. Eng. Sci. Technol. Int. J. 2023, 40, 101343. [CrossRef]

Disclaimer/Publisher’s Note: The statements, opinions and data contained in all publications are solely those of the individual author(s) and contributor(s) and not of MDPI and/or the editor(s). MDPI and/or the editor(s) disclaim responsibility for any injury to people or property resulting from any ideas, methods, instructions or products referred to in the content.