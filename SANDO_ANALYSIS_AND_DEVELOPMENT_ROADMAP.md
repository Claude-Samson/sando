# SANDO 仓库分析与后续开发路线图

> **文档状态**：Initial Architecture Review / Development Roadmap  
> **审查仓库**：[Claude-Samson/sando](https://github.com/Claude-Samson/sando)  
> **上游仓库**：[mit-acl/sando](https://github.com/mit-acl/sando)  
> **审查基线**：`main @ 1a738df919f9abe60cee3c1afbecd72579da8f6f`  
> **论文**：[SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments, arXiv:2604.07599v3](https://arxiv.org/abs/2604.07599)  
> **目标方向**：从 UAV 动态未知环境安全规划，提取可复用的时空安全走廊与可达集约束机制，逐步适配 L4 自动驾驶及 49 t 牵引半挂卡车。

---

## 1. 执行摘要

### 1.1 项目本质

SANDO 不是一个通用的多智能体博弈规划器，也不是 Contingency Planning 或多模态交互决策框架。它的核心贡献是：

**用时间分层的安全走廊（Spatiotemporal Safe Flight Corridors, STSFC）表达动态障碍物的最坏情况可达区域，再通过带硬碰撞约束的 MIQP，为每段连续轨迹分配一个安全凸多面体。**

其主要技术链路为：

1. 感知与跟踪：从点云中检测动态障碍物，聚类并用 AEKF 估计位置、速度、加速度。
2. 全局引导：在体素地图上运行带动态障碍热力图代价的 A*，使路径尽量远离高风险区域。
3. 时空走廊：沿全局路径生成每个时间层、每个空间路径段对应的凸安全多面体。
4. 局部优化：通过 MIQP 选择每段轨迹所处的安全多面体，并约束整段多项式轨迹位于该多面体内。
5. 动态可行性：通过 MINVO 控制点约束速度、加速度和 jerk，并以 jerk 平滑性作为优化目标。
6. 递归重规划：新轨迹不可行时继续执行上一条有效轨迹；没有有效轨迹时进入悬停策略。

论文已被 README 标注为 IEEE Transactions on Robotics（T-RO）接收，并介绍了 MIT 的实机 UAV 验证。该成果值得作为安全走廊与连续时间碰撞约束的工程基线，但不能据此认为它已经解决了汽车多智能体交互决策。

### 1.2 对 L4 卡车规划的结论

<badge color="success">建议继续开发</badge>

**最值得迁移的是 STSFC / Reachability Corridor / Convex-hull Safety Certificate，而不是原版 UAV 轨迹优化器。**

对于牵引半挂卡车，建议将 SANDO 定位为一个可独立验证的安全约束与走廊生成层：

- 输入：道路拓扑、静态障碍、神经网络多模态预测、车辆状态与不确定性。
- 中间层：障碍物可达集、车辆扫掠包络、时空安全走廊、离散通行拓扑。
- 优化后端：优先对接现有 Dynamic MINCO / OT-MPC，而不是直接沿用 SANDO 的 3D 点质量三次多项式模型。
- 输出：经过独立安全校验的可行轨迹；若无可行轨迹，则输出受控减速、停车或 MRM 请求。

**建议开发方向命名为 SANDO-Road（或 SANDO-Truck），保持原始 SANDO 算法作为可复现基线，不直接改写其核心算法定义。**

### 1.3 当前最重要的四个判断

| 维度 | 结论 |
|---|---|
| 时空安全走廊 | 高价值，值得迁移 |
| 动态障碍预测 | 有 EKF 与轨迹拟合，但不是多模态意图预测 |
| 连续时间安全 | 在论文假设成立、走廊构造正确的条件下有理论保证 |
| 半挂卡车适配 | 不能直接使用，必须补充车辆动力学、铰接关系和整车扫掠包络 |

---

## 2. 仓库基线与工程结构

### 2.1 仓库状态

- Fork：`Claude-Samson/sando`
- Upstream：`mit-acl/sando`
- 默认分支：`main`
- 当前基线 SHA：`1a738df919f9abe60cee3c1afbecd72579da8f6f`
- 本次审查时 Fork 与上游 main 指向相同提交，未发现 Fork 特有的算法差异。
- 本次为源码静态审查，没有在当前环境执行 ROS 2 / Gurobi 编译、仿真或性能复现；本文不把论文中的实验结果冒充为本仓库本轮实测结果。

### 2.2 核心源码索引

| 模块 | 主要文件 | 作用 |
|---|---|---|
| 主规划器 | [sando.cpp](https://github.com/Claude-Samson/sando/blob/main/src/sando/sando.cpp) | 重规划流程、全局路径、障碍物轨迹管理、地图更新 |
| ROS 2 节点 | [sando_node.cpp](https://github.com/Claude-Samson/sando/blob/main/src/sando/sando_node.cpp) | 状态、地图、动态轨迹输入与规划输出 |
| 障碍物跟踪 | [obstacle_tracker_node.cpp](https://github.com/Claude-Samson/sando/blob/main/src/sando/obstacle_tracker_node.cpp) | 点云聚类、AEKF、动态障碍预测 |
| 优化器接口 | [gurobi_solver.hpp](https://github.com/Claude-Samson/sando/blob/main/include/sando/gurobi_solver.hpp) | Gurobi 模型与轨迹优化接口 |
| 优化器实现 | [gurobi_solver.cpp](https://github.com/Claude-Samson/sando/blob/main/src/sando/gurobi_solver.cpp) | MIQP、MINVO 控制点、变量消元、动态约束 |
| 状态与轨迹类型 | [sando_type.hpp](https://github.com/Claude-Samson/sando/blob/main/include/sando/sando_type.hpp) | RobotState、PieceWisePol、DynTraj、参数和基变换 |
| 全局规划管理 | [hgp_manager.cpp](https://github.com/Claude-Samson/sando/blob/main/src/hgp/hgp_manager.cpp) | 地图管理、动态障碍膨胀、凸分解 |
| A* / JPS | [graph_search.cpp](https://github.com/Claude-Samson/sando/blob/main/src/hgp/graph_search.cpp) | 体素图搜索 |
| 热力图与地图 | [map_util.hpp](https://github.com/Claude-Samson/sando/blob/main/include/hgp/map_util.hpp) | 动态/静态热力图、体素占据 |
| 参数配置 | [sando.yaml](https://github.com/Claude-Samson/sando/blob/main/config/sando.yaml) | 仿真参数 |
| 硬件配置 | [sando_hw_quadrotor.yaml](https://github.com/Claude-Samson/sando/blob/main/config/sando_hw_quadrotor.yaml) | UAV 硬件参数 |
| 构建入口 | [CMakeLists.txt](https://github.com/Claude-Samson/sando/blob/main/CMakeLists.txt) | ROS 2 与 Gurobi 构建 |
| 基准脚本 | [run_benchmark_suite.py](https://github.com/Claude-Samson/sando/blob/main/benchmarking/run_benchmark_suite.py) | 批量仿真评测 |
| 走廊测试节点 | [temporal_layered_corridor_test_node.cpp](https://github.com/Claude-Samson/sando/blob/main/src/sando/temporal_layered_corridor_test_node.cpp) | 时序分层走廊测试 |

### 2.3 依赖与工程约束

仓库面向 Ubuntu 22.04 / ROS 2 Humble，依赖 Eigen、PCL、DecompUtil、ROS 2、OpenMP、Gazebo 等组件。CMake 将 Gurobi 设为必需依赖，MIQP 运行需要有效许可证；README 也说明 Docker 环境使用 Gurobi WLS Academic License。

工程上有两个需要提前处理的问题：

1. **求解器与规划算法耦合较深**：Gurobi 是当前硬依赖，不适合直接把整个规划器作为轻量车端库接入。
2. **自动化回归基础仍需加强**：仓库有 benchmark 脚本和 temporal corridor 测试节点，但当前结构中没有看到完整的独立单元测试目录，也没有发现 GitHub Actions workflow。后续应把安全几何、可达集和优化约束转成可自动执行的测试。

---

## 3. 核心规划算法拆解

### 3.1 总体数据流

```
Point Cloud / Occupancy Map
          |
          +----------------------+
          |                      |
          v                      v
 Dynamic Obstacle Tracker   Static / Unknown Map
          |                      |
          v                      |
 AEKF + Motion Prediction        |
          |                      |
          +----------+-----------+
                     |
                     v
          Dynamic / Static Heat Map
                     |
                     v
             HGP Global A*
                     |
                     v
               Global Path
                     |
                     v
       Time-Layered Safe Corridors
                     |
                     v
           Gurobi MIQP Optimizer
                     |
          +----------+-----------+
          |                      |
          v                      v
   MINVO Dynamic Bounds    Hard Corridor Bounds
          |                      |
          +----------+-----------+
                     |
                     v
             Safe Local Trajectory
                     |
                     v
               Receding Horizon
```

### 3.2 动态障碍跟踪：AEKF，而不是交互意图推断

当前跟踪器的状态为：

[
mathbf{x}=[x,y,z,v_x,v_y,v_z,a_x,a_y,a_z]^	op
]

主要步骤：

1. 从点云提取动态占据区域。
2. 使用 Euclidean Clustering 得到障碍物簇。
3. 计算质心和 AABB 尺寸。
4. 使用最近邻距离阈值将新簇关联到已有 EKF Track。
5. 用 AEKF 更新位置、速度、加速度以及过程/观测噪声。
6. 根据状态外推未来位置，再拟合多项式轨迹并发布 DynTraj。

这是一种单轨迹状态估计和外推机制。它没有显式建模：

- 左转、直行、右转、让行、抢行等多种意图假设；
- 每种行为的概率分布及校准误差；
- 多个交通参与者之间的联合交互模式；
- 其他车辆对自车动作的条件响应；
- 基于博弈或反事实推演的多策略决策。

因此，**SANDO 的预测输入不能等价于自动驾驶中的多模态交互预测模块**。

### 3.3 动态热力图：预测轨迹用于全局路径引导

在当前实现中，动态热力图结合两部分信息：

- 从障碍物当前 AABB 和最大速度上界构造的可达区域代价；
- 根据预测轨迹采样得到的未来轨迹管道代价。

热力图通过时间采样、距离衰减和最大值聚合，生成一个用于全局 A* 的软代价层。默认配置采用 `astar_heat`。

需要注意：

- 热力图是全局搜索的软代价，不是最终的硬安全约束。
- 当前 A* 搜索状态主要是空间体素坐标，并非显式的 time-expanded multi-agent state。
- 动态预测轨迹有助于全局路径绕开风险区域，但不能仅凭热力图证明最终轨迹在连续时间内安全。

### 3.4 STSFC：SANDO 最值得迁移的核心

设：

- (N)：局部轨迹段数量；
- (P)：全局路径分段数量；
- (K)：动态障碍物数量。

SANDO 构造二维索引的走廊集合：

[
mathcal{C}[n][p],quad n=0,ldots,N-1,quad p=0,ldots,P-1
]

其中：

- (n) 是轨迹时间层；
- (p) 是全局路径上的空间分段；
- 每个 (mathcal{C}[n][p]) 是一个凸多面体，形式为 (A_{np}xleq b_{np})。

对于动态障碍物，论文的核心思想是按时间层计算最坏情况可达集，而不是用整个规划时域的最大膨胀量一次性膨胀：

[
hat{mathcal O}_{k}^{n}
=
hat{mathcal O}_{k}(t_0)
oplus
mathcal R_n
oplus
mathcal E
oplus
mathcal D
]

其中：

- (mathcal R_n)：障碍物在第 (n) 个时间层内的可达位移集合；
- (mathcal E)：定位/跟踪误差缓冲；
- (mathcal D)：自车物理外形；
- (oplus)：Minkowski Sum。

在当前源码的主要路径中，动态障碍物膨胀通过当前质心、障碍物 AABB、最大速度上界和位置误差上界完成。也就是说，**局部硬安全走廊采用有界可达集，而不是直接依赖神经网络预测轨迹的均值**。这正是其安全架构最值得借鉴的地方。

同时，未知空间边界也可以按障碍物最大速度和时间层进行膨胀，以覆盖尚未被跟踪的障碍物。

### 3.5 MIQP：轨迹段与安全走廊的离散分配

优化器为每个轨迹段 (n) 和候选走廊 (p) 建立二进制变量：

[
b_{np}in{0,1}
]

并要求每个轨迹段至少选择一个可行走廊：

[
sum_p b_{np}geq 1
]

当 (b_{np}=1) 时，该轨迹段的所有 MINVO 位置控制点必须满足对应走廊的半空间约束。

由于三次曲线位于其控制点的凸包内，如果所有控制点都处于同一个凸安全多面体内，则整段连续轨迹也处于该多面体内。这是 SANDO 获得连续时间走廊约束的关键。

轨迹优化同时包含：

- 初始位置、速度、加速度约束；
- 终端位置、速度、加速度约束；
- 相邻轨迹段的位置、速度、加速度连续性约束；
- 速度、加速度、jerk 的 MINVO 控制点约束；
- 地图边界约束；
- 安全走廊的 MIQP 指示约束。

当前主要目标是最小化 jerk 平滑项：

[
J_{mathrm{smooth}}proptosum_n|mathbf j_n|_2^2
]

它不是一个完整的道路驾驶效用函数，不包含充分的车道中心、行驶效率、交互礼让、动态安全距离等汽车规划目标。

### 3.6 变量消元与时间分配

优化器对三次多项式的部分系数进行符号消元，在固定初末状态和连续性关系后，只保留较少的自由变量。源码提供 N=4、5、6 等情况的专门消元实现。

时间分配采用统一的每段时长，并通过动态因子调整：

[
dt=fcdotmax(dt_0,2dc)
]

当前实现会对多个时间因子尝试求解，并可并行执行。其目标是尽快找到可行解，而不是对所有时间因子求出一个全局最优解。

对卡车场景而言，统一时间缩放是一个可复用的初始方案，但后续需要支持按道路曲率、速度约束、铰接状态和交互风险进行非均匀时间分配。

---

## 4. 安全保证的边界与源码审查发现

### 4.1 论文中的安全保证依赖明确假设

论文的连续时间安全结论依赖以下条件：

1. 动态障碍物速度不超过已知上界。
2. 障碍物位置估计误差被已知缓冲量覆盖。
3. 障碍物实际尺寸不超过输入 AABB 的尺寸上界。
4. 自车能够跟踪规划轨迹，或者跟踪误差已被安全缓冲覆盖。
5. 未跟踪动态障碍物满足其处于当前未知空间的假设（启用未知空间膨胀时）。

因此，论文保证的是**当前规划时域内，在这些假设和走廊构造条件成立时的连续时间安全**，而不是任意未来时刻的无条件安全。

论文也明确讨论了递归可行性：新一轮重规划未必总能找到可行解；当前轨迹末端的停车位置也可能在当前规划时域之后被动态障碍物占据。因此，SANDO 并没有给出任意长时间的递归安全保证。

### 4.2 本轮源码中需要优先核实的差异

以下项目应在正式迁移前形成单独的代码—论文一致性审查，不应直接假定论文描述与当前代码完全相同。

| 优先级 | 发现 | 影响与建议 |
|---|---|---|
| P0 | 论文 §VII-D 描述常速度预测；当前 `obstacle_tracker_node.cpp` 使用 AEKF 估计的速度和加速度进行常加速度外推，并对速度/加速度分量做限幅，再拟合多项式 | 明确论文版本与当前仓库版本的差异，冻结实际预测模型和适用条件 |
| P0 | 论文说明动态障碍可达集采用 per-axis 速度上界；当前 `HGPManager::obstacle_to_vec` 主要使用标量 `obst_max_vel` 构造膨胀半径 | 核对理论证明、参数定义和实现是否一致；后续应支持方向相关的速度上界 |
| P0 | 论文硬件实验说明使用 0.3 m 位置误差缓冲；当前检查的 `config/sando_hw_quadrotor.yaml` 中 `obst_position_error` 为 0.0 | 必须核实真实部署配置。误差缓冲为零不能自动继承论文硬件实验的安全条件 |
| P1 | DynTraj 携带 `ekf_cov_p`、`ekf_cov_q`、`poly_cov`，节点也会读取这些字段；当前局部走廊膨胀主要使用位置、AABB、最大速度和固定误差上界 | 协方差目前不能被视为已进入硬安全约束；需要明确是转成经过校准的误差界，还是只用于风险排序 |
| P1 | 其他 agent 的 `communication_delay` 会被计算并存储，但在已检查的主规划和地图走廊路径中没有看到它参与动态障碍硬安全膨胀 | 多车轨迹共享不能自动等价于通信延迟鲁棒性；需要显式加入延迟补偿 |
| P1 | 当前局部优化目标以 jerk 平滑为主，动态障碍风险主要通过走廊可行性体现 | 迁移到道路规划后，需要补充道路规则、车道保持、进度、动态安全距离和舒适性目标 |
| P1 | 默认仿真参数、硬件参数面向 UAV；`drone_bbox`、`drone_radius` 和 3D 走廊不能直接表示牵引半挂的姿态相关扫掠包络 | 不允许仅替换车辆尺寸参数就宣称完成卡车适配 |
| P2 | CMake 将 Gurobi 设为必需依赖，测试节点和 benchmark 尚未形成统一的 CI 安全回归门禁 | 抽象求解器接口，补充 CTest/gtest 与固定场景回归 |

### 4.3 对“交互规划”的准确定位

SANDO 可以把其他车辆发布的轨迹作为动态障碍物输入，也可以根据障碍物未来运动调整热力图和安全走廊。但它并没有显式求解：

- 多车联合博弈；
- 其他车辆对自车不同动作的条件响应；
- 多模态意图分支；
- 自车多策略 contingency tree；
- 基于反事实的交互策略选择。

因此，SANDO 更准确的定位是：

**Prediction-informed, reachability-constrained safety planning，而不是 game-theoretic interactive planning。**

在后续卡车系统中，应由预测与交互决策模块提供候选行为和多模态假设；SANDO-Road 负责把这些假设转化为可验证的时空占据约束和安全走廊。

---

## 5. 面向 49 t 牵引半挂卡车的适配设计

### 5.1 目标车辆与运行域

本路线以当前规划目标作为设计输入：

- 牵引车约 7.5 m；
- 半挂车约 13 m；
- 整车总长约 20.5 m；
- 单节铰接，不按多节挂车处理；
- 目标速度区间 60–80 km/h；
- 主要场景：城市道路、路口转弯、连续弯道、并线和动态交通参与者交互。

49 t 质量不直接改变几何包络，但会显著影响制动、轮胎附着、横向稳定性、载荷转移和动力学可行域。不能把 UAV 的 (v_{max},a_{max},j_{max}) 参数直接搬到卡车配置。

### 5.2 车辆状态与动力学

建议使用牵引车—单挂车模型，而不是单一质点或普通单车模型。

最低限度的状态包括：

[
mathbf x=
[x,y,psi,v,delta,psi_t]^	op
]

其中：

- (x,y,psi)：牵引车参考点位置和航向；
- (v)：纵向速度；
- (delta)：前轮转角；
- (psi_t)：挂车航向；
- (eta=psi-psi_t)：铰接角。

控制输入可采用纵向加速度 (a) 和转向角速度 (dotdelta)。具体参考点、牵引点偏移、挂车轴位置和符号约定必须以车辆实际几何为准，不能直接套用简化公式。

需要纳入的约束至少包括：

1. 牵引车转向角、转向角速度和转向角加速度。
2. 纵向加速度、制动能力和 jerk。
3. 横向加速度 (a_y=v^2kappa)。
4. 横摆角速度与曲率约束。
5. 轮胎附着约束，例如纵横向合成加速度边界。
6. 铰接角及铰接角速度约束。
7. 挂车 off-tracking 和内轮差。
8. 牵引车与挂车各自的碰撞包络。
9. 必要时增加横向载荷转移、侧翻风险和制动热衰退相关边界。

**关键原则：不要假设原版三次 3D 位置多项式在牵引半挂上仍然满足微分平坦性。** 应采用显式动力学约束的 Dynamic MINCO、直接配点或其他动态可行轨迹参数化方式。

### 5.3 整车扫掠包络

原版 SANDO 通过车辆尺寸膨胀或半径膨胀，将障碍物转化为配置空间障碍物。对半挂车，固定轴对齐 AABB 不足以覆盖所有姿态。

建议将整车分为两个有姿态的刚体包络：

- Tractor footprint：牵引车有向矩形或凸多边形；
- Trailer footprint：挂车有向矩形或凸多边形。

沿候选轨迹生成整车扫掠区域：

[
mathcal V(t)=
mathcal V_{mathrm{tractor}}(t)
cup
mathcal V_{mathrm{trailer}}(t)
]

安全约束要求：

[
mathcal V(t)capmathcal O_k(t)=emptyset
]

静态道路边界、路沿、隔离带和障碍物也必须对整车扫掠包络成立，而不仅仅对牵引车参考点成立。

建议先实现保守的多边形外包络和离散姿态验证，再逐步引入支持函数、凸分解或姿态相关的配置空间约束。

### 5.4 多模态预测与可达集安全兜底

建议定义统一的 ActorPredictionSet 输入契约，每个障碍物至少包含：

- track_id、类别和外形尺寸；
- 状态时间戳、当前位姿与速度；
- 多模态轨迹及其概率；
- 每个模式的协方差或误差界；
- 预测有效时域；
- 轨迹来源、置信度和 track age；
- 可用于安全兜底的速度/加速度上界。

对于第 (k) 个障碍物、第 (m) 个行为模式和时间层 (n)，构造：

[
mathcal T_{k,m,n}
=
	ext{PredictedTube}_{k,m,n}
oplus
	ext{Uncertainty}_{k,m,n}
oplus
	ext{Shape}_{k}
]

硬安全约束不能仅依赖模式概率。建议采用以下分工：

- **硬安全层**：对所有可信模式的占据集合取并集，或使用经过验证的保守 reachable set；预测缺失、超时或异常时退回动力学可达集。
- **软决策层**：使用模式概率、交互优先级和场景语义计算风险代价，选择效率更高、冲突更少的候选走廊。
- **Contingency 层**：针对让行、保持、先行、停车等有限自车响应策略分别生成安全候选；任何被选策略都必须通过对应模式集合下的硬安全校验。

这样可以利用神经网络预测提升效率，同时避免把神经网络预测均值直接当作安全边界。

### 5.5 SANDO-Road 的目标架构

```
HD Map / Road Graph / Static Obstacles
                    |
                    v
       Multi-Modal Actor Prediction
                    |
          +---------+---------+
          |                   |
          v                   v
   Behavior Hypotheses   Robust Reachability
          |                   |
          +---------+---------+
                    |
                    v
       Tractor-Trailer Geometry
                    |
                    v
      Time-Layered Road Corridors
                    |
          +---------+---------+
          |                   |
          v                   v
  Topology / C-RFS       Safety Constraints
  Candidate Branches     and Swept Envelopes
          |                   |
          +---------+---------+
                    |
                    v
        Dynamic MINCO / OT-MPC
                    |
                    v
       Independent Safety Validator
                    |
          +---------+---------+
          |                   |
          v                   v
      Safe Trajectory      MRM / Stop
```

模块边界建议如下：

| 模块 | 职责 | 复用或新增 |
|---|---|---|
| Scene Adapter | 将 HD Map、障碍物和自车状态转换成统一场景 | 新增 |
| Prediction Adapter | 接入神经网络多模态预测与置信度 | 新增 |
| Reachability Engine | 生成模式管道、最坏情况可达集和延迟补偿 | 基于 SANDO 改造 |
| Road Corridor Builder | 生成道路约束下的时间分层凸走廊 | 基于 STSFC 改造 |
| Truck Geometry | 牵引车、挂车姿态和扫掠包络 | 新增 |
| Topology Selector | 离散 C-RFS / 通行策略候选 | 对接现有规划模块 |
| Trajectory Backend | 动态可行轨迹优化 | 对接 Dynamic MINCO / OT-MPC |
| Safety Validator | 独立检查整车包络、动态约束和时域安全 | 新增 |

---

## 6. 后续开发路线

### Phase 0 — 基线复现与代码—论文一致性审查

**目标：先把原版 SANDO 变成可信、可重复的算法基线。**

工作项：

- 固定上游提交 SHA 和当前 Fork 基线。
- 按 README 在 Ubuntu 22.04 / ROS 2 Humble / Gurobi 环境完成编译。
- 复现 interactive、static、dynamic、unknown_dynamic 场景。
- 复现局部轨迹 benchmark 和 temporal-layered corridor 测试。
- 对第 4.2 节列出的预测模型、速度上界、位置误差缓冲和协方差使用情况形成差异报告。
- 固定关键场景、参数和随机种子。

准入条件：

- 原始 benchmark 可以重复运行；
- 关键指标与论文/README 结果差异有解释；
- 代码和论文中安全假设的对应关系明确；
- 所有安全参数均有单位、来源和有效范围。

### Phase 1 — 安全走廊核心解耦

**目标：把 SANDO 的可复用算法从 ROS 2 节点和 Gurobi 模型中分离。**

工作项：

- 定义独立的 ObstacleSet、ReachabilitySet、TimeLayeredCorridor 数据结构。
- 将时空走廊生成、障碍物膨胀和走廊校验抽成纯 C++ 核心库。
- 将求解器封装为接口，Gurobi 先作为 reference backend。
- 对空多面体、走廊不相交、时间层错配、NaN、过期预测和边界条件增加测试。
- 为每次规划记录输入快照、走廊版本、参数版本、求解状态和失败原因。

准入条件：

- 不依赖 ROS 2 消息即可运行核心几何测试；
- 同一输入产生确定性一致的走廊；
- 走廊安全校验有独立测试；
- 原始 SANDO benchmark 不回退。

### Phase 2 — 2D 道路时空走廊

**目标：先完成道路几何和静态安全，不急于接入复杂交互预测。**

工作项：

- 将 3D voxel map 替换为道路平面、车道边界、路沿、隔离带和静态障碍物。
- 使用 HD Map / Lane Graph 生成局部道路走廊。
- 将全局路径分段映射为道路拓扑候选。
- 将 SANDO 的 (mathcal C[n][p]) 迁移为 2D road corridor time layers。
- 支持道路边界、障碍物和整车参考点的统一坐标系。

准入条件：

- 路口、弯道、窄路和并线场景中无静态几何穿越；
- 走廊对整车外形成立，而非仅对参考点成立；
- 连续时间走廊验证与独立采样验证一致。

### Phase 3 — 牵引半挂整车包络与动力学

**目标：完成单节铰接半挂模型。**

工作项：

- 实现牵引车与挂车的状态传播。
- 实现牵引点偏移和挂车轴位置几何。
- 实现姿态相关的 tractor / trailer footprint。
- 实现连续弯道和路口转弯的扫掠包络。
- 加入铰接角、内轮差、转向、制动、横向加速度和 jerk 约束。
- 形成 49 t、7.5 m 牵引车、13 m 挂车的参数配置。

准入条件：

- 车辆运动学与独立仿真/几何计算对表；
- 挂车内轮差和外摆误差有专项测试；
- 60–80 km/h 的曲率、制动和转向边界可验证；
- 所有动态约束均有明确单位和车辆参数来源。

### Phase 4 — 多模态预测与 Reachability Corridor

**目标：把神经网络预测变成安全约束的输入，而不是直接替代安全模型。**

工作项：

- 定义 ActorPredictionSet 输入契约。
- 解析每个障碍物的多模态轨迹、概率、时间戳和不确定性。
- 对预测模式构造 occupancy tube。
- 对模式缺失、低置信度、延迟、遮挡和 track 丢失构造保守 reachable set。
- 把定位误差、预测误差、通信延迟和执行跟踪误差分开建模。
- 支持 mode-wise corridor 与 robust union corridor 两种模式。

准入条件：

- 预测时间戳和规划时间轴严格对齐；
- 预测失效时自动退化到可达集兜底；
- 硬安全约束不依赖未经校准的模式概率；
- 预测协方差只有在经过校准或转化为可验证误差界后才进入硬安全层。

### Phase 5 — Dynamic MINCO / OT-MPC 与有限 Contingency

**目标：形成适合卡车的动态可行局部规划。**

工作项：

- 将 SANDO 走廊作为 Dynamic MINCO / OT-MPC 的硬约束输入。
- 对离散通行拓扑生成有限候选：保持、减速让行、停车等待、先行通过、可行绕行。
- 对每个候选检查所有可信障碍物模式或其保守可达集。
- 使用软风险和效率代价选择候选，但不能通过降低安全约束权重绕过硬约束。
- 将走廊分配和连续轨迹优化分开，避免把大量离散模式、走廊和控制变量全部塞进一个过大的 MIQP。
- 无候选可行时，触发受控减速、停车或 MRM。

准入条件：

- 所有输出轨迹通过整车扫掠包络校验；
- 车辆动力学约束全时域满足；
- 对模式切换、预测跳变和障碍物突然出现有明确 fallback；
- 规划失败不会导致继续执行已经失效的轨迹。

### Phase 6 — Closed-Loop 与真实数据验证

**目标：将离线安全几何扩展为闭环交互验证。**

建议优先复用现有验证资产：

- HR 实车回放和黄金数据集；
- nuPlan 场景与闭环仿真；
- Drive-in-Corridors；
- Corridor-RFS；
- DA-ACS 的 issue scoring 与安全指标；
- 现有 OT-MPC / Dynamic MINCO 测试场景。

专项场景至少覆盖：

1. 十字路口直行、左转、右转和无保护转弯。
2. 前车急减速、cut-in、cut-out。
3. 多车汇入、交叉和抢行。
4. 行人/非机动车横穿。
5. 遮挡、晚检测、轨迹丢失和定位偏差。
6. 连续弯道、窄路会车和挂车内轮差。
7. 60–80 km/h 下的制动、避让和停车。
8. 预测多模态分歧、模式切换和通信延迟。

核心指标：

| 类别 | 指标 |
|---|---|
| 安全 | 碰撞率、最小整车包络间距、走廊侵入、障碍物可达集覆盖率 |
| 动态风险 | TTC、动态安全距离、最小制动裕度 |
| 车辆可行性 | 纵横向加速度、jerk、曲率、转向速率、铰接角、挂车 off-tracking |
| 交互质量 | 让行/先行合理性、死锁率、无谓停车率、场景完成率 |
| 规划效率 | 成功率、进度、路径长度、规划耗时 P50/P95/P99 |
| 鲁棒性 | 延迟、噪声、漏检、误检、模式切换和分布外场景下的安全退化 |

### Phase 7 — 车端部署与安全门禁

**目标：满足车端实时性、可观测性和故障安全要求。**

工作项：

- 建立独立的安全检查进程或组件。
- 记录规划输入、预测版本、走廊、求解状态和安全校验结果。
- 明确超时、无解、输入异常、预测过期和求解器异常时的动作。
- 建立 P95/P99 计算预算和最坏情况分析。
- 将安全门禁接入现有 GaeaRT / safety_manager。
- 通过回放、仿真、SIL、HIL 和影子模式逐级准入。

准入条件：

- 在目标硬件上完成延迟统计和最坏情况测试；
- 所有故障路径都有确定的安全动作；
- 影子模式验证通过后才能进入受控实车试验；
- 不以平均求解时间代替最坏情况安全分析。

---

## 7. 开发优先级与建议 PR 切分

| 顺序 | PR / Milestone | 主要内容 | 优先级 |
|---|---|---|---|
| 0 | Baseline Audit | 论文—代码差异、环境复现、参数冻结 | P0 |
| 1 | Core Extraction | Reachability、STSFC、几何校验解耦 | P0 |
| 2 | Road Corridor 2D | HD Map / Lane Graph / 2D 时空走廊 | P0 |
| 3 | Truck Geometry | 牵引车 + 单挂车扫掠包络 | P0 |
| 4 | Prediction Adapter | 多模态轨迹、协方差、时间戳和 fallback | P1 |
| 5 | Dynamic Feasibility | Dynamic MINCO / OT-MPC 接口 | P1 |
| 6 | Contingency Layer | 有限响应策略与模式条件安全校验 | P1 |
| 7 | Closed-Loop Benchmark | HR / nuPlan / Corridor-RFS / DA-ACS | P1 |
| 8 | Runtime & HIL | 车端延迟、故障注入、影子模式 | P2 |

### 第一轮不建议做的事情

- 不要直接将原版 3D cubic trajectory optimizer 改成卡车规划器。
- 不要仅把 `drone_bbox` 替换为卡车尺寸。
- 不要使用单一标量最大速度膨胀覆盖所有道路参与者；应支持方向相关、类别相关和模式相关的可达集。
- 不要把 EKF 或神经网络协方差直接当作确定性安全边界。
- 不要把多模态预测概率直接作为硬安全约束。
- 不要在第一阶段就开发完整多车博弈求解器。
- 不要在未重新推导安全假设的情况下沿用 SANDO 的理论保证表述。
- 不要以神经网络代理模型替代车辆动力学、碰撞几何或硬安全校验。

---

## 8. 关键技术决策

### 8.1 SANDO 与现有规划模块的关系

建议采用“安全约束层 + 动态轨迹后端”的分层架构：

- SANDO-Road：负责动态障碍物 reachable set、整车包络和时空安全走廊。
- C-RFS / Topology：负责道路通行拓扑和离散候选。
- Dynamic MINCO：负责动态可行轨迹参数化和连续优化。
- OT-MPC / safety_manager：负责短时域安全后处理、约束检查和故障兜底。
- Neural Predictor：负责多模态行为预测，不直接负责安全证明。

不建议把 SANDO 的 MIQP、Dynamic MINCO 和 OT-MPC 无边界地叠加。每个模块必须有清晰的输入输出契约、优化目标和安全责任。

### 8.2 Gurobi 的处理

第一阶段保留 Gurobi，确保复现原论文算法。后续将以下逻辑从 Gurobi 模型中拆开：

- 多面体生成；
- 走廊几何；
- 轨迹段—走廊分配；
- 连续轨迹优化；
- 安全校验。

当离散候选规模较小时，可以先做显式候选枚举或小规模 MIQP；若保留 Gurobi，必须单独核查车端许可证、部署方式、求解超时和最坏情况预算。

### 8.3 安全保证的迁移原则

SANDO 的理论保证不能原封不动地迁移到半挂卡车。新系统至少需要重新建立：

1. 障碍物可达集对真实障碍运动的包含关系；
2. 牵引车与挂车扫掠包络对真实车体的包含关系；
3. 定位、预测、通信和控制跟踪误差的统一边界；
4. 轨迹全时域位于安全走廊内的证明；
5. 车辆动力学和轮胎约束的可行性证明；
6. 重规划失败时的安全 fallback。

在完成这些工作之前，准确表述应是“基于 SANDO 思想的安全约束规划原型”，而不是“继承了 SANDO 的连续时间安全保证”。

---

## 9. 验收清单

### 算法与数学

- [ ] 时间层与轨迹段的时间定义严格一致。
- [ ] 动态障碍物 reachable set 覆盖真实运动。
- [ ] 预测不确定性与确定性误差界没有混用。
- [ ] 牵引车和挂车扫掠包络均被约束。
- [ ] 轨迹段连续性、动力学和控制边界通过独立验证。
- [ ] 安全证明中的每个假设都有对应参数和监控项。

### 软件与工程

- [ ] 核心几何库不依赖 ROS 2 消息。
- [ ] 求解器接口与安全校验模块解耦。
- [ ] 输入过期、NaN、空预测、无走廊和超时均有测试。
- [ ] 有确定性单元测试和场景级回归。
- [ ] 原始 SANDO benchmark 没有回退。
- [ ] 车端 P95/P99 延迟满足冻结的预算。

### 验证与安全

- [ ] HR / nuPlan / 闭环场景覆盖核心交互类型。
- [ ] 高速弯道、路口转弯和挂车 off-tracking 专项通过。
- [ ] 多模态预测退化时仍有可达集兜底。
- [ ] 规划无解时进入明确的减速/停车/MRM 路径。
- [ ] 安全门禁结果可回放、可审计、可复现。

---

## 10. 参考资料

1. [SANDO arXiv:2604.07599](https://arxiv.org/abs/2604.07599) — 论文与安全分析。
2. [MIT ACL SANDO Repository](https://github.com/mit-acl/sando) — 上游原始实现。
3. [Claude-Samson/sando](https://github.com/Claude-Samson/sando) — 本 Fork。
4. [SANDO README](https://github.com/Claude-Samson/sando/blob/main/README.md) — 安装、运行和 benchmark 入口。
5. [Gurobi Documentation](https://docs.gurobi.com/) — MIQP 求解器及部署约束。

---

## 最终建议

**把 SANDO 的时空安全走廊和可达集膨胀作为本项目的主迁移对象；把原版 UAV 轨迹优化器保留为对照基线。**

对半挂卡车真正有价值的升级，不是把 UAV 的三次多项式轨迹换成更大的车体尺寸，而是建立：

**多模态预测 → 鲁棒可达集 → 牵引半挂扫掠包络 → 时空道路走廊 → Dynamic MINCO / OT-MPC → 独立安全验证。**

先完成 Phase 0–3，证明道路几何、整车包络和时空走廊正确；再接入多模态预测和交互策略。这样既能保留 SANDO 最有价值的连续时间安全思想，也能避免将 UAV 的运动学和安全假设直接移植到 49 t 半挂卡车。
