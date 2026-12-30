# Phase 0：SANDO 代码—论文一致性审查与安全假设审计报告

> **基线仓库**：`Claude-Samson/sando`（上游 `mit-acl/sando`）  
> **上游基线 SHA**：`1a738df919f9abe60cee3c1afbecd72579da8f6f`（`main`）  
> **对应论文**：*SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments*（arXiv:2604.07599v3）  
> **审查方式**：全链路源码静态深度审计 + 关键 P0 行号交叉复核（原版 `include/`、`src/`、`config/`、`CMakeLists.txt` 零改动）  
> **环境状态**：当前宿主机为 Ubuntu 24.04.4 LTS（`g++ 13.3.0 / cmake 3.28.3 / Eigen 3.4.0`），无原生 ROS 2 Humble、无 Gurobi 安装与 WLS License；本报告冻结静态审查与参数基线，仿真/Gurobi 运行复现列为外部条件阻塞项（见第 6 节）。

---

## 1. 审查总览与核心结论

本次审查逐项核验了 [SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md](../SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md) 第 4.2 节提出的全部 P0/P1/P2 项，并在源码深查中额外发现了 **6 项原路线图未曾识别的高危实现偏差**（含 MINVO 声明与实际 Bézier 约束不一致、常加速度外推累计步长重复积分、`r == 0` 时动态障碍物从走廊消失、动态障碍物双重自车膨胀、`A_time` 与 `current_time` 时间轴错位以及 `-ffast-math` 使 `isfinite`/`hasNaN` 失效）。

**一句话核心结论**：
1. **不能直接继承原版 SANDO 的论文连续时间安全保证**：代码在多个关键环节与论文数学假设存在实质偏差（含硬件 `obst_position_error = 0.0`、标量速度膨胀、未知边界离散欠近似、`A_time` 时轴偏移、重规划失败时旧轨迹无复检）。
2. **SANDO 最值得提取的核心资产得到确认**：`SolverGurobi` 面向调用方的接口已几乎完全独立于 `GRB*` 类型，HGP 与时空分层走廊的核心几何逻辑仅浅耦合 ROS 2，可在 Phase 1 低成本抽离为独立的零 ROS / 零 Gurobi 纯 C++ 核心库 `sando_core/`。

---

## 2. P0/P1/P2 差异与源码缺陷全量清单

### 2.1 P0 级（直接影响安全保证正确性或与论文核心表述冲突）

| 编号 | 审查项 | 论文/文档表述 | 源码实测行为（精确路径与行号） | 安全影响与 SANDO-Road 改造要求 |
|---|---|---|---|---|
| **P0-1** | **轨迹控制点基：MINVO vs Bézier** | 论文及 `include/sando/gurobi_solver.hpp:137,358-365` 描述通过 MINVO 控制点约束走廊与动力学 | `src/sando/gurobi_solver.cpp:4042-4086`（安全走廊）、`:3901-3904`（地图边界）调用 `getCP0..3`（`:5152-5179`），实际为**三次 Bézier 控制点**；`setDynamicConstraints`（`:4211-4393`）调用 `getVelCP/getAccelCP/getJerkCP`（`:5444-5486`），同为 Bézier 基。符号版 `getMinvo*ControlPoints`（`:5213-5355`）**全仓库 0 次调用**。 | Bézier 凸包严格大于 MINVO（安全上更保守，但可行域更紧）。Phase 1 `sando_core` 必须显式区分 `BasisType::Bezier` 与 `BasisType::Minvo`，并提供独立单元测试校验凸包包含关系。 |
| **P0-2** | **动态障碍物预测模型与外推积分 Bug** | 论文 §VII-D 描述常速度预测 | 1) `src/sando/obstacle_tracker_node.cpp:13-26, 490-505` 实际使用 9 维 AEKF + **常加速度外推**，且内循环限幅 `v ∈ [-0.5, 0.5]`、`a ∈ [-0.8, 0.8]` 覆盖外循环 `a ∈ [-2.0, 2.0]`（`:468-489`）；<br>2) **重复积分 Bug**：`:492` 计算累计时间 `t = step * prediction_dt_`，但 `:548-549` 每步原地覆盖 `current_position = future_position; current_velocity = future_velocity`，导致实际步长变为 $0, \Delta t, 2\Delta t, \dots$（二次方加速漂移），且 `step=0` 重复写入 `t=0`（`:475, 507`）；<br>3) `ekf_predict` 使用固定 `adaptive_kf_dt_` 而非真实时间差（`:280`）。 | 预测轨迹本身存在时间轴畸变（所幸硬走廊未直接使用预测均值）。Phase 4 接入多模态预测时必须废弃该外推逻辑，强制校验时间戳单调性与单位。 |
| **P0-3** | **速度上界标量化 + 范数混用 + `r==0` 消失漏洞** | 论文采用 per-axis 速度上界构造障碍物可达集 | 1) `include/sando/sando_type.hpp:168` 仅存标量 `obst_max_vel`，`src/hgp/hgp_manager.cpp:630-631, 978-980` 对三轴加相同 $r = v_{\max}^{\text{obs}} t + e_{\text{pos}}$；<br>2) 同一函数内，未知边界采用 $L_2$ 球膨胀（`:644-655`），动态障碍采用 $L_\infty$ 立方体膨胀（`:978-1009`）；<br>3) **高危漏洞**：`:633` 顶部 `if (!(r > 0.0) || !(res > 0.0)) return;`——若 `obst_max_vel == 0 && obst_position_error == 0`，函数提前返回，**动态障碍物本体 AABB 点集完全不被加入走廊障碍点云**。 | 道路车辆存在显著纵/横向速度差异（60–80 km/h 纵向 vs 低横向速度），标量膨胀完全不可用；`r == 0` 必须仍保留障碍物静态占据本体。Phase 1 `ReachabilityEngine` 必须支持各向异性/航向对齐速度界与非零本体不变量。 |
| **P0-4** | **硬件位置误差缓冲为 `0.0` 且未贯穿全局/子目标路径** | 论文硬件实验说明使用 `0.3 m` 位置误差缓冲 | 1) `config/sando.yaml:183`、`config/sando_hw_quadrotor.yaml:160`、`src/sando/sando_node.cpp:378` 中 `obst_position_error` 全为 `0.0`；<br>2) `corridor_generator_node.cpp` 与 `temporal_layered_corridor_test_node.cpp` 均未声明读取该参数；<br>3) 即使设为正值，也仅在 `src/hgp/hgp_manager.cpp:630-631` 生效，`include/hgp/map_util.hpp:251,308,457` 与 `src/sando/sando.cpp:288-290` 均未计入。 | 零误差缓冲下无法声称继承论文硬件安全条件；Phase 1 必须把定位误差、跟踪误差、预测误差和通信延迟统一建模为显式 `UncertaintyBudget`，禁止隐式默认 0 静默放行。 |
| **P0-5** | **时间轴与步长双重脱节（`A_time` 偏移 + `findDT` 下限不一致）** | 论文要求时间层 $n$ 精确覆盖第 $n$ 段轨迹起止时间 $[t_n, t_{n+1}]$ | 1) 局部轨迹实际起飞时刻为 `A_time = current_time + (plan_size - 1 - k_value_) * dc`（`src/sando/sando.cpp:230-232, 1317`），但 `obst_pos_` 在 `current_time` 求值（`:2141`），时间层 `time_end_times[n] = (n+1) * initial_dt * factor` 从 `0` 起算（`:1257-1259`），漏掉了 $\Delta t_{\text{ahead}} = A_{\text{time}} - t_{\text{now}}$ 的障碍物前瞻位移；<br>2) `SolverGurobi::findDT` 使用 `factor * max(initial_dt, 2*dc)`（`src/sando/gurobi_solver.cpp:4844-4853`），而走廊生成未取 `max(..., 2*dc)`（`src/sando/sando.cpp:1263`）。 | 障碍物高速运动时，漏算 $A_{\text{time}} - t_{\text{now}}$ 会直接导致走廊时间窗错位；Phase 1 `TimeLayerSpec` 必须以绝对/统一参考时间戳 $[t_{\text{start}}, t_{\text{end}}]$ 为唯一真值源，走廊构造与求解器共享同一时间网格。 |
| **P0-6** | **离散采样欠近似与未知体素误判** | 论文连续时间安全假设障碍物/未知边界膨胀为外包络（over-approximation） | 1) `src/hgp/hgp_manager.cpp:645-646` 球偏移取 `floor((r/res)^2)`、`983-1009` 动态盒点集过滤 `<= h_inf`，均向内欠近似最多近 $1\cdot\text{res}$（如 $r=0.29\text{ m}, \text{res}=0.30\text{ m}$ 时膨胀点数为 0）；<br>2) `src/hgp/hgp_manager.cpp:611-614` 与 `include/hgp/map_util.hpp:1200-1215`：超出滑窗的索引使 `isFree` 与 `isOccupied` 均返回 `false`，导致滑窗外静态点被误判为未知体素。 | 欠近似会破坏连续时间安全证书。Phase 1 几何膨胀必须在连续空间或显式**外包络保守取整（ceil + 半格裕度）**下实现，并由独立安全校验器验证。 |

### 2.2 P1 级（架构耦合、死参数与工程安全隐患）

| 编号 | 审查项 | 源码证据（路径与行号） | 影响与改造要求 |
|---|---|---|---|
| **P1-1** | **协方差完全未进入安全约束 + `calculateVariance` 幂次 Bug** | `obstacle_tracker_node.cpp:604-615` 发布 `ekf_cov_p/q/r`、`poly_cov`；`sando_node.cpp:1092-1094` 读入 `ekf_cov_p/q`、`poly_cov` 后**全仓库 0 消费**（`ekf_cov_r` 直接丢弃）。且 `polyfit`（`:655-657`）为降幂，而 `calculateVariance`（`:675-676`）按升幂求值，算出的 `poly_cov` 本身错误。 | 不能假定协方差已提供不确定性保护；Phase 4 接入预测协方差须经校准转成确定性置信椭球/误差界。 |
| **P1-2** | **通信延迟参数全部为死代码** | `sando_node.cpp:330-333, 544-547, 1138-1149` 仅计算 `traj->communication_delay`（限 `is_agent`），但 `comm_delay_inflation_alpha/max`、`comm_delay_filter_alpha`、`traj->communication_delay` 及 `include/sando/sando.hpp:604` 的 `comm_delay_map_` **全仓库 0 消费**。 | 多车/感知延迟必须在 `ReachabilityEngine` 中按 `t_effective = t_end + delay_sec` 显式折算进时间膨胀。 |
| **P1-3** | **动态障碍物自车尺寸双重膨胀 + 各向异性丢失** | `sando_node.cpp:564-565` 仅取 `drone_radius = drone_bbox[0]/2`；`sando_node.cpp:1056-1057` 已将 `drone_bbox/2` 叠加到 `traj->bbox`，随后 `hgp_manager.cpp:400, 484` 在 `EllipsoidDecomp3D` 又调用 `set_inflate_distance(drone_radius_)`。 | 硬件 `[0.9, 0.9, 0.5]` 在 Z 轴被额外扣掉 `0.45 m`；卡车场景下车体不可用单球半径替代，必须拆离障碍物可达集与车辆姿态扫掠包络。 |
| **P1-4** | **`environment_assumption == "static"` 仍膨胀动态/未知障碍** | `sando.cpp:905-937, 1185-1231`：`static` 分支仍调用 `cvxEllipsoidDecomp` 与 `obstacle_to_vec`，只要 `obst_max_vel > 0` 仍按 `factors_[0]` 膨胀。 | 需在 `sando_core` 中用显式枚举区分 `StaticOnly / WorstCaseStatic / TimeLayeredDynamic`，语义与实现严格一致。 |
| **P1-5** | **变量消元不支持 `N ∉ {4,5,6}` 导致静默崩溃** | `gurobi_solver.cpp:284-295, 4747-4752`：当 `using_variable_elimination == true` 且 `N ∉ {4,5,6}` 时，`setX()` 仅打印 `"N should be 6"` 不返回错误，后续越界崩溃。 | `sando_core` 必须对非法参数返回显式错误状态码 `StatusCode::kInvalidConfig`，禁止未定义行为。 |
| **P1-6** | **重规划失败无旧轨迹安全复检 + `hover_avoidance` 盲区** | `sando_node.hpp:217` 的 `timer_check_plan_safety_` 与 `sando.hpp:553` 的 `plan_safe_paths_` 均未实现；失败时盲目沿用旧 `plan_` 至末端刹停。且 `obstacle_tracker_node.cpp:596-632` 未填 `msg.pos`，导致 `checkHoverAvoidance`（`sando.cpp:2364-2375`）读取 `current_pos == (0,0,0)`。 | 车端架构必须引入独立 `SafetyValidator` 持续校验当前执行轨迹，不可行时触发受控减速/MRM。 |
| **P1-7** | **编译选项 `-ffast-math` 与边界检查漏洞** | 1) `CMakeLists.txt:14` 全局启用 `-ffast-math`，导致 `std::isfinite`（`sando.cpp:2187`）与 Eigen `hasNaN()`（`hgp_manager.cpp:451, 547`）不可靠；<br>2) `graph_search.cpp:604-613` 软代价下缺失逐轴边界检查，发生跨行回绕；<br>3) `sando_node.cpp:1055-1056, 1135` 未检查 `bbox`/`goal` 长度，`PieceWisePol::eval`（`sando_type.hpp:585-606`）未检查 `times.size() >= 2`。 | `sando_core/CMakeLists.txt` **严禁启用 `-ffast-math`**，所有公共边界入口必须强制校验有限性（`std::isfinite`）、数组长度与正定/非退化条件。 |
| **P1-8** | **YAML 与 C++ 默认值/跨节点配置漂移** | 1) `dyn_base_inflation_m` 仅用于全局 A* 占据（`map_util.hpp:250`），未进入 STSFC（与 `sando.yaml:89` 注释矛盾）；<br>2) `heat_num_samples` 未透传到 `MapUtil`（`hgp_manager.cpp:22-80`），且被 `sando.cpp:2166-2177` 覆盖为 `5..10`；<br>3) `static_heat_apply_on_unknown` 与 `w_unknown/w_align/w_side` 为死参数；<br>4) `dynamic_factor_initial_mean` C++ 默认 `0.5 < factor_initial=1.0`，`max_gurobi_comp_time_sec` C++ 默认 `0.05` vs YAML `1.0`；<br>5) `prediction_horizon/velocity_threshold/acceleration_threshold` 写在 `sando_node:` 下却由 `obstacle_tracker_node` 消费（独立启动默认值小 8–20 倍）。 | 全部差异已在 [phase0_frozen_baseline_params.yaml](phase0_frozen_baseline_params.yaml) 中结构化冻结，并由自动化审计脚本持续门禁。 |

### 2.3 P2 级（工程解耦与测试基础设施）

- **P2-1（构建与求解器强耦合）**：`CMakeLists.txt:52-58` 将 Gurobi 设为 `FATAL_ERROR` 必需依赖，`corridor_generator_node` 甚至无效链接了 Gurobi（`:149`）；`gurobi_solver.hpp:14-15,24-32,272-405` 将 `GRB*` 类型直接暴露在 `public:`，但所有调用方均未使用任何 `GRB*` 类型。
- **P2-2（自动化回归缺失）**：仓库无独立单元测试目录（无 CTest/GTest）、无 CI workflow；`temporal_layered_corridor_test_node.cpp:570` 存在单线程 `factor` 覆盖测试走廊 `factor` 的脱节问题，`local_traj_benchmark.cpp:544-552` 存在 `if constexpr` 逻辑反转（jerk 总由有限差分计算）。

---

## 3. 论文安全假设与源码实现对应矩阵

| 论文安全假设 | 理论要求 | 原版源码满足度 | 关键缺口（行号） | 49 t 牵引半挂迁移策略 |
|---|---|---|---|---|
| **H1：障碍物速度有界** | 已知 per-axis 速度上界 $v_{\max,i}$ | **部分满足** | 仅标量 `obst_max_vel`；`r==0` 丢弃障碍物本体（`hgp_manager.cpp:630-633`） | 改为按类别/航向/纵横向各向异性可达集（含加速度与转向角约束） |
| **H2：定位/跟踪误差有界** | 已知位置误差上界 $\mathcal{E}$ | **未满足（默认关闭）** | 仿真/硬件 YAML 均 `obst_position_error: 0.0`（`sando_hw_quadrotor.yaml:160`），未覆盖地图/子目标 | 强制显式 `UncertaintyBudget`（定位+跟踪+预测+延迟分项建模，禁默认静默归零） |
| **H3：障碍物外形包含** | 输入 AABB 覆盖真实外形 | **部分满足** | `obstacle_tracker_node` 聚类截断 `cluster_bbox_cutoff_size=2.0 m`（`sando.yaml:228`） | 道路参与者采用有向 2D OBB/多边形 + 类别先验尺寸下界 |
| **H4：自车包络与跟踪误差** | 配置空间障碍包含自车外形与跟踪误差 | **UAV 仅近似，卡车不成立** | 标量 `drone_radius = drone_bbox[0]/2`（`sando_node.cpp:565`），且与动态障碍双重膨胀 | 牵引车（7.5 m）+ 单挂车（13 m）双刚体姿态相关扫掠包络 |
| **H5：未知空间边界膨胀** | 未跟踪动态障碍位于未知空间且速度受限 | **部分满足（硬件关闭）** | 硬件 `inflate_unknown_boundary: false`；`floor` 离散欠近似；滑窗外误判（`hgp_manager.cpp:611-646`） | 2D 遮挡/视野阴影（occlusion sector）按保守外包络膨胀 |
| **H6：连续时间走廊包含** | 整段多项式轨迹位于单一凸多面体内 | **满足（实际为 Bézier）** | 走廊与求解器用 Bézier 凸包；但 `A_time` 偏移与 `findDT` 下限未对齐（`sando.cpp:1263`） | 统一时间网格 + 独立 `CorridorValidator`（控制点证书 + 密集采样双重校验） |
| **H7：递归可行性** | 论文明确不保证任意长时域递归安全 | **按预期不满足** | 失败时盲目沿用旧轨迹且无在线安全复检（`sando.cpp:614-625`） | 有限 Contingency 分支 + 独立 `SafetyValidator` + MRM 停车兜底 |

---

## 4. 模块外部依赖剥离评估（面向 Phase 1 `sando_core/`）

1. **ROS 2 依赖**：`hgp_manager.hpp`、`graph_search.hpp` 仅是头文件污染，核心逻辑不依赖 ROS 2 消息；可直接剥离。
2. **Gurobi 依赖**：`SolverGurobi` 对外接口 100% 仅使用 Eigen 与纯结构体，零 `GRB*` 泄漏到调用方；可通过抽象 `ITrajectorySolver` 完全解耦。
3. **PCL 依赖**：仅用于点云容器和 `findSafeSubGoal` 的 KD-tree；可用 `std::vector<Eigen::Vector3d>` 替代。
4. **`DecompROS2` 依赖**：原版深度绑定 `kotakondo/DecompROS2` 扩展 API（且当前仓库 `deps/DecompROS2` 未初始化）；Phase 1 应先定义独立半空间数据结构 `HalfspacePolytope`（纯 Eigen $Ax \le b$）与内置确定性 2D/3D 走廊构造/校验核，使 `sando_core` 仅依赖 **C++17 + Eigen3** 即可在任意 Linux 环境零依赖编译与 CTest 验证。

---

## 5. 自动化审计门禁

配套脚本 [scripts/audit_baseline_params.py](../scripts/audit_baseline_params.py) 对以下不变量执行自动化离线检查：
1. 核实基线分支与原版文件（`include/`、`src/`、`config/`、`CMakeLists.txt`）相对 `main @ 1a738df` 零改动；
2. 核实 [phase0_frozen_baseline_params.yaml](phase0_frozen_baseline_params.yaml) 中每一项冻结参数值与 `config/sando.yaml`、`config/sando_hw_quadrotor.yaml` 及源码 `declare_parameter` 精确一致；
3. 核实本报告引用的关键 `文件:行号` 均存在且命中对应符号，防止文档与源码漂移。

---

## 6. 原版仿真与 Gurobi 复现阻塞说明（待外部条件就绪后补跑）

| 阻塞项 | 当前宿主机现状 | 解除阻塞所需条件 | 解除后的补跑清单 |
|---|---|---|---|
| **Gurobi WLS License** | 无 `/opt/gurobi*`、无 `gurobi.lic` | PM 提供有效 `gurobi.lic`（Docker 需 WLS License） | 运行 `local_traj_benchmark_node`（61 组 `.mysco2`）与 `temporal_layered_corridor_test_node` |
| **ROS 2 Humble 环境 / Docker** | 宿主机为 Ubuntu 24.04，无 `/opt/ros`，无预构建 `sando` 镜像；`deps/` 10 个子模块未初始化 | 初始化 `git submodule update --init --recursive`，通过 `docker/Makefile` 构建 ROS 2 Humble 镜像 | 运行 `scripts/run_benchmark.py`（`rviz-only` easy/medium/hard，固定 `seed=0,1,2`）与 `static`/`unknown_dynamic` 黄金试次并记录耗时/碰撞基线 |
