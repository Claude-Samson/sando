# Phase 5 架构设计：Dynamic MINCO / OT-MPC 后端接口与有限 Contingency 决策层

> 对应路线图：[SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md](../SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md) 第 6 节 Phase 5  
> 代码归属：`sando_core/`（零 ROS 2、零 Gurobi 依赖，纯 C++17 + Eigen3，严禁启用 `-ffast-math`）

---

## 1. 设计目标与职责边界

Phase 5 将前序阶段沉淀的模块贯通为面向 49 t 牵引半挂卡车的**安全约束局部规划闭环原型**：

1. **安全约束层与轨迹优化后端严格解耦**：
   - SANDO 侧（Phase 2–4）负责多模态预测可达集、退化兜底与 2D 道路时空安全走廊构造。
   - 轨迹优化侧通过零第三方依赖的纯虚接口 `ITruckTrajectoryBackend` 对接外部 **Dynamic MINCO / OT-MPC**，同时内置确定性纯 C++ 运动学参考后端 `KinematicTruckReferenceBackend` 用于独立闭环验证与故障兜底。
2. **离散策略与连续优化解耦（避免巨型 MIQP）**：
   - 在离散层枚举有限的 `(RoadTopologyBranch, ContingencyStrategy)` 候选集合：`kKeepCruise`、`kYieldDecelerate`、`kStopAndWait`、`kProceed`、`kLaneChangeBypass`。
   - 对每个候选独立构造/复用对应拓扑分支的鲁棒并集硬安全走廊，再调用连续后端生成轨迹。
3. **硬安全门禁零绕过原则**：
   - 每个候选轨迹必须通过 `TruckSafetyValidator::validateAgainstRoadCorridor` 独立校验（牵引车 + 半挂车双刚体离散与步间扫掠凸包、鲁棒并集走廊、左右路沿、动/静态障碍物及 49 t 动力学与轮胎附着椭圆）。
   - 软风险与效率代价仅在**已通过硬安全门禁**的候选集合内排序，禁止通过调低安全权重让不安全轨迹胜出。
4. **确定性 MRM 故障安全兜底（消除原版 SANDO 失效沿用旧轨迹风险）**：
   - 当全部候选不可行、后端失败/超时、或障碍物状态过期/突发切入导致无硬安全解时，绝不沿用失效旧轨迹，而是确定性触发 `kMrmControlledStop` 受控减速停车轨迹，并记录全量候选审计日志。

---

## 2. 核心数据流

```text
ActorPredictionSet + StaticObstacles + ReferenceLine2D + RoadTopologyBranches
                                  │
                                  ▼
                  PredictionCorridorBuilder (Phase 4)
             ┌────────────────────┴────────────────────┐
             ▼                                         ▼
  kRobustUnion Corridor                     kModeWise Corridors (可选)
  (全部可信模式 + 退化兜底并集)               (仅用于软风险评分，不放宽硬安全)
             │                                         │
             ▼                                         │
  有限 Contingency 候选枚举                             │
  (branch_idx, strategy, v_target, l_target)           │
             │                                         │
             ▼                                         │
  ITruckTrajectoryBackend::plan(...)                   │
  (Dynamic MINCO / OT-MPC / KinematicReferenceBackend) │
             │                                         │
             ▼                                         │
  TruckSafetyValidator::validateAgainstRoadCorridor    │
  (49 t 动力学 + 双刚体扫掠包络 + 鲁棒并集硬安全门禁)    │
             │                                         │
     ┌───────┴───────┐                                 │
     │ hard_safe > 0 │                                 │
     ▼               ▼                                 │
  软代价排序 ◄───────┼─────────────────────────────────┘
  选择最优安全候选    │ hard_safe == 0 / 状态过期 / 后端异常
                     ▼
        MRM 受控减速停车 (kMrmControlledStop)
        独立校验并显式标记 used_mrm_fallback / mrm_fully_certified
```

---

## 3. 核心数据结构与接口契约

### 3.1 头文件布局

| 文件 | 职责 |
|:--|:--|
| `sando_core/include/sando_core/contingency_types.hpp` | 离散策略枚举 `ContingencyStrategy`、后端请求/结果 `TruckPlanRequest` / `TruckPlanResult`、候选配置 `ContingencyCandidateSpec`、软代价权重 `ContingencyCostWeights`、规划配置与审计结果 `ContingencyPlanResult` |
| `sando_core/include/sando_core/contingency_planner.hpp` | `ITruckTrajectoryBackend` 纯虚接口、`KinematicTruckReferenceBackend` 参考后端、`ContingencyPlanner` 有限应急决策规划器 |
| `sando_core/src/contingency_planner.cpp` | 参考后端实现（含 49 t 气压制动滞后、jerk/转向角加速度最优整形、Kamm 附着椭圆耦合限幅、MRM 受控停车）与 `ContingencyPlanner` 实现 |

### 3.2 `ITruckTrajectoryBackend` 契约

- `virtual std::string name() const = 0;`
- `virtual StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) = 0;`
- `virtual void requestAbort() = 0;` / `resetAbort()` / `isAbortRequested() const`（原子线程安全，与 `ITrajectorySolver` 保持一致）。
- 不允许后端自行跳过校验；`ContingencyPlanner` 始终对后端返回的轨迹执行独立 `TruckSafetyValidator` 复验，任何声称 `kOk` 但违背约束的外部后端输出都将被门禁拦截。

### 3.3 `KinematicTruckReferenceBackend` 关键物理不变量

1. **严格满足单节铰接半挂 RK4 运动学**：所有轨迹统一通过 `TruckKinematicModel::rollout` 生成，`max_kinematic_residual <= 1e-9`。
2. **49 t 气压制动滞后建模**：当 `respect_brake_lag == true` 且车辆初始未处于制动状态时，在 `[t_start, t_start + brake_actuation_lag_sec)` 内禁止施加负向制动力，真实反映重卡建压延迟；建压完成后按 `max_jerk_mps3` 平滑升压至目标减速度。
3. **离散 jerk / 转向角加速度最优限幅**：速度与转向跟踪采用精确离散二阶收敛包络，确保任意相邻步满足 `|da/dt| <= max_jerk_mps3`、`|(d delta_dot)/dt| <= max_steer_accel_radps2`，且速度不跌破 `min_speed_mps`（默认 `0.0` 防意外倒车）。
4. **Kamm 轮胎附着椭圆实时耦合**：每个控制步先确定曲率与横向加速度 `a_y`，再将纵向加/减速度上限动态收缩至 `min(a_lon_lim * sqrt(1 - (a_y / a_lat_max)^2), sqrt(a_comb_max^2 - a_y^2))`，避免高速弯道或避让制动时侧滑/侧翻。
5. **铰接角与铰接角速率防护**：按当前状态实时约束前轮转角速率，防止 `|beta|` 或 `|beta_dot|` 超出 49 t 防折头门限。

### 3.4 状态码与 MRM 语义矩阵

| 场景 | `result.status` | `used_mrm_fallback` | `mrm_fully_certified` | `selected_trajectory` |
|:--|:--|:--|:--|:--|
| 非法输入/配置（NaN、空分支、`dt<=0`） | `kInvalidInput` / `kInvalidConfig` | `false` | `false` | 空 |
| 障碍物基础状态过期（`state_stamp_sec` 超时） | `kStalePrediction` | `true` | `false` | 运动学可行 MRM 停车轨迹 |
| 至少 1 个候选通过硬安全校验 | `kOk` | `false` | `false` | 软代价最低的已认证安全候选 |
| 0 个候选通过，MRM 停车轨迹通过完整走廊+障碍+动力学校验 | `kOk` | `true` | `true` | 已认证的 MRM 受控停车轨迹 |
| 0 个候选通过，且 MRM 亦无法满足走廊/无碰撞（如走廊全空或瞬时不可避） | `kSolverInfeasible` | `true` | `false` | 动力学可行的最小风险制动轨迹（通知上游安全管理器紧急接管） |

---

## 4. 验收测试矩阵（Wave 6）

| 测试套件 | 文件 | 核心验证点 |
|:--|:--|:--|
| 后端与 MRM 专项 | `sando_core/tests/test_truck_backend_mrm.cpp` | 直道/弯道/换道参考后端 49 t 动力学与双刚体全量校验；气压制动滞后与停车距离下界验证；MRM 受控停车单调减速至静止；自定义恶意/不安全 `ITruckTrajectoryBackend` 注入被安全门禁拦截；`requestAbort()` 中断语义 |
| Contingency 决策闭环 | `sando_core/tests/test_contingency_planner.cpp` | 切入障碍物自动从 `kKeepCruise` 切换为 `kYieldDecelerate`/`kStopAndWait` 或 `kLaneChangeBypass`；多安全候选按软代价排序且绝不绕过硬安全约束；预测模式突切/全不可行触发确定性 MRM 兜底；过期状态返回 `kStalePrediction` + MRM；确定性复现与非法输入拦截 |
