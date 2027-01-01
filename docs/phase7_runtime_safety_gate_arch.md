# Phase 7 架构设计：车端运行时安全门禁、影子模式与延迟基准

> 对应路线图：[SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md](../SANDO_ANALYSIS_AND_DEVELOPMENT_ROADMAP.md) 第 6 节 Phase 7  
> 代码归属：`sando_core/`（零 ROS 2、零 Gurobi、零第三方 JSON 依赖，纯 C++17 + Eigen3，严禁 `-ffast-math`）

---

## 1. 设计目标与工程定位

不从零构建重型通用自动驾驶仿真器，而是直接交付面向 `GaeaRT / safety_manager` 与实车回放/影子模式的薄型运行时安全门禁与车端延迟基准工具：

1. **全故障路径确定性安全裁决（`RuntimeSafetyGate`）**：
   - 覆盖输入异常（`NaN`/空分支/非法配置）、障碍物基础状态过期（`kStalePrediction`）、走廊无解、外部轨迹后端报错/异常、单周期超时（`hard_cycle_budget_ms`）以及连续故障升级。
   - **根除原版 SANDO“重规划失败静默沿用旧轨迹”风险**：仅当显式开启 `allow_validated_previous_hold` 且旧轨迹剩余段在**当前最新障碍物可达集、路沿与自车初始状态**下重新通过完整双刚体扫掠校验时，才允许短暂保持；只要新障碍物使旧轨迹失效或超过连续保持次数，立即切换至确定性 MRM 受控停车（`kTriggerCertifiedMrmStop` / `kTriggerEmergencyBrake`）。
2. **影子模式无侵入对比（`SafetyGateMode::kShadowMonitor`）**：
   - 接收上游实车/现网规划器输出的 `external_live_trajectory`，在不干预输出的前提下，独立按最新鲁棒并集走廊、49 t 动力学与双刚体扫掠包络执行全量复验，输出 `shadow_would_intervene` 与详细违背指标，逐周期落盘单行 JSONL 黑匣子审计日志。
3. **最坏情况尾延迟监控（`LatencyStatsTracker`）**：
   - 严格以精确最近秩分位数统计 **P50 / P95 / P99 / Max**（不以平均耗时掩盖最坏情况），记录超预算次数与分段耗时（`plan_ms`、`gate_check_ms`、`mrm_ms`、`total_ms`）。
4. **车端零依赖延迟基准工具（`sando_core_benchmark`）**：
   - 内置 6 类 49 t 牵引半挂代表性场景与故障注入（高速巡航、多模态前车急刹让行、主车道阻塞换道绕行、遮挡/低置信退化兜底、过期感知故障注入、后端超时/失败故障注入），可在目标车端硬件上直接输出各场景 P50/P95/P99/Max 耗时表与可选 JSONL 审计日志。

---

## 2. 故障安全状态机裁决矩阵

| 触发条件 | `GateFaultCode` | `GateAction`（Active 模式） | 输出轨迹 |
|:--|:--|:--|:--|
| 规划成功且耗时 `<= hard_cycle_budget_ms` 且未锁存 MRM | `kNone` | `kAcceptPlannedTrajectory` | 当周期已认证最优候选轨迹 |
| 规划器超时（超过预算）或后端失败/抛异常，且旧轨迹经**当周期最新障碍物复验通过** | `kCycleBudgetExceeded` / `kBackendFailure` | `kHoldValidatedPreviousTrajectory` | 裁剪并复验通过的上一周期安全轨迹 |
| 同上，但无旧轨迹 / 旧轨迹被新障碍物否定 / 超过连续保持上限 | 同上 | `kTriggerCertifiedMrmStop` 或 `kTriggerEmergencyBrake` | 确定性 MRM 受控停车轨迹 |
| `ContingencyPlanner` 所有候选不可行，MRM 局部走廊认证通过 | `kAllCandidatesUnsafe` / `kCorridorInfeasible` | `kTriggerCertifiedMrmStop` | 已认证 MRM 受控停车轨迹 |
| `ContingencyPlanner` 所有候选及 MRM 均不可认证无碰撞 | `kUnavoidableCollisionRisk` | `kTriggerEmergencyBrake` | 动力学可行最小风险制动轨迹（通知 `safety_manager` 紧急介入） |
| 障碍物基础状态过期（`kStalePrediction`） | `kStalePrediction` | `kTriggerEmergencyBrake` | 动力学可行 MRM 受控停车轨迹（禁止沿用旧轨迹） |
| 连续故障达到 `max_consecutive_faults_before_mrm_latch` | `kConsecutiveFailuresEscalated` | 锁存 MRM 直至显式 `resetMrmLatch()` | 确定性 MRM 受控停车轨迹 |
| 输入非法（`NaN` 初始状态/空分支/非法配置） | `kInvalidInput` | `kTriggerEmergencyBrake` | 若 `initial_state` 仍有效则输出最小风险制动，否则空轨迹 + 报错 |
| 影子模式（`kShadowMonitor`） | 记录真实故障码 | `kShadowPassThrough` | 原样透传 `external_live_trajectory`（无则透传规划输出），记录 `shadow` 对比结论 |

---

## 3. 文件布局

| 文件 | 职责 |
|:--|:--|
| `sando_core/include/sando_core/runtime_gate_types.hpp` | 模式/动作/故障枚举、耗时明细、精确分位数统计器 `LatencyStatsTracker`、影子对比结构、单周期输入/输出与 `RuntimeAuditRecord` |
| `sando_core/include/sando_core/runtime_safety_gate.hpp` | `RuntimeSafetyGate` 类声明与 `toAuditJsonLine(const RuntimeAuditRecord&)` 零依赖 JSONL 序列化接口 |
| `sando_core/src/runtime_safety_gate.cpp` | 运行时门禁状态机、旧轨迹最新障碍物复验、超时/异常捕获、MRM 锁存、影子对比与 JSONL 序列化实现 |
| `sando_core/tools/sando_core_benchmark.cpp` | 零依赖车端 P50/P95/P99/Max 延迟与故障注入基准 CLI |
| `sando_core/tests/test_runtime_safety_gate.cpp` | 正常周期、影子模式对比、旧轨迹安全保持 vs 新障碍物触发即时失效切 MRM、连续故障 MRM 锁存与 JSONL 审计测试 |
| `sando_core/tests/test_fault_injection_latency.cpp` | 全故障注入（NaN/过期感知/空走廊/超时后端/抛异常后端）、P50/P95/P99/Max 精确分位数校验与多场景端到端延迟测试 |
