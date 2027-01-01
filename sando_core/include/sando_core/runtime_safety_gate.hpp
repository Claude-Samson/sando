#pragma once

#include <string>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/runtime_gate_types.hpp"

namespace sando_core {

// 精确最近秩延迟统计器（避免以平均值掩盖 P95/P99/Max 最坏情况）
class LatencyStatsTracker {
 public:
  explicit LatencyStatsTracker(double hard_budget_ms = 20.0);

  void record(double sample_ms);
  void reset();
  void setHardBudgetMs(double hard_budget_ms);

  LatencySummary summarize() const;
  static double exactPercentile(std::vector<double> sorted_samples, double percentile_0_to_100);

 private:
  double hard_budget_ms_{20.0};
  size_t budget_exceeded_count_{0};
  std::vector<double> samples_ms_;
};

// 将单周期运行时门禁审计记录序列化为确定性单行 JSON（JSONL，零第三方依赖）
std::string toAuditJsonLine(const RuntimeAuditRecord& record);

// 面向车端 GaeaRT / safety_manager 的运行时安全门禁（支持主动拦截、影子模式、全故障 MRM 兜底与尾延迟监控）。
// 线程安全契约：单实例按周期顺序调用 step()，不可多线程并发重入同一实例。
class RuntimeSafetyGate {
 public:
  explicit RuntimeSafetyGate(RuntimeSafetyGateConfig cfg = RuntimeSafetyGateConfig{});

  const RuntimeSafetyGateConfig& config() const { return cfg_; }
  StatusCode updateConfig(const RuntimeSafetyGateConfig& cfg);

  // 执行单周期规划、独立安全门禁裁决、旧轨迹复验/MRM 接管与 JSONL 黑匣子审计生成
  RuntimeCycleOutput step(const RuntimeCycleInput& input, ITruckTrajectoryBackend& backend);

  // 复位连续故障 MRM 锁存状态与历史缓存轨迹（通常由安全管理器确认接管恢复后显式触发）
  void resetMrmLatch();
  void resetState();

  bool isMrmLatched() const { return mrm_latched_; }
  int consecutiveFaultCycles() const { return consecutive_fault_cycles_; }
  int consecutiveHoldCycles() const { return consecutive_hold_cycles_; }
  bool hasCommittedTrajectory() const { return has_committed_trajectory_; }
  LatencySummary latencySummary() const { return latency_tracker_.summarize(); }

 private:
  RuntimeSafetyGateConfig cfg_{};
  LatencyStatsTracker latency_tracker_{20.0};
  bool has_committed_trajectory_{false};
  TruckTrajectory2D last_committed_trajectory_{};
  ContingencyStrategy last_committed_strategy_{ContingencyStrategy::kKeepCruise};
  int consecutive_fault_cycles_{0};
  int consecutive_hold_cycles_{0};
  bool mrm_latched_{false};
};

}  // namespace sando_core
