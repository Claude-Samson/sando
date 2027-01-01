#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "sando_core/contingency_types.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

enum class SafetyGateMode : int {
  kActiveEnforcement = 0,  // 主动安全门禁：强制拦截不安全轨迹并触发 MRM
  kShadowMonitor = 1,      // 影子模式：不干预输出，仅独立复验并记录干预差异日志
};

inline const char* safetyGateModeToString(SafetyGateMode mode) {
  switch (mode) {
    case SafetyGateMode::kActiveEnforcement:
      return "kActiveEnforcement";
    case SafetyGateMode::kShadowMonitor:
      return "kShadowMonitor";
  }
  return "kUnknown";
}

enum class GateAction : int {
  kAcceptPlannedTrajectory = 0,          // 接受本周期通过硬安全门禁的新规划轨迹
  kHoldValidatedPreviousTrajectory = 1,  // 本周期异常，但上一周期轨迹经当周期最新障碍复验通过，短暂保持
  kTriggerCertifiedMrmStop = 2,          // 触发通过全量硬安全认证的 MRM 受控停车
  kTriggerEmergencyBrake = 3,            // 不可认证无碰撞/输入过期/严重故障：输出最小风险制动并上报紧急介入
  kShadowPassThrough = 4,                // 影子模式透传（不改写外部轨迹，仅落盘审计差异）
};

inline const char* gateActionToString(GateAction action) {
  switch (action) {
    case GateAction::kAcceptPlannedTrajectory:
      return "kAcceptPlannedTrajectory";
    case GateAction::kHoldValidatedPreviousTrajectory:
      return "kHoldValidatedPreviousTrajectory";
    case GateAction::kTriggerCertifiedMrmStop:
      return "kTriggerCertifiedMrmStop";
    case GateAction::kTriggerEmergencyBrake:
      return "kTriggerEmergencyBrake";
    case GateAction::kShadowPassThrough:
      return "kShadowPassThrough";
  }
  return "kUnknown";
}

enum class GateFaultCode : int {
  kNone = 0,
  kInvalidInput = 1,
  kStalePrediction = 2,
  kCorridorInfeasible = 3,
  kBackendFailure = 4,
  kCycleBudgetExceeded = 5,
  kAllCandidatesUnsafe = 6,
  kConsecutiveFailuresEscalated = 7,
  kUnavoidableCollisionRisk = 8,
};

inline const char* gateFaultCodeToString(GateFaultCode code) {
  switch (code) {
    case GateFaultCode::kNone:
      return "kNone";
    case GateFaultCode::kInvalidInput:
      return "kInvalidInput";
    case GateFaultCode::kStalePrediction:
      return "kStalePrediction";
    case GateFaultCode::kCorridorInfeasible:
      return "kCorridorInfeasible";
    case GateFaultCode::kBackendFailure:
      return "kBackendFailure";
    case GateFaultCode::kCycleBudgetExceeded:
      return "kCycleBudgetExceeded";
    case GateFaultCode::kAllCandidatesUnsafe:
      return "kAllCandidatesUnsafe";
    case GateFaultCode::kConsecutiveFailuresEscalated:
      return "kConsecutiveFailuresEscalated";
    case GateFaultCode::kUnavoidableCollisionRisk:
      return "kUnavoidableCollisionRisk";
  }
  return "kUnknown";
}

struct GateTimingBreakdown {
  double plan_ms{0.0};
  double gate_check_ms{0.0};
  double mrm_ms{0.0};
  double total_ms{0.0};
  double hard_budget_ms{20.0};
  bool budget_exceeded{false};
};

// 最坏情况导向的延迟分位数统计摘要（精确最近秩 P50/P95/P99/Max）
struct LatencySummary {
  size_t sample_count{0};
  size_t budget_exceeded_count{0};
  double min_ms{0.0};
  double mean_ms{0.0};
  double p50_ms{0.0};
  double p95_ms{0.0};
  double p99_ms{0.0};
  double max_ms{0.0};
};

// 影子模式外部轨迹独立复验与对比结论
struct ShadowComparisonReport {
  bool has_external_trajectory{false};
  bool external_valid{false};
  bool would_intervene{false};
  TruckValidationReport external_validation_report{};
  std::string summary;
};

struct RuntimeSafetyGateConfig {
  SafetyGateMode mode{SafetyGateMode::kActiveEnforcement};
  double hard_cycle_budget_ms{20.0};        // [ms] 单周期最坏情况硬预算，超时立即中止并触发兜底
  bool allow_validated_previous_hold{true}; // 仅允许在最新障碍物下复验 100% 安全的旧轨迹短暂保持
  int max_consecutive_hold_cycles{2};       // 最大连续保持上一周期轨迹拍数
  double min_previous_remaining_horizon_sec{1.0};  // [s] 旧轨迹允许保持的最小剩余有效时域
  double previous_state_pos_tol_m{0.25};           // [m] 旧轨迹续接位置容差
  double previous_state_heading_tol_rad{0.08};     // [rad] 旧轨迹续接航向/挂车航向容差
  double previous_state_speed_tol_mps{0.5};        // [m/s] 旧轨迹续接速度容差
  int max_consecutive_faults_before_mrm_latch{3};  // 连续故障达到该拍数后锁存 MRM 直至人工/上游复位
  bool check_external_kinematics_in_shadow{true};
  std::string param_version{"phase7.default"};
  ContingencyPlannerConfig planner_cfg{};

  bool isValid() const {
    return isFiniteScalar(hard_cycle_budget_ms) && hard_cycle_budget_ms > 0.0 &&
           max_consecutive_hold_cycles >= 0 &&
           isFiniteScalar(min_previous_remaining_horizon_sec) &&
           min_previous_remaining_horizon_sec > 0.0 &&
           isFiniteScalar(previous_state_pos_tol_m) && previous_state_pos_tol_m >= 0.0 &&
           isFiniteScalar(previous_state_heading_tol_rad) &&
           previous_state_heading_tol_rad >= 0.0 &&
           isFiniteScalar(previous_state_speed_tol_mps) && previous_state_speed_tol_mps >= 0.0 &&
           max_consecutive_faults_before_mrm_latch >= 1 && planner_cfg.isValid();
  }
};

struct RuntimeCycleInput {
  uint64_t cycle_seq{0};
  ContingencyPlanRequest plan_request{};
  // 可选：影子模式下传入现有上游实车规划器输出的实时轨迹进行独立复验与对比
  bool has_external_live_trajectory{false};
  TruckTrajectory2D external_live_trajectory{};
};

// 单周期可审计黑匣子记录（可确定性序列化为单行 JSONL）
struct RuntimeAuditRecord {
  std::string schema_version{"sando_core.runtime_gate.v1"};
  std::string param_version{"phase7.default"};
  uint64_t cycle_seq{0};
  double t_ref_sec{0.0};
  SafetyGateMode mode{SafetyGateMode::kActiveEnforcement};
  GateAction action{GateAction::kAcceptPlannedTrajectory};
  GateFaultCode fault_code{GateFaultCode::kNone};
  StatusCode planner_status{StatusCode::kOk};
  ContingencyStrategy selected_strategy{ContingencyStrategy::kKeepCruise};
  bool used_mrm_fallback{false};
  bool mrm_fully_certified{false};
  bool reused_previous_trajectory{false};
  int consecutive_fault_cycles{0};
  bool mrm_latched{false};
  int num_candidates{0};
  int num_hard_safe_candidates{0};
  int num_actors{0};
  int num_prediction_fallbacks{0};
  GateTimingBreakdown timing{};
  TruckValidationReport output_validation_report{};
  ShadowComparisonReport shadow{};
  std::string diagnostic;
};

struct RuntimeCycleOutput {
  GateAction action{GateAction::kAcceptPlannedTrajectory};
  GateFaultCode fault_code{GateFaultCode::kNone};
  StatusCode status{StatusCode::kOk};
  ContingencyStrategy output_strategy{ContingencyStrategy::kKeepCruise};
  TruckTrajectory2D output_trajectory{};
  ContingencyPlanResult planner_result{};
  RuntimeAuditRecord audit_record{};
  std::string audit_jsonl;  // 单行合法 JSON（不含换行符），可直接追加写入黑匣子日志文件
};

}  // namespace sando_core
