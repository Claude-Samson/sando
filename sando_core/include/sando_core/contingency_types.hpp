#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

#include "sando_core/prediction_reachability.hpp"
#include "sando_core/prediction_types.hpp"
#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

// 有限离散通行与应急策略集合（与连续轨迹优化后端解耦）
enum class ContingencyStrategy : int {
  kKeepCruise = 0,        // 保持当前车道与巡航速度
  kYieldDecelerate = 1,   // 减速让行（降速至安全跟驰/让行目标速度）
  kStopAndWait = 2,       // 平稳减速至静止等待
  kProceed = 3,           // 主动先行通过（在限速与动力学范围内提速/保持通过）
  kLaneChangeBypass = 4,  // 沿备选拓扑分支进行可行换道/绕行
  kMrmControlledStop = 5, // 最小风险机动（MRM）：保持车道受控减速停车
};

inline const char* contingencyStrategyToString(ContingencyStrategy strategy) {
  switch (strategy) {
    case ContingencyStrategy::kKeepCruise:
      return "kKeepCruise";
    case ContingencyStrategy::kYieldDecelerate:
      return "kYieldDecelerate";
    case ContingencyStrategy::kStopAndWait:
      return "kStopAndWait";
    case ContingencyStrategy::kProceed:
      return "kProceed";
    case ContingencyStrategy::kLaneChangeBypass:
      return "kLaneChangeBypass";
    case ContingencyStrategy::kMrmControlledStop:
      return "kMrmControlledStop";
  }
  return "kUnknown";
}

// 轨迹优化后端（Dynamic MINCO / OT-MPC / 参考后端）统一求解请求
struct TruckPlanRequest {
  TruckState2D initial_state{};
  TruckControl2D initial_control{};  // 规划起点前一步控制量，用于保证 jerk / steer_accel 连续性
  TruckParameters truck_params{};
  TruckDynamicLimits dynamic_limits{};
  ReferenceLine2D ref_line{};
  RoadTopologyBranch branch{};
  TimeLayeredRoadCorridor2D corridor{};
  std::vector<StaticRoadObstacle2D> static_obstacles;
  std::vector<RoadReachabilitySet2D> dynamic_sets;
  ContingencyStrategy strategy{ContingencyStrategy::kKeepCruise};
  double target_speed_mps{15.0};
  double target_lateral_offset_m{0.0};
  double dt_sec{0.1};
  bool respect_brake_lag{true};
  double max_solve_time_ms{20.0};

  bool isValid() const {
    return initial_state.isValid() && initial_control.isValid() && truck_params.isValid() &&
           dynamic_limits.isValid() && ref_line.isValid() && corridor.time_grid.isValid() &&
           isFiniteScalar(target_speed_mps) && target_speed_mps >= dynamic_limits.min_speed_mps &&
           target_speed_mps <= dynamic_limits.max_speed_mps + 1e-9 &&
           isFiniteScalar(target_lateral_offset_m) && isFiniteScalar(dt_sec) && dt_sec > 0.0 &&
           isFiniteScalar(max_solve_time_ms) && max_solve_time_ms > 0.0;
  }
};

// 轨迹优化后端统一求解结果
struct TruckPlanResult {
  StatusCode status{StatusCode::kNotImplemented};
  TruckTrajectory2D trajectory{};
  double solve_time_ms{0.0};
  double backend_cost{0.0};
  std::string backend_name;
  std::string diagnostic;
};

// 有限 Contingency 离散候选描述
struct ContingencyCandidateSpec {
  int candidate_id{0};
  std::string label{"keep_cruise"};
  int branch_index{0};
  ContingencyStrategy strategy{ContingencyStrategy::kKeepCruise};
  double target_speed_mps{15.0};
  double target_lateral_offset_m{0.0};
  double preference_penalty{0.0};  // 软策略偏好代价（>= 0，仅在硬安全候选内排序）

  bool isValid() const {
    return branch_index >= 0 && isFiniteScalar(target_speed_mps) && target_speed_mps >= 0.0 &&
           isFiniteScalar(target_lateral_offset_m) && isFiniteScalar(preference_penalty) &&
           preference_penalty >= 0.0;
  }
};

// 软风险与效率代价权重（严格只用于已通过硬安全门禁的候选排序，绝不绕过硬约束）
struct ContingencyCostWeights {
  double progress_shortfall_weight{1.5};  // 相对期望巡航进度的落后惩罚
  double speed_tracking_weight{0.4};      // 偏离巡航速度代价
  double lon_accel_weight{0.3};           // 纵向加减速舒适性代价
  double jerk_weight{0.2};                // 纵向加加速度代价
  double lateral_accel_weight{0.8};       // 横向加速度/防侧翻舒适性代价
  double steer_rate_weight{0.5};          // 转向平顺性代价
  double articulation_weight{1.0};        // 铰接角摆动代价
  double lane_deviation_weight{0.6};      // 相对参考线横向偏移代价
  double mode_risk_weight{3.0};           // 按预测模式概率加权的软接近风险代价
  double risk_clearance_horizon_m{8.0};   // 软接近风险作用距离阈值（> 0）

  bool isValid() const {
    return isFiniteScalar(progress_shortfall_weight) && progress_shortfall_weight >= 0.0 &&
           isFiniteScalar(speed_tracking_weight) && speed_tracking_weight >= 0.0 &&
           isFiniteScalar(lon_accel_weight) && lon_accel_weight >= 0.0 &&
           isFiniteScalar(jerk_weight) && jerk_weight >= 0.0 &&
           isFiniteScalar(lateral_accel_weight) && lateral_accel_weight >= 0.0 &&
           isFiniteScalar(steer_rate_weight) && steer_rate_weight >= 0.0 &&
           isFiniteScalar(articulation_weight) && articulation_weight >= 0.0 &&
           isFiniteScalar(lane_deviation_weight) && lane_deviation_weight >= 0.0 &&
           isFiniteScalar(mode_risk_weight) && mode_risk_weight >= 0.0 &&
           isFiniteScalar(risk_clearance_horizon_m) && risk_clearance_horizon_m > 0.0;
  }
};

// 软代价分项明细（便于回放审计与参数标定）
struct ContingencyCostBreakdown {
  double progress_cost{0.0};
  double speed_cost{0.0};
  double comfort_cost{0.0};
  double lane_cost{0.0};
  double mode_risk_cost{0.0};
  double preference_cost{0.0};
  double total_cost{0.0};
};

// 单个候选的完整评估与门禁审计记录
struct CandidateEvaluation {
  ContingencyCandidateSpec spec{};
  StatusCode corridor_status{StatusCode::kOk};
  StatusCode backend_status{StatusCode::kOk};
  TruckValidationReport validation_report{};
  bool hard_safe{false};
  ContingencyCostBreakdown cost{};
  TruckTrajectory2D trajectory{};
  double backend_solve_time_ms{0.0};
  std::string rejection_reason;
};

struct ContingencyPlannerConfig {
  double dt_sec{0.1};
  double cruise_speed_mps{16.67};  // 默认 60 km/h
  bool respect_brake_lag{true};
  double mrm_decel_mps2{3.0};      // MRM 目标减速度幅值（受限于 dynamic_limits.max_brake_mps2）
  int primary_branch_index{0};     // MRM 默认沿用的主车道分支索引
  int focus_actor_track_id{-1};    // >= 0 时额外构造按模式条件的软风险评估障碍集
  double backend_timeout_ms{20.0};
  bool check_kinematic_consistency{true};
  PredictionReachabilityConfig prediction_cfg{};
  RoadCorridorBuildConfig2D corridor_cfg{};
  TruckValidatorTolerance validator_tol{};
  ContingencyCostWeights cost_weights{};

  bool isValid() const {
    return isFiniteScalar(dt_sec) && dt_sec > 0.0 && isFiniteScalar(cruise_speed_mps) &&
           cruise_speed_mps >= 0.0 && isFiniteScalar(mrm_decel_mps2) && mrm_decel_mps2 > 0.0 &&
           primary_branch_index >= 0 && isFiniteScalar(backend_timeout_ms) &&
           backend_timeout_ms > 0.0 && prediction_cfg.isValid() && corridor_cfg.isValid() &&
           cost_weights.isValid();
  }
};

// 有限 Contingency 规划器输入场景打包
struct ContingencyPlanRequest {
  TruckState2D initial_state{};
  TruckControl2D initial_control{};
  TruckParameters truck_params{};
  TruckDynamicLimits dynamic_limits{};
  ReferenceLine2D ref_line{};
  std::vector<RoadTopologyBranch> branches;
  std::vector<StaticRoadObstacle2D> static_obstacles;
  ActorPredictionSet prediction_set{};
  TimeLayerGrid time_grid{};
  // 可选自定义候选列表；为空时由 ContingencyPlanner::buildDefaultCandidates 自动生成
  std::vector<ContingencyCandidateSpec> candidates;
};

// 有限 Contingency 规划器完整输出与审计日志
struct ContingencyPlanResult {
  StatusCode status{StatusCode::kOk};
  bool used_mrm_fallback{false};
  bool mrm_fully_certified{false};
  int selected_candidate_index{-1};
  ContingencyStrategy selected_strategy{ContingencyStrategy::kKeepCruise};
  TruckTrajectory2D selected_trajectory{};
  TruckValidationReport selected_validation_report{};
  std::vector<CandidateEvaluation> evaluations;
  std::vector<ActorLayerDecision> prediction_decisions;
  std::string mrm_reason;
  std::string diagnostic;
};

}  // namespace sando_core
