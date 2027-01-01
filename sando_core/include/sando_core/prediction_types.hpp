#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

enum class ActorClass : int {
  kVehicle = 0,
  kTruck = 1,
  kCyclist = 2,
  kPedestrian = 3,
  kUnknown = 4,
};

enum class FallbackReason : int {
  kNone = 0,                    // 预测有效，使用校准后的模式 Occupancy Tube
  kMissingModes = 1,            // 无模式或无超过硬安全下限的可信模式
  kStalePrediction = 2,         // 预测时间戳过期或超前于参考时刻
  kLowConfidence = 3,           // 整体预测置信度低于阈值
  kOccludedOrTrackLost = 4,     // 遮挡、丢轨或 track_age 不足
  kInsufficientHorizon = 5,     // 该时间层超出模式轨迹有效覆盖时域
  kUncalibratedCovariance = 6,  // 协方差未校准且未提供显式确定性误差界
};

inline const char* fallbackReasonToString(FallbackReason reason) {
  switch (reason) {
    case FallbackReason::kNone:
      return "kNone";
    case FallbackReason::kMissingModes:
      return "kMissingModes";
    case FallbackReason::kStalePrediction:
      return "kStalePrediction";
    case FallbackReason::kLowConfidence:
      return "kLowConfidence";
    case FallbackReason::kOccludedOrTrackLost:
      return "kOccludedOrTrackLost";
    case FallbackReason::kInsufficientHorizon:
      return "kInsufficientHorizon";
    case FallbackReason::kUncalibratedCovariance:
      return "kUncalibratedCovariance";
  }
  return "kUnknown";
}

// 四类误差显式分离建模（定位 / 预测下界 / 自车执行跟踪 / 通信与感知延迟）
struct PredictionErrorBudget2D {
  double localization_error_m{0.0};      // [m] 定位误差上界
  double prediction_floor_error_m{0.0};  // [m] 预测误差确定性下界
  double ego_tracking_error_m{0.0};      // [m] 执行跟踪误差上界
  double communication_delay_sec{0.0};   // [s] 通信延迟
  double perception_delay_sec{0.0};      // [s] 感知与预测流水线延迟

  bool isValid() const {
    return isFiniteScalar(localization_error_m) && localization_error_m >= 0.0 &&
           isFiniteScalar(prediction_floor_error_m) && prediction_floor_error_m >= 0.0 &&
           isFiniteScalar(ego_tracking_error_m) && ego_tracking_error_m >= 0.0 &&
           isFiniteScalar(communication_delay_sec) && communication_delay_sec >= 0.0 &&
           isFiniteScalar(perception_delay_sec) && perception_delay_sec >= 0.0;
  }

  double baseAdditivePositionErrorM() const {
    return localization_error_m + ego_tracking_error_m;
  }

  double totalDelaySec() const { return communication_delay_sec + perception_delay_sec; }
};

struct PredictedWaypoint2D {
  double t_sec{0.0};
  Eigen::Vector2d pos{Eigen::Vector2d::Zero()};
  double heading_rad{0.0};
  Eigen::Matrix2d cov_2x2{Eigen::Matrix2d::Zero()};  // 仅在 covariance_calibrated==true 时允许消费
  double explicit_error_lon_m{0.0};                  // [m] 显式确定性纵向误差界（>= 0）
  double explicit_error_lat_m{0.0};                  // [m] 显式确定性横向误差界（>= 0）

  bool isValid() const {
    return isFiniteScalar(t_sec) && isFiniteVec2(pos) && isFiniteScalar(heading_rad) &&
           std::isfinite(cov_2x2(0, 0)) && std::isfinite(cov_2x2(0, 1)) &&
           std::isfinite(cov_2x2(1, 0)) && std::isfinite(cov_2x2(1, 1)) &&
           isFiniteScalar(explicit_error_lon_m) && explicit_error_lon_m >= 0.0 &&
           isFiniteScalar(explicit_error_lat_m) && explicit_error_lat_m >= 0.0;
  }
};

struct PredictedMode2D {
  int mode_id{0};
  std::string label{"nominal"};
  double probability{1.0};               // [0, 1]，仅用于软决策排序与极低噪声截断，不降低硬安全
  bool covariance_calibrated{false};     // 必须显式标定为 true 才允许将 cov_2x2 转入硬安全边界
  double chi2_scale_sigma{3.408};        // 2D 99.7% 置信椭球 sqrt(chi2_2(0.997)) ~= 3.408
  std::vector<PredictedWaypoint2D> waypoints;

  bool isValid() const {
    if (!isFiniteScalar(probability) || probability < 0.0 || probability > 1.0 + 1e-9 ||
        !isFiniteScalar(chi2_scale_sigma) || chi2_scale_sigma < 0.0 || waypoints.size() < 2) {
      return false;
    }
    for (size_t i = 0; i < waypoints.size(); ++i) {
      if (!waypoints[i].isValid()) {
        return false;
      }
      if (i > 0 && waypoints[i].t_sec <= waypoints[i - 1].t_sec) {
        return false;
      }
    }
    return true;
  }
};

struct ActorPrediction2D {
  int track_id{0};
  ActorClass actor_class{ActorClass::kVehicle};
  double state_stamp_sec{0.0};
  double prediction_stamp_sec{0.0};
  Eigen::Vector2d center_m{Eigen::Vector2d::Zero()};
  double heading_rad{0.0};
  Eigen::Vector2d vel_mps{Eigen::Vector2d::Zero()};
  double half_length_m{2.4};
  double half_width_m{1.0};
  std::string source{"neural_predictor"};
  double confidence{1.0};                // [0, 1]
  double track_age_sec{1.0};             // [s]
  bool is_occluded{false};
  bool is_track_lost{false};

  // 安全兜底动力学上界（用于预测失效或超预测时域时的保守可达集）
  double fallback_v_lon_max_mps{25.0};
  double fallback_v_lat_max_mps{3.0};
  double fallback_a_lon_max_mps2{5.0};
  double fallback_a_lat_max_mps2{3.0};

  PredictionErrorBudget2D error_budget{};
  std::vector<PredictedMode2D> modes;

  bool isValid() const {
    return isFiniteScalar(state_stamp_sec) && isFiniteScalar(prediction_stamp_sec) &&
           isFiniteVec2(center_m) && isFiniteScalar(heading_rad) && isFiniteVec2(vel_mps) &&
           isFiniteScalar(half_length_m) && half_length_m > 0.0 &&
           isFiniteScalar(half_width_m) && half_width_m > 0.0 &&
           isFiniteScalar(confidence) && confidence >= 0.0 && confidence <= 1.0 + 1e-9 &&
           isFiniteScalar(track_age_sec) && track_age_sec >= 0.0 &&
           isFiniteScalar(fallback_v_lon_max_mps) && fallback_v_lon_max_mps >= 0.0 &&
           isFiniteScalar(fallback_v_lat_max_mps) && fallback_v_lat_max_mps >= 0.0 &&
           isFiniteScalar(fallback_a_lon_max_mps2) && fallback_a_lon_max_mps2 > 0.0 &&
           isFiniteScalar(fallback_a_lat_max_mps2) && fallback_a_lat_max_mps2 > 0.0 &&
           error_budget.isValid();
  }
};

struct ActorPredictionSet {
  double t_ref_sec{0.0};
  std::vector<ActorPrediction2D> actors;

  bool isValid() const {
    if (!isFiniteScalar(t_ref_sec)) {
      return false;
    }
    for (const auto& actor : actors) {
      if (!actor.isValid()) {
        return false;
      }
    }
    return true;
  }
};

// 每个障碍物在每个时间层的可审计退化与模式选择记录
struct ActorLayerDecision {
  int track_id{0};
  int layer_index{0};
  bool used_fallback{false};
  FallbackReason fallback_reason{FallbackReason::kNone};
  std::vector<int> active_mode_ids;
};

enum class PredictionCorridorMode : int {
  kRobustUnion = 0,  // 全部可信模式 + 退化可达集并集 -> 单条鲁棒硬安全走廊
  kModeWise = 1,     // 围绕目标交互主体的每个可信模式 -> 条件分支走廊集合
};

struct ModeConditionedCorridor2D {
  int focus_actor_track_id{-1};
  int mode_id{-1};
  std::string mode_label;
  double raw_probability{1.0};  // 仅用于软决策排序，不放宽硬安全约束
  bool used_fallback{false};
  FallbackReason fallback_reason{FallbackReason::kNone};
  StatusCode status{StatusCode::kOk};
  TimeLayeredRoadCorridor2D corridor{};
  std::vector<RoadReachabilitySet2D> dynamic_sets;
};

}  // namespace sando_core
