#pragma once

#include <Eigen/Core>
#include <cmath>
#include <string>
#include <vector>

namespace sando_core {

enum class StatusCode : int {
  kOk = 0,
  kInvalidInput = 1,          // NaN / Inf / 负尺寸 / 空点集 / 非单调时间轴
  kInvalidConfig = 2,         // 非法参数（如 num_segments == 0 或 dt <= 0）
  kEmptyCorridor = 3,         // 至少一个时间层无任何非空可行多面体
  kDisconnectedCorridor = 4,  // 相邻时间层走廊不存在非空交集
  kTrajectoryViolation = 5,   // 轨迹违反走廊半空间或动力学边界
  kStalePrediction = 6,       // 障碍物输入超过最大容忍过期时间
  kSolverTimeout = 7,
  kSolverInfeasible = 8,
  kNotImplemented = 9,
};

inline const char* statusCodeToString(StatusCode code) {
  switch (code) {
    case StatusCode::kOk:
      return "kOk";
    case StatusCode::kInvalidInput:
      return "kInvalidInput";
    case StatusCode::kInvalidConfig:
      return "kInvalidConfig";
    case StatusCode::kEmptyCorridor:
      return "kEmptyCorridor";
    case StatusCode::kDisconnectedCorridor:
      return "kDisconnectedCorridor";
    case StatusCode::kTrajectoryViolation:
      return "kTrajectoryViolation";
    case StatusCode::kStalePrediction:
      return "kStalePrediction";
    case StatusCode::kSolverTimeout:
      return "kSolverTimeout";
    case StatusCode::kSolverInfeasible:
      return "kSolverInfeasible";
    case StatusCode::kNotImplemented:
      return "kNotImplemented";
  }
  return "kUnknown";
}

inline bool isFiniteScalar(double v) { return std::isfinite(v); }

inline bool isFiniteVec3(const Eigen::Vector3d& v) {
  return std::isfinite(v.x()) && std::isfinite(v.y()) && std::isfinite(v.z());
}

inline bool isNonNegativeFiniteVec3(const Eigen::Vector3d& v) {
  return isFiniteVec3(v) && v.x() >= 0.0 && v.y() >= 0.0 && v.z() >= 0.0;
}

// 唯一时间真值源：走廊生成、可达集外推与轨迹求解器共享同一时间网格
struct TimeLayerGrid {
  double t_ref_sec{0.0};             // 规划参考时刻 t_now
  double t_start_sec{0.0};           // 轨迹实际起点时刻 A_time (>= t_ref_sec)
  std::vector<double> layer_end_sec; // 严格递增，size == N，layer_end_sec[0] > t_start_sec

  bool isValid() const {
    if (!isFiniteScalar(t_ref_sec) || !isFiniteScalar(t_start_sec)) {
      return false;
    }
    if (t_start_sec < t_ref_sec || layer_end_sec.empty()) {
      return false;
    }
    double prev = t_start_sec;
    for (double t_end : layer_end_sec) {
      if (!isFiniteScalar(t_end) || t_end <= prev) {
        return false;
      }
      prev = t_end;
    }
    return true;
  }

  double layerStartSec(int layer_idx) const {
    return (layer_idx == 0) ? t_start_sec : layer_end_sec[static_cast<size_t>(layer_idx - 1)];
  }

  double layerEndSec(int layer_idx) const {
    return layer_end_sec[static_cast<size_t>(layer_idx)];
  }

  double layerDurationSec(int layer_idx) const {
    return layerEndSec(layer_idx) - layerStartSec(layer_idx);
  }
};

// 显式分项不确定性预算（禁止混入未校准协方差）
struct UncertaintyBudget {
  Eigen::Vector3d localization_error_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tracking_error_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d prediction_error_m{Eigen::Vector3d::Zero()};
  double communication_delay_sec{0.0};
  double perception_delay_sec{0.0};

  bool isValid() const {
    return isNonNegativeFiniteVec3(localization_error_m) &&
           isNonNegativeFiniteVec3(tracking_error_m) &&
           isNonNegativeFiniteVec3(prediction_error_m) &&
           isFiniteScalar(communication_delay_sec) && communication_delay_sec >= 0.0 &&
           isFiniteScalar(perception_delay_sec) && perception_delay_sec >= 0.0;
  }

  Eigen::Vector3d totalPositionErrorM() const {
    return localization_error_m + tracking_error_m + prediction_error_m;
  }

  double totalDelaySec() const { return communication_delay_sec + perception_delay_sec; }
};

// 各向异性速度上界（支持论文 per-axis 假设与 L_2 球保守上界）
struct VelocityBound3D {
  Eigen::Vector3d max_abs_vel_mps{Eigen::Vector3d::Zero()};
  bool use_l2_ball{false};  // false: L_inf per-axis 盒; true: 以 maxCoeff 为半径的 L_2 球外包络

  bool isValid() const { return isNonNegativeFiniteVec3(max_abs_vel_mps); }
};

struct DynamicObstacle {
  int id{0};
  double stamp_sec{0.0};
  Eigen::Vector3d position_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d half_extents_m{Eigen::Vector3d::Zero()};  // 仅障碍物自身半尺寸，不混入自车尺寸
  VelocityBound3D vel_bound{};
  UncertaintyBudget uncertainty{};

  bool isValid() const {
    return isFiniteScalar(stamp_sec) && isFiniteVec3(position_m) &&
           isNonNegativeFiniteVec3(half_extents_m) && vel_bound.isValid() && uncertainty.isValid();
  }
};

struct EgoEnvelope3D {
  Eigen::Vector3d half_extents_m{Eigen::Vector3d::Zero()};

  bool isValid() const { return isNonNegativeFiniteVec3(half_extents_m); }
};

// 保守连续外包络：轴对齐障碍物盒（即使速度/误差均为 0，仍保留障碍物与自车本体）
struct InflatedObstacleBox {
  int obstacle_id{0};
  Eigen::Vector3d min_corner_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d max_corner_m{Eigen::Vector3d::Zero()};

  bool isValid() const {
    return isFiniteVec3(min_corner_m) && isFiniteVec3(max_corner_m) &&
           min_corner_m.x() <= max_corner_m.x() && min_corner_m.y() <= max_corner_m.y() &&
           min_corner_m.z() <= max_corner_m.z();
  }

  bool contains(const Eigen::Vector3d& p, double tol = 0.0) const {
    return p.x() >= min_corner_m.x() - tol && p.x() <= max_corner_m.x() + tol &&
           p.y() >= min_corner_m.y() - tol && p.y() <= max_corner_m.y() + tol &&
           p.z() >= min_corner_m.z() - tol && p.z() <= max_corner_m.z() + tol;
  }

  double signedDistanceToPoint(const Eigen::Vector3d& p) const {
    Eigen::Vector3d d_low = min_corner_m - p;
    Eigen::Vector3d d_high = p - max_corner_m;
    Eigen::Vector3d outside = d_low.cwiseMax(d_high).cwiseMax(0.0);
    if (outside.squaredNorm() > 0.0) {
      return outside.norm();
    }
    // 点在盒内：返回到最近表面的负距离
    Eigen::Vector3d inside_depth = (p - min_corner_m).cwiseMin(max_corner_m - p);
    return -inside_depth.minCoeff();
  }
};

struct ReachabilitySet {
  int layer_index{0};
  double t_start_sec{0.0};
  double t_end_sec{0.0};
  std::vector<InflatedObstacleBox> obstacle_boxes;
};

struct ValidationReport {
  StatusCode status{StatusCode::kOk};
  double max_corridor_violation{0.0};   // <= 0 表示满足 Ax <= b
  double max_velocity_violation{0.0};   // <= 0 表示满足速度界
  double max_accel_violation{0.0};      // <= 0 表示满足加速度界
  double max_jerk_violation{0.0};       // <= 0 表示满足加加速度界
  double max_continuity_violation{0.0}; // <= 0 表示满足 C^2 连续性
  double max_obstacle_intrusion{0.0};   // <= 0 表示未侵入障碍物可达盒
  int worst_segment_index{-1};
  double worst_time_sec{0.0};
  std::string diagnostic;
};

}  // namespace sando_core
