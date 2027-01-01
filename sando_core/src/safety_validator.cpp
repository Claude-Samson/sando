#include "sando_core/safety_validator.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <sstream>

namespace sando_core {
namespace {

// 范数违背量（<= 0 满足；> 0 超限，物理量纲与 limits 一致）
double computeNormViolation(const Eigen::Vector3d& vec,
                            const Eigen::Vector3d& limit,
                            DynamicNormType norm_type) {
  if (!isFiniteVec3(vec) || !isFiniteVec3(limit)) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::Vector3d abs_v = vec.cwiseAbs();
  switch (norm_type) {
    case DynamicNormType::kLinf:
      return (abs_v - limit).maxCoeff();
    case DynamicNormType::kL1: {
      const double scale = limit.minCoeff();
      const double ratio_sum = abs_v.x() / limit.x() + abs_v.y() / limit.y() + abs_v.z() / limit.z();
      return (ratio_sum - 1.0) * scale;
    }
    case DynamicNormType::kL2: {
      const double scale = limit.minCoeff();
      const Eigen::Vector3d ratio = abs_v.cwiseQuotient(limit);
      return (ratio.norm() - 1.0) * scale;
    }
  }
  return std::numeric_limits<double>::infinity();
}

}  // namespace

ValidationReport SafetyValidator::validateCorridor(const TimeLayeredCorridor& corridor,
                                                   double tol) const {
  ValidationReport report;
  if (!corridor.time_grid.isValid() || corridor.layers.empty()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "走廊时间网格非法或时间层为空";
    return report;
  }

  if (corridor.mode == CorridorMode::kTimeLayeredDynamic &&
      corridor.layers.size() != corridor.time_grid.layer_end_sec.size()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "动态时间分层走廊层数与 TimeLayerGrid 段数不匹配";
    return report;
  }

  if (corridor.mode != CorridorMode::kTimeLayeredDynamic && corridor.layers.size() != 1) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "静态/最坏情况走廊必须仅包含 1 层空间多面体";
    return report;
  }

  // 检查每层至少包含 1 个有效非空多面体
  for (size_t n = 0; n < corridor.layers.size(); ++n) {
    bool has_non_empty = false;
    for (const auto& poly : corridor.layers[n]) {
      if (poly.isValid() && poly.isNonEmpty(nullptr, tol)) {
        has_non_empty = true;
        break;
      }
    }
    if (!has_non_empty) {
      report.status = StatusCode::kEmptyCorridor;
      report.worst_segment_index = static_cast<int>(n);
      report.diagnostic = "时间层 " + std::to_string(n) + " 不存在非空可行多面体";
      return report;
    }
  }

  // 对时间分层走廊，精确校验相邻时间层 (n, n+1) 至少存在一对相交多面体
  if (corridor.mode == CorridorMode::kTimeLayeredDynamic) {
    for (size_t n = 0; n + 1 < corridor.layers.size(); ++n) {
      bool connected = false;
      for (const auto& poly_a : corridor.layers[n]) {
        if (!poly_a.isValid()) continue;
        for (const auto& poly_b : corridor.layers[n + 1]) {
          if (!poly_b.isValid()) continue;
          if (HalfspacePolytope3D::intersects(poly_a, poly_b, nullptr, tol)) {
            connected = true;
            break;
          }
        }
        if (connected) break;
      }
      if (!connected) {
        report.status = StatusCode::kDisconnectedCorridor;
        report.worst_segment_index = static_cast<int>(n);
        report.worst_time_sec = corridor.time_grid.layerEndSec(static_cast<int>(n));
        report.diagnostic = "时间层 " + std::to_string(n) + " 与 " + std::to_string(n + 1) +
                            " 之间不存在非空走廊交集";
        return report;
      }
    }
  }

  report.status = StatusCode::kOk;
  report.diagnostic = "corridor valid";
  return report;
}

ValidationReport SafetyValidator::validateTrajectory(
    const PiecewiseCubicTrajectory3D& traj,
    const TimeLayeredCorridor& corridor,
    const std::vector<ReachabilitySet>& reach_sets,
    const DynamicLimits3D& limits,
    ControlPointBasis basis,
    double sample_dt,
    const ValidatorTolerance& tol) const {
  ValidationReport report;
  if (!traj.isValid() || !limits.isValid() || !isFiniteScalar(sample_dt) || sample_dt <= 0.0) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "轨迹、动力学上限或采样步长非法";
    return report;
  }

  // 先校验走廊本身
  ValidationReport corr_report = validateCorridor(corridor, tol.corridor_tol);
  if (corr_report.status != StatusCode::kOk) {
    return corr_report;
  }

  const size_t num_segs = traj.segments.size();
  if (num_segs != corridor.time_grid.layer_end_sec.size()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "轨迹段数与走廊时间层网格不匹配";
    return report;
  }
  if (std::abs(traj.t_start_sec - corridor.time_grid.t_start_sec) > tol.continuity_tol) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "轨迹起点时间戳与 TimeLayerGrid::t_start_sec 未对齐";
    return report;
  }
  for (size_t n = 0; n < num_segs; ++n) {
    const double expected_dt = corridor.time_grid.layerDurationSec(static_cast<int>(n));
    if (std::abs(traj.segments[n].dt - expected_dt) > tol.continuity_tol) {
      report.status = StatusCode::kInvalidInput;
      report.worst_segment_index = static_cast<int>(n);
      report.diagnostic = "第 " + std::to_string(n) + " 段时长与 TimeLayerGrid 不一致";
      return report;
    }
  }
  if (!reach_sets.empty() && reach_sets.size() != 1 && reach_sets.size() != num_segs) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "ReachabilitySet 层数与轨迹段数不匹配";
    return report;
  }

  report.max_corridor_violation = -std::numeric_limits<double>::infinity();
  report.max_velocity_violation = -std::numeric_limits<double>::infinity();
  report.max_accel_violation = -std::numeric_limits<double>::infinity();
  report.max_jerk_violation = -std::numeric_limits<double>::infinity();
  report.max_continuity_violation = 0.0;
  report.max_obstacle_intrusion = -std::numeric_limits<double>::infinity();

  bool violated = false;
  std::ostringstream diag;

  auto recordViolation = [&](int seg_idx, double t_abs, const std::string& reason) {
    if (!violated) {
      violated = true;
      report.worst_segment_index = seg_idx;
      report.worst_time_sec = t_abs;
      diag << reason;
    }
  };

  for (size_t n = 0; n < num_segs; ++n) {
    const auto& seg = traj.segments[n];
    const double seg_t0 = corridor.time_grid.layerStartSec(static_cast<int>(n));
    const int layer_idx = corridor.mappedLayerIndex(static_cast<int>(n));
    const auto& layer_polys = corridor.layers[static_cast<size_t>(layer_idx)];

    // 1. 走廊包含检查（控制点凸包证书 + 密集采样）
    const Eigen::Matrix<double, 3, 4> pos_cps = seg.positionControlPoints(basis);
    int selected_poly = -1;
    double best_cp_viol = std::numeric_limits<double>::infinity();

    if (!traj.assigned_polytope_indices.empty()) {
      const int idx = traj.assigned_polytope_indices[n];
      if (idx < 0 || idx >= static_cast<int>(layer_polys.size()) ||
          !layer_polys[static_cast<size_t>(idx)].isValid()) {
        report.status = StatusCode::kInvalidInput;
        report.worst_segment_index = static_cast<int>(n);
        report.diagnostic = "assigned_polytope_indices 越界或指向空多面体";
        return report;
      }
      selected_poly = idx;
      best_cp_viol = -std::numeric_limits<double>::infinity();
      for (int k = 0; k < 4; ++k) {
        best_cp_viol =
            std::max(best_cp_viol, layer_polys[static_cast<size_t>(idx)].maxViolation(pos_cps.col(k)));
      }
    } else {
      for (size_t p = 0; p < layer_polys.size(); ++p) {
        if (!layer_polys[p].isValid()) continue;
        double cp_viol = -std::numeric_limits<double>::infinity();
        for (int k = 0; k < 4; ++k) {
          cp_viol = std::max(cp_viol, layer_polys[p].maxViolation(pos_cps.col(k)));
        }
        if (cp_viol < best_cp_viol) {
          best_cp_viol = cp_viol;
          selected_poly = static_cast<int>(p);
        }
      }
    }

    report.max_corridor_violation = std::max(report.max_corridor_violation, best_cp_viol);
    if (selected_poly < 0 || best_cp_viol > tol.corridor_tol) {
      recordViolation(static_cast<int>(n), seg_t0, "段控制点超出安全走廊凸包");
    }

    // 2. 动力学控制点检查（速度 3 点、加速度 2 点、常数 jerk）
    const Eigen::Matrix<double, 3, 3> vel_cps = seg.velocityControlPoints(basis);
    for (int k = 0; k < 3; ++k) {
      const double vv = computeNormViolation(vel_cps.col(k), limits.max_vel_mps, limits.norm_type);
      report.max_velocity_violation = std::max(report.max_velocity_violation, vv);
      if (vv > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), seg_t0, "速度控制点超限");
      }
    }
    const Eigen::Matrix<double, 3, 2> acc_cps = seg.accelControlPoints(basis);
    for (int k = 0; k < 2; ++k) {
      const double av = computeNormViolation(acc_cps.col(k), limits.max_accel_mps2, limits.norm_type);
      report.max_accel_violation = std::max(report.max_accel_violation, av);
      if (av > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), seg_t0, "加速度控制点超限");
      }
    }
    const double jv = computeNormViolation(seg.jerk(), limits.max_jerk_mps3, limits.norm_type);
    report.max_jerk_violation = std::max(report.max_jerk_violation, jv);
    if (jv > tol.dynamic_tol) {
      recordViolation(static_cast<int>(n), seg_t0, "加加速度超限");
    }

    // 3. 密集采样校验（走廊 + 动力学 + 可达盒侵入）
    const int num_steps = std::max(1, static_cast<int>(std::ceil(seg.dt / sample_dt)));
    for (int s = 0; s <= num_steps; ++s) {
      const double tau = (s == num_steps) ? seg.dt : (seg.dt * static_cast<double>(s) / num_steps);
      const double t_abs = seg_t0 + tau;
      const Eigen::Vector3d p = seg.pos(tau);
      const Eigen::Vector3d v = seg.vel(tau);
      const Eigen::Vector3d a = seg.acc(tau);

      if (selected_poly >= 0) {
        const double cv = layer_polys[static_cast<size_t>(selected_poly)].maxViolation(p);
        report.max_corridor_violation = std::max(report.max_corridor_violation, cv);
        if (cv > tol.corridor_tol) {
          recordViolation(static_cast<int>(n), t_abs, "采样点超出安全走廊");
        }
      }

      const double vv = computeNormViolation(v, limits.max_vel_mps, limits.norm_type);
      report.max_velocity_violation = std::max(report.max_velocity_violation, vv);
      if (vv > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), t_abs, "采样速度超限");
      }

      const double av = computeNormViolation(a, limits.max_accel_mps2, limits.norm_type);
      report.max_accel_violation = std::max(report.max_accel_violation, av);
      if (av > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), t_abs, "采样加速度超限");
      }

      if (!reach_sets.empty()) {
        const size_t rs_idx = (reach_sets.size() == 1) ? 0 : n;
        for (const auto& box : reach_sets[rs_idx].obstacle_boxes) {
          const double intrusion = -box.signedDistanceToPoint(p);
          report.max_obstacle_intrusion = std::max(report.max_obstacle_intrusion, intrusion);
          if (intrusion > tol.obstacle_tol) {
            recordViolation(static_cast<int>(n), t_abs, "采样点侵入障碍物可达盒");
          }
        }
      }
    }

    // 4. 相邻段 C^2 连续性校验
    if (n + 1 < num_segs) {
      const auto& next_seg = traj.segments[n + 1];
      const double pos_gap = (seg.pos(seg.dt) - next_seg.pos(0.0)).norm();
      const double vel_gap = (seg.vel(seg.dt) - next_seg.vel(0.0)).norm();
      const double acc_gap = (seg.acc(seg.dt) - next_seg.acc(0.0)).norm();
      const double max_gap = std::max({pos_gap, vel_gap, acc_gap});
      report.max_continuity_violation = std::max(report.max_continuity_violation, max_gap);
      if (max_gap > tol.continuity_tol) {
        recordViolation(static_cast<int>(n), seg_t0 + seg.dt, "相邻段违反 C^2 连续性");
      }
    }
  }

  if (reach_sets.empty()) {
    report.max_obstacle_intrusion = 0.0;
  }

  report.status = violated ? StatusCode::kTrajectoryViolation : StatusCode::kOk;
  report.diagnostic = violated ? diag.str() : "trajectory valid";
  return report;
}

}  // namespace sando_core
