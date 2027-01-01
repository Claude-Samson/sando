#include "sando_core/road_validator_2d.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <utility>

namespace sando_core {
namespace {

double computeNormViolation2D(const Eigen::Vector2d& v, double limit, DynamicNormType norm_type) {
  if (!isFiniteVec2(v) || !isFiniteScalar(limit) || limit <= 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  switch (norm_type) {
    case DynamicNormType::kLinf:
      return v.cwiseAbs().maxCoeff() - limit;
    case DynamicNormType::kL1:
      return (std::abs(v.x()) + std::abs(v.y())) - limit;
    case DynamicNormType::kL2:
      return v.norm() - limit;
  }
  return std::numeric_limits<double>::infinity();
}

// 周期角区间 [h_min, h_max] 的违背量（rad，<= 0 表示在区间内）
double headingIntervalViolation(double heading_rad, double h_min, double h_max) {
  const double half = 0.5 * (h_max - h_min);
  const double center = 0.5 * (h_min + h_max);
  const double diff = std::abs(wrapAnglePi(heading_rad - center));
  return diff - half;
}

std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> buildCurbEdges(
    const ReferenceLine2D& ref_line) {
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> edges;
  const auto left = ref_line.leftBoundaryPolyline();
  const auto right = ref_line.rightBoundaryPolyline();
  for (size_t i = 0; i + 1 < left.size(); ++i) {
    edges.emplace_back(left[i], left[i + 1]);
  }
  for (size_t i = 0; i + 1 < right.size(); ++i) {
    edges.emplace_back(right[i], right[i + 1]);
  }
  return edges;
}

}  // namespace

RoadValidationReport2D RoadSafetyValidator2D::validateRoadCorridor(
    const TimeLayeredRoadCorridor2D& corridor,
    double tol) const {
  RoadValidationReport2D report;
  if (!corridor.time_grid.isValid() || corridor.raw_layers.empty() ||
      corridor.raw_layers.size() != corridor.ego_ref_layers.size()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 道路走廊时间网格非法或 raw/ego_ref 层数不匹配";
    return report;
  }
  if (corridor.mode == CorridorMode::kTimeLayeredDynamic &&
      corridor.raw_layers.size() != corridor.time_grid.layer_end_sec.size()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 动态时间分层走廊层数与 TimeLayerGrid 不匹配";
    return report;
  }
  if (corridor.mode != CorridorMode::kTimeLayeredDynamic && corridor.raw_layers.size() != 1) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 静态/最坏情况走廊必须仅包含 1 层";
    return report;
  }

  for (size_t n = 0; n < corridor.ego_ref_layers.size(); ++n) {
    if (corridor.raw_layers[n].size() != corridor.ego_ref_layers[n].size() ||
        corridor.raw_layers[n].size() != corridor.segment_heading_min_rad.size() ||
        corridor.raw_layers[n].size() != corridor.segment_heading_max_rad.size()) {
      report.status = StatusCode::kInvalidInput;
      report.worst_segment_index = static_cast<int>(n);
      report.diagnostic = "2D 走廊空间分段数与航向区间长度不一致";
      return report;
    }

    bool has_valid_pair = false;
    for (size_t p = 0; p < corridor.ego_ref_layers[n].size(); ++p) {
      if (corridor.raw_layers[n][p].isValid() &&
          corridor.raw_layers[n][p].isNonEmpty(nullptr, tol) &&
          corridor.ego_ref_layers[n][p].isValid() &&
          corridor.ego_ref_layers[n][p].isNonEmpty(nullptr, tol)) {
        has_valid_pair = true;
        break;
      }
    }
    if (!has_valid_pair) {
      report.status = StatusCode::kEmptyCorridor;
      report.worst_segment_index = static_cast<int>(n);
      report.diagnostic = "2D 道路走廊第 " + std::to_string(n) + " 层无满足整车包络的非空多面体";
      return report;
    }
  }

  if (corridor.mode == CorridorMode::kTimeLayeredDynamic) {
    for (size_t n = 0; n + 1 < corridor.ego_ref_layers.size(); ++n) {
      bool connected = false;
      for (const auto& poly_a : corridor.ego_ref_layers[n]) {
        if (!poly_a.isValid()) continue;
        for (const auto& poly_b : corridor.ego_ref_layers[n + 1]) {
          if (!poly_b.isValid()) continue;
          if (HalfspacePolytope2D::intersects(poly_a, poly_b, nullptr, tol)) {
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
        report.diagnostic = "2D 道路走廊时间层 " + std::to_string(n) + " 与 " +
                            std::to_string(n + 1) + " 不连通";
        return report;
      }
    }
  }

  report.status = StatusCode::kOk;
  report.diagnostic = "road corridor valid";
  return report;
}

RoadValidationReport2D RoadSafetyValidator2D::validateRoadTrajectory(
    const PiecewiseCubicTrajectory2D& traj,
    const TimeLayeredRoadCorridor2D& corridor,
    const ReferenceLine2D& ref_line,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
    const ConvexPolygon2D& ego_footprint_local,
    const DynamicLimits2D& limits,
    ControlPointBasis basis,
    double sample_dt,
    const ValidatorTolerance& tol) const {
  RoadValidationReport2D report;
  if (!traj.isValid() || !ref_line.isValid() || !ego_footprint_local.isValid() ||
      !limits.isValid() || !isFiniteScalar(sample_dt) || sample_dt <= 0.0) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 轨迹、参考线、自车包络、动力学上限或采样步长非法";
    return report;
  }

  RoadValidationReport2D corr_report = validateRoadCorridor(corridor, tol.corridor_tol);
  if (corr_report.status != StatusCode::kOk) {
    return corr_report;
  }

  const size_t num_segs = traj.segments.size();
  if (num_segs != corridor.time_grid.layer_end_sec.size()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 轨迹段数与走廊时间层网格不匹配";
    return report;
  }
  if (std::abs(traj.t_start_sec - corridor.time_grid.t_start_sec) > tol.continuity_tol) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 轨迹起点时间与 TimeLayerGrid::t_start_sec 未对齐";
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
  if (!dynamic_sets.empty() && dynamic_sets.size() != 1 && dynamic_sets.size() != num_segs) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "2D 动态可达集层数与轨迹段数不匹配";
    return report;
  }

  const auto curb_edges = buildCurbEdges(ref_line);

  report.max_ref_corridor_violation = -std::numeric_limits<double>::infinity();
  report.max_footprint_corridor_violation = -std::numeric_limits<double>::infinity();
  report.max_heading_interval_violation = -std::numeric_limits<double>::infinity();
  report.max_velocity_violation = -std::numeric_limits<double>::infinity();
  report.max_accel_violation = -std::numeric_limits<double>::infinity();
  report.max_jerk_violation = -std::numeric_limits<double>::infinity();
  report.max_continuity_violation = 0.0;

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

  double last_heading = traj.initial_heading_rad;
  for (size_t n = 0; n < num_segs; ++n) {
    const auto& seg = traj.segments[n];
    const double seg_t0 = corridor.time_grid.layerStartSec(static_cast<int>(n));
    const int layer_idx = corridor.mappedLayerIndex(static_cast<int>(n));
    const auto& ego_polys = corridor.ego_ref_layers[static_cast<size_t>(layer_idx)];
    const auto& raw_polys = corridor.raw_layers[static_cast<size_t>(layer_idx)];

    // 1. 连续时间控制点证书（Bézier 或 MINVO）校验参考点配置空间走廊 ego_ref_layers
    const Eigen::Matrix<double, 2, 4> pos_cps = seg.positionControlPoints(basis);
    int selected_poly = -1;
    double best_cp_viol = std::numeric_limits<double>::infinity();

    if (!traj.assigned_polytope_indices.empty()) {
      const int idx = traj.assigned_polytope_indices[n];
      if (idx < 0 || idx >= static_cast<int>(ego_polys.size()) ||
          !ego_polys[static_cast<size_t>(idx)].isValid()) {
        report.status = StatusCode::kInvalidInput;
        report.worst_segment_index = static_cast<int>(n);
        report.diagnostic = "assigned_polytope_indices 越界或指向空多面体";
        return report;
      }
      selected_poly = idx;
      best_cp_viol = -std::numeric_limits<double>::infinity();
      for (int k = 0; k < 4; ++k) {
        best_cp_viol =
            std::max(best_cp_viol, ego_polys[static_cast<size_t>(idx)].maxViolation(pos_cps.col(k)));
      }
    } else {
      for (size_t p = 0; p < ego_polys.size(); ++p) {
        if (!ego_polys[p].isValid()) continue;
        double cp_viol = -std::numeric_limits<double>::infinity();
        for (int k = 0; k < 4; ++k) {
          cp_viol = std::max(cp_viol, ego_polys[p].maxViolation(pos_cps.col(k)));
        }
        if (cp_viol < best_cp_viol) {
          best_cp_viol = cp_viol;
          selected_poly = static_cast<int>(p);
        }
      }
    }

    report.max_ref_corridor_violation = std::max(report.max_ref_corridor_violation, best_cp_viol);
    if (selected_poly < 0 || best_cp_viol > tol.corridor_tol) {
      recordViolation(static_cast<int>(n), seg_t0, "2D 轨迹控制点超出整车内缩参考走廊");
    }

    // 2. 动力学控制点检查
    const Eigen::Matrix<double, 2, 3> vel_cps = seg.velocityControlPoints(basis);
    for (int k = 0; k < 3; ++k) {
      const double vv = computeNormViolation2D(vel_cps.col(k), limits.max_vel_mps, limits.norm_type);
      report.max_velocity_violation = std::max(report.max_velocity_violation, vv);
      if (vv > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), seg_t0, "2D 速度控制点超限");
      }
    }
    const Eigen::Matrix<double, 2, 2> acc_cps = seg.accelControlPoints(basis);
    for (int k = 0; k < 2; ++k) {
      const double av =
          computeNormViolation2D(acc_cps.col(k), limits.max_accel_mps2, limits.norm_type);
      report.max_accel_violation = std::max(report.max_accel_violation, av);
      if (av > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), seg_t0, "2D 加速度控制点超限");
      }
    }
    const double jv = computeNormViolation2D(seg.jerk(), limits.max_jerk_mps3, limits.norm_type);
    report.max_jerk_violation = std::max(report.max_jerk_violation, jv);
    if (jv > tol.dynamic_tol) {
      recordViolation(static_cast<int>(n), seg_t0, "2D 加加速度超限");
    }

    // 3. 独立密集采样校验（参考点走廊 + 完整车体多边形走廊 + 路沿与障碍物零穿越）
    const int num_steps = std::max(1, static_cast<int>(std::ceil(seg.dt / sample_dt)));
    for (int s = 0; s <= num_steps; ++s) {
      const double tau = (s == num_steps) ? seg.dt : (seg.dt * static_cast<double>(s) / num_steps);
      const double t_abs = seg_t0 + tau;
      const Eigen::Vector2d p = seg.pos(tau);
      const Eigen::Vector2d v = seg.vel(tau);
      const Eigen::Vector2d a = seg.acc(tau);
      const double psi = seg.headingRad(tau, last_heading);
      last_heading = psi;

      const ConvexPolygon2D world_footprint = ego_footprint_local.transformed(p, psi);

      if (selected_poly >= 0) {
        const size_t sp = static_cast<size_t>(selected_poly);
        const double ref_cv = ego_polys[sp].maxViolation(p);
        report.max_ref_corridor_violation = std::max(report.max_ref_corridor_violation, ref_cv);
        if (ref_cv > tol.corridor_tol) {
          recordViolation(static_cast<int>(n), t_abs, "2D 采样参考点超出内缩走廊");
        }

        const double h_viol = headingIntervalViolation(
            psi, corridor.segment_heading_min_rad[sp], corridor.segment_heading_max_rad[sp]);
        report.max_heading_interval_violation =
            std::max(report.max_heading_interval_violation, h_viol);
        if (h_viol > tol.corridor_tol) {
          recordViolation(static_cast<int>(n), t_abs, "车辆航向超出段认证航向区间");
        }

        const double fp_cv = raw_polys[sp].maxFootprintViolation(world_footprint);
        report.max_footprint_corridor_violation =
            std::max(report.max_footprint_corridor_violation, fp_cv);
        if (fp_cv > tol.corridor_tol) {
          recordViolation(static_cast<int>(n), t_abs, "整车多边形包络超出原始道路走廊");
        }
      }

      // 独立检查整车多边形与道路左右路沿折线零穿越
      for (const auto& edge : curb_edges) {
        if (ConvexPolygon2D::intersectsSegment(world_footprint, edge.first, edge.second,
                                               -tol.obstacle_tol)) {
          report.boundary_collision_detected = true;
          recordViolation(static_cast<int>(n), t_abs, "整车多边形包络穿越道路边界/路沿");
          break;
        }
      }

      // 独立检查整车多边形与静态障碍物零碰撞
      for (const auto& obs : static_obstacles) {
        if (ConvexPolygon2D::intersects(world_footprint, obs.polygon, -tol.obstacle_tol)) {
          report.obstacle_collision_detected = true;
          recordViolation(static_cast<int>(n), t_abs, "整车多边形包络与静态障碍物碰撞");
          break;
        }
      }

      // 独立检查整车多边形与动态障碍物可达多边形零碰撞
      if (!dynamic_sets.empty()) {
        const size_t ds_idx = (dynamic_sets.size() == 1) ? 0 : n;
        for (const auto& obs : dynamic_sets[ds_idx].obstacles) {
          if (ConvexPolygon2D::intersects(world_footprint, obs.polygon, -tol.obstacle_tol)) {
            report.obstacle_collision_detected = true;
            recordViolation(static_cast<int>(n), t_abs, "整车多边形包络与动态障碍物可达集碰撞");
            break;
          }
        }
      }

      const double vv = computeNormViolation2D(v, limits.max_vel_mps, limits.norm_type);
      report.max_velocity_violation = std::max(report.max_velocity_violation, vv);
      if (vv > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), t_abs, "2D 采样速度超限");
      }

      const double av = computeNormViolation2D(a, limits.max_accel_mps2, limits.norm_type);
      report.max_accel_violation = std::max(report.max_accel_violation, av);
      if (av > tol.dynamic_tol) {
        recordViolation(static_cast<int>(n), t_abs, "2D 采样加速度超限");
      }
    }

    // 4. 段间 C^2 连续性
    if (n + 1 < num_segs) {
      const auto& next_seg = traj.segments[n + 1];
      const double pos_gap = (seg.pos(seg.dt) - next_seg.pos(0.0)).norm();
      const double vel_gap = (seg.vel(seg.dt) - next_seg.vel(0.0)).norm();
      const double acc_gap = (seg.acc(seg.dt) - next_seg.acc(0.0)).norm();
      const double max_gap = std::max({pos_gap, vel_gap, acc_gap});
      report.max_continuity_violation = std::max(report.max_continuity_violation, max_gap);
      if (max_gap > tol.continuity_tol) {
        recordViolation(static_cast<int>(n), seg_t0 + seg.dt, "2D 相邻段违反 C^2 连续性");
      }
    }
  }

  report.status = violated ? StatusCode::kTrajectoryViolation : StatusCode::kOk;
  report.diagnostic = violated ? diag.str() : "road trajectory valid";
  return report;
}

}  // namespace sando_core
