#include "sando_core/truck_validator.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <sstream>
#include <utility>

#include "sando_core/road_validator_2d.hpp"

namespace sando_core {
namespace {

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

int findTimeLayerIndex(const TimeLayerGrid& grid, double t_sec, double tol) {
  if (t_sec < grid.t_start_sec - tol || t_sec > grid.layer_end_sec.back() + tol) {
    return -1;
  }
  for (size_t n = 0; n < grid.layer_end_sec.size(); ++n) {
    if (t_sec <= grid.layer_end_sec[n] + tol || n + 1 == grid.layer_end_sec.size()) {
      return static_cast<int>(n);
    }
  }
  return static_cast<int>(grid.layer_end_sec.size()) - 1;
}

double minFootprintCorridorViolation(const std::vector<HalfspacePolytope2D>& polys,
                                     const ConvexPolygon2D& body) {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& poly : polys) {
    if (!poly.isValid()) continue;
    best = std::min(best, poly.maxFootprintViolation(body));
  }
  return best;
}

bool collidesWithCurbs(const ConvexPolygon2D& body,
                       const std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>>& curbs,
                       double tol) {
  for (const auto& edge : curbs) {
    if (ConvexPolygon2D::intersectsSegment(body, edge.first, edge.second, -tol)) {
      return true;
    }
  }
  return false;
}

bool collidesWithObstacles(const ConvexPolygon2D& body,
                           const std::vector<StaticRoadObstacle2D>& obstacles,
                           double tol) {
  for (const auto& obs : obstacles) {
    if (ConvexPolygon2D::intersects(body, obs.polygon, -tol)) {
      return true;
    }
  }
  return false;
}

}  // namespace

TruckValidationReport TruckSafetyValidator::validateKinematicsAndDynamics(
    const TruckTrajectory2D& traj,
    const TruckParameters& params,
    const TruckDynamicLimits& limits,
    bool check_kinematic_consistency,
    const TruckValidatorTolerance& tol) const {
  TruckValidationReport report;
  if (!traj.isValid() || !params.isValid() || !limits.isValid()) {
    report.status = StatusCode::kInvalidInput;
    report.diagnostic = "卡车轨迹、车辆参数或动力学限制非法";
    return report;
  }

  report.max_speed_violation_mps = -std::numeric_limits<double>::infinity();
  report.max_lon_accel_violation_mps2 = -std::numeric_limits<double>::infinity();
  report.max_jerk_violation_mps3 = -std::numeric_limits<double>::infinity();
  report.max_steer_violation_rad = -std::numeric_limits<double>::infinity();
  report.max_steer_rate_violation_radps = -std::numeric_limits<double>::infinity();
  report.max_steer_accel_violation_radps2 = -std::numeric_limits<double>::infinity();
  report.max_curvature_violation_inv_m = -std::numeric_limits<double>::infinity();
  report.max_yaw_rate_violation_radps = -std::numeric_limits<double>::infinity();
  report.max_lateral_accel_violation_mps2 = -std::numeric_limits<double>::infinity();
  report.max_tire_friction_violation = -std::numeric_limits<double>::infinity();
  report.max_articulation_violation_rad = -std::numeric_limits<double>::infinity();
  report.max_articulation_rate_violation_radps = -std::numeric_limits<double>::infinity();
  report.max_kinematic_residual = 0.0;

  bool violated = false;
  std::ostringstream diag;
  auto record = [&](int idx, double t_sec, const std::string& reason) {
    if (!violated) {
      violated = true;
      report.worst_step_index = idx;
      report.worst_time_sec = t_sec;
      diag << reason;
    }
  };

  for (size_t k = 0; k < traj.points.size(); ++k) {
    const auto& pt = traj.points[k];
    const auto& s = pt.state;
    const auto& u = pt.control;

    const double v_viol = std::max(s.v - limits.max_speed_mps, limits.min_speed_mps - s.v);
    report.max_speed_violation_mps = std::max(report.max_speed_violation_mps, v_viol);
    if (v_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "牵引车速度超出允许范围");
    }

    const double a_viol =
        (u.accel_mps2 >= 0.0) ? (u.accel_mps2 - limits.max_accel_mps2)
                              : (-u.accel_mps2 - limits.max_brake_mps2);
    report.max_lon_accel_violation_mps2 = std::max(report.max_lon_accel_violation_mps2, a_viol);
    if (a_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "纵向加/减速度超限");
    }

    const double steer_viol = std::abs(s.delta) - limits.max_steer_rad;
    report.max_steer_violation_rad = std::max(report.max_steer_violation_rad, steer_viol);
    if (steer_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "前轮转向角超限");
    }

    const double sr_viol = std::abs(u.steer_rate_radps) - limits.max_steer_rate_radps;
    report.max_steer_rate_violation_radps = std::max(report.max_steer_rate_violation_radps, sr_viol);
    if (sr_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "前轮转向角速率超限");
    }

    const double kappa = s.tractorCurvature(params);
    const double k_viol = std::abs(kappa) - limits.max_curvature_inv_m;
    report.max_curvature_violation_inv_m = std::max(report.max_curvature_violation_inv_m, k_viol);
    if (k_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "路径曲率超限");
    }

    const double yaw_rate = s.tractorYawRate(params);
    const double yr_viol = std::abs(yaw_rate) - limits.max_yaw_rate_radps;
    report.max_yaw_rate_violation_radps = std::max(report.max_yaw_rate_violation_radps, yr_viol);
    if (yr_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "牵引车横摆角速率超限");
    }

    const double ay = s.lateralAccel(params);
    const double ay_viol = std::abs(ay) - limits.max_lateral_accel_mps2;
    report.max_lateral_accel_violation_mps2 =
        std::max(report.max_lateral_accel_violation_mps2, ay_viol);
    if (ay_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "横向加速度超出 49 t 防侧翻门限");
    }

    // 轮胎纵横附着椭圆（不对称加/制动极限）+ Kamm 合成加速度圆
    const double a_lon_lim = (u.accel_mps2 >= 0.0) ? limits.max_accel_mps2 : limits.max_brake_mps2;
    const double ellipse_viol =
        std::hypot(u.accel_mps2 / a_lon_lim, ay / limits.max_lateral_accel_mps2) - 1.0;
    const double comb_viol = (std::hypot(u.accel_mps2, ay) - limits.max_combined_accel_mps2) /
                             limits.max_combined_accel_mps2;
    const double friction_viol = std::max(ellipse_viol, comb_viol);
    report.max_tire_friction_violation = std::max(report.max_tire_friction_violation, friction_viol);
    if (friction_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "纵横向合成加速度超出轮胎附着极限");
    }

    const double beta = s.articulationRad();
    const double beta_viol = std::abs(beta) - limits.max_articulation_rad;
    report.max_articulation_violation_rad =
        std::max(report.max_articulation_violation_rad, beta_viol);
    if (beta_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "铰接角超出防折头上限");
    }

    const double beta_rate = s.articulationRate(params);
    const double br_viol = std::abs(beta_rate) - limits.max_articulation_rate_radps;
    report.max_articulation_rate_violation_radps =
        std::max(report.max_articulation_rate_violation_radps, br_viol);
    if (br_viol > tol.dynamic_tol) {
      record(static_cast<int>(k), pt.t_sec, "铰接角速率超限");
    }

    // 相邻步差分 jerk、转向角加速度与 RK4 运动学一致性校验
    if (k + 1 < traj.points.size()) {
      const auto& next_pt = traj.points[k + 1];
      const double dt = next_pt.t_sec - pt.t_sec;

      const double jerk = std::abs(next_pt.control.accel_mps2 - u.accel_mps2) / dt;
      const double j_viol = jerk - limits.max_jerk_mps3;
      report.max_jerk_violation_mps3 = std::max(report.max_jerk_violation_mps3, j_viol);
      if (j_viol > tol.dynamic_tol) {
        record(static_cast<int>(k), pt.t_sec, "纵向加加速度（jerk）超限");
      }

      const double steer_acc =
          std::abs(next_pt.control.steer_rate_radps - u.steer_rate_radps) / dt;
      const double sa_viol = steer_acc - limits.max_steer_accel_radps2;
      report.max_steer_accel_violation_radps2 =
          std::max(report.max_steer_accel_violation_radps2, sa_viol);
      if (sa_viol > tol.dynamic_tol) {
        record(static_cast<int>(k), pt.t_sec, "转向角加速度超限");
      }

      if (check_kinematic_consistency) {
        TruckState2D pred;
        const StatusCode st = TruckKinematicModel::stepRK4(s, u, dt, params, pred);
        if (st != StatusCode::kOk) {
          record(static_cast<int>(k), pt.t_sec, "RK4 运动学前推失败");
        } else {
          const double pos_err = (pred.tractorPos() - next_pt.state.tractorPos()).norm();
          const double psi_err = std::abs(wrapAnglePi(pred.psi - next_pt.state.psi));
          const double psit_err = std::abs(wrapAnglePi(pred.psi_t - next_pt.state.psi_t));
          const double v_err = std::abs(pred.v - next_pt.state.v);
          const double d_err = std::abs(pred.delta - next_pt.state.delta);
          const double res = std::max({pos_err, psi_err, psit_err, v_err, d_err});
          report.max_kinematic_residual = std::max(report.max_kinematic_residual, res);
          if (res > tol.kinematic_tol) {
            record(static_cast<int>(k), pt.t_sec, "轨迹状态不满足单节铰接半挂运动学方程");
          }
        }
      }
    }
  }

  if (traj.points.size() < 2) {
    report.max_jerk_violation_mps3 = 0.0;
    report.max_steer_accel_violation_radps2 = 0.0;
  }

  report.status = violated ? StatusCode::kTrajectoryViolation : StatusCode::kOk;
  report.diagnostic = violated ? diag.str() : "truck kinematics and dynamics valid";
  return report;
}

TruckValidationReport TruckSafetyValidator::validateAgainstRoadCorridor(
    const TruckTrajectory2D& traj,
    const TruckParameters& params,
    const TruckDynamicLimits& limits,
    const TimeLayeredRoadCorridor2D& corridor,
    const ReferenceLine2D& ref_line,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
    bool check_kinematic_consistency,
    const TruckValidatorTolerance& tol) const {
  if (!ref_line.isValid()) {
    TruckValidationReport bad;
    bad.status = StatusCode::kInvalidInput;
    bad.diagnostic = "道路参考线非法";
    return bad;
  }

  // 先校验走廊本身合法性
  RoadSafetyValidator2D road_val;
  const RoadValidationReport2D corr_rep = road_val.validateRoadCorridor(corridor, tol.corridor_tol);
  if (corr_rep.status != StatusCode::kOk) {
    TruckValidationReport bad;
    bad.status = corr_rep.status;
    bad.worst_step_index = corr_rep.worst_segment_index;
    bad.worst_time_sec = corr_rep.worst_time_sec;
    bad.diagnostic = corr_rep.diagnostic;
    return bad;
  }

  const size_t num_grid_layers = corridor.time_grid.layer_end_sec.size();
  if (!dynamic_sets.empty() && dynamic_sets.size() != 1 && dynamic_sets.size() != num_grid_layers) {
    TruckValidationReport bad;
    bad.status = StatusCode::kInvalidInput;
    bad.diagnostic = "动态障碍可达集层数与 TimeLayerGrid 不匹配";
    return bad;
  }

  TruckValidationReport report =
      validateKinematicsAndDynamics(traj, params, limits, check_kinematic_consistency, tol);
  if (report.status == StatusCode::kInvalidInput) {
    return report;
  }

  TruckSweptEnvelope2D envelope;
  const StatusCode env_st =
      TruckKinematicModel::computeSweptEnvelope(traj, params, &ref_line, envelope);
  if (env_st != StatusCode::kOk) {
    report.status = env_st;
    report.diagnostic = "双刚体扫掠包络构造失败";
    return report;
  }

  const auto curb_edges = buildCurbEdges(ref_line);
  report.max_tractor_corridor_violation_m = -std::numeric_limits<double>::infinity();
  report.max_trailer_corridor_violation_m = -std::numeric_limits<double>::infinity();

  bool violated = (report.status != StatusCode::kOk);
  std::ostringstream diag;
  if (violated) {
    diag << report.diagnostic;
  }
  auto record = [&](int idx, double t_sec, const std::string& reason) {
    if (!violated) {
      violated = true;
      report.worst_step_index = idx;
      report.worst_time_sec = t_sec;
      diag << reason;
    }
  };

  auto checkBodyAtLayer = [&](int step_idx, double t_sec, int grid_layer,
                              const ConvexPolygon2D& tractor_body,
                              const ConvexPolygon2D& trailer_body) {
    const int corr_layer = corridor.mappedLayerIndex(grid_layer);
    const auto& raw_polys = corridor.raw_layers[static_cast<size_t>(corr_layer)];

    const double trac_cv = minFootprintCorridorViolation(raw_polys, tractor_body);
    const double trai_cv = minFootprintCorridorViolation(raw_polys, trailer_body);
    report.max_tractor_corridor_violation_m =
        std::max(report.max_tractor_corridor_violation_m, trac_cv);
    report.max_trailer_corridor_violation_m =
        std::max(report.max_trailer_corridor_violation_m, trai_cv);

    if (trac_cv > tol.corridor_tol) {
      record(step_idx, t_sec, "牵引车包络超出道路安全走廊");
    }
    if (trai_cv > tol.corridor_tol) {
      record(step_idx, t_sec, "半挂车包络超出道路安全走廊（挂车切弯/内轮差）");
    }

    if (collidesWithCurbs(tractor_body, curb_edges, tol.obstacle_tol)) {
      report.tractor_curb_collision = true;
      record(step_idx, t_sec, "牵引车包络穿越道路路沿");
    }
    if (collidesWithCurbs(trailer_body, curb_edges, tol.obstacle_tol)) {
      report.trailer_curb_collision = true;
      record(step_idx, t_sec, "半挂车包络穿越道路路沿（内轮差/尾摆刮擦）");
    }

    if (collidesWithObstacles(tractor_body, static_obstacles, tol.obstacle_tol)) {
      report.tractor_obstacle_collision = true;
      record(step_idx, t_sec, "牵引车包络碰撞静态障碍物");
    }
    if (collidesWithObstacles(trailer_body, static_obstacles, tol.obstacle_tol)) {
      report.trailer_obstacle_collision = true;
      record(step_idx, t_sec, "半挂车包络碰撞静态障碍物");
    }

    if (!dynamic_sets.empty()) {
      const size_t ds_idx = (dynamic_sets.size() == 1) ? 0 : static_cast<size_t>(grid_layer);
      if (collidesWithObstacles(tractor_body, dynamic_sets[ds_idx].obstacles, tol.obstacle_tol)) {
        report.tractor_obstacle_collision = true;
        record(step_idx, t_sec, "牵引车包络碰撞动态障碍物可达集");
      }
      if (collidesWithObstacles(trailer_body, dynamic_sets[ds_idx].obstacles, tol.obstacle_tol)) {
        report.trailer_obstacle_collision = true;
        record(step_idx, t_sec, "半挂车包络碰撞动态障碍物可达集");
      }
    }
  };

  // 1. 检查所有离散时刻的双刚体包络
  for (size_t k = 0; k < traj.points.size(); ++k) {
    const double t = traj.points[k].t_sec;
    const int grid_layer = findTimeLayerIndex(corridor.time_grid, t, tol.corridor_tol);
    if (grid_layer < 0) {
      report.status = StatusCode::kInvalidInput;
      report.worst_step_index = static_cast<int>(k);
      report.worst_time_sec = t;
      report.diagnostic = "卡车轨迹时间超出走廊 TimeLayerGrid 覆盖范围";
      return report;
    }
    checkBodyAtLayer(static_cast<int>(k), t, grid_layer, envelope.footprints[k].tractor,
                     envelope.footprints[k].trailer);
  }

  // 2. 检查相邻步连续扫掠凸包（防止离散步长之间穿墙）
  for (size_t k = 0; k < envelope.tractor_step_hulls.size(); ++k) {
    const double t_mid = 0.5 * (traj.points[k].t_sec + traj.points[k + 1].t_sec);
    const int grid_layer = findTimeLayerIndex(corridor.time_grid, t_mid, tol.corridor_tol);
    if (grid_layer >= 0 && envelope.tractor_step_hulls[k].isValid() &&
        envelope.trailer_step_hulls[k].isValid()) {
      checkBodyAtLayer(static_cast<int>(k), t_mid, grid_layer, envelope.tractor_step_hulls[k],
                       envelope.trailer_step_hulls[k]);
    }
  }

  report.status = violated ? StatusCode::kTrajectoryViolation : StatusCode::kOk;
  report.diagnostic = violated ? diag.str() : "truck trajectory valid";
  return report;
}

}  // namespace sando_core
