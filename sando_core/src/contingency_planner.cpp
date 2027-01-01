#include "sando_core/contingency_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <sstream>
#include <utility>

namespace sando_core {
namespace {

constexpr double kEps = 1e-9;

double clampDouble(double v, double lo, double hi) {
  if (lo > hi) {
    return lo;
  }
  return std::max(lo, std::min(hi, v));
}

// 精确离散时间二阶最优收敛速度律：
// 求解精确离散梯形减速率 M，使得以最大变化率 max_accel 在步长 dt 下逐拍归零时的累计变化量恰好等于 |err|，
// 从数学上保证零超调且任意相邻步满足 |u[k+1] - u[k]| / dt <= max_accel。
double optimalFirstOrderRate(double err, double max_rate, double max_accel, double dt) {
  const double abs_err = std::abs(err);
  if (abs_err <= kEps || max_rate <= 0.0 || max_accel <= 0.0 || dt <= 0.0) {
    return 0.0;
  }
  const double step = max_accel * dt;
  const double q = abs_err / (step * dt);
  const double m = std::max(0.0, std::floor(0.5 * (-1.0 + std::sqrt(1.0 + 8.0 * q))));
  const double tri_m = 0.5 * m * (m + 1.0);
  const double r = clampDouble((q - tri_m) / (m + 1.0), 0.0, 1.0);
  const double mag_opt = (m + r) * step;
  const double mag = std::min({max_rate, mag_opt, abs_err / dt});
  return (err >= 0.0) ? mag : -mag;
}

// 根据拓扑分支或参考线 + 横向偏移构建目标跟踪折线
std::vector<Eigen::Vector2d> buildTargetPolyline(const ReferenceLine2D& ref_line,
                                                 const RoadTopologyBranch* branch,
                                                 double lateral_offset_m) {
  std::vector<Eigen::Vector2d> poly;
  if (branch != nullptr && branch->waypoints.size() >= 2) {
    poly = branch->waypoints;
    if (std::abs(lateral_offset_m) > kEps) {
      std::vector<Eigen::Vector2d> shifted(poly.size());
      for (size_t i = 0; i < poly.size(); ++i) {
        Eigen::Vector2d tang = Eigen::Vector2d::Zero();
        if (i + 1 < poly.size()) {
          tang += (poly[i + 1] - poly[i]);
        }
        if (i > 0) {
          tang += (poly[i] - poly[i - 1]);
        }
        const double nrm = tang.norm();
        if (nrm > kEps) {
          tang /= nrm;
          const Eigen::Vector2d left_n(-tang.y(), tang.x());
          shifted[i] = poly[i] + lateral_offset_m * left_n;
        } else {
          shifted[i] = poly[i];
        }
      }
      poly = std::move(shifted);
    }
    return poly;
  }

  poly.reserve(ref_line.points.size());
  for (const auto& pt : ref_line.points) {
    const Eigen::Vector2d left_n(-std::sin(pt.heading_rad), std::cos(pt.heading_rad));
    poly.push_back(pt.pos + lateral_offset_m * left_n);
  }
  return poly;
}

// 在折线上计算自车当前投影弧长与前视点（超出末端时沿末段切向平滑外推，防末端抖动）
Eigen::Vector2d computeLookaheadPoint(const std::vector<Eigen::Vector2d>& poly,
                                      const Eigen::Vector2d& pos,
                                      double lookahead_m) {
  if (poly.size() < 2) {
    return pos;
  }

  std::vector<double> cum_s(poly.size(), 0.0);
  for (size_t i = 1; i < poly.size(); ++i) {
    cum_s[i] = cum_s[i - 1] + (poly[i] - poly[i - 1]).norm();
  }

  double best_dist2 = std::numeric_limits<double>::infinity();
  double best_s = 0.0;
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    const Eigen::Vector2d seg = poly[i + 1] - poly[i];
    const double len2 = seg.squaredNorm();
    double t = 0.0;
    if (len2 > kEps * kEps) {
      t = clampDouble((pos - poly[i]).dot(seg) / len2, 0.0, 1.0);
    }
    const Eigen::Vector2d proj = poly[i] + t * seg;
    const double d2 = (pos - proj).squaredNorm();
    if (d2 < best_dist2) {
      best_dist2 = d2;
      best_s = cum_s[i] + t * std::sqrt(len2);
    }
  }

  const double target_s = best_s + std::max(0.5, lookahead_m);
  if (target_s <= cum_s.front()) {
    return poly.front();
  }
  if (target_s >= cum_s.back()) {
    Eigen::Vector2d tail_dir(1.0, 0.0);
    for (size_t i = poly.size() - 1; i > 0; --i) {
      const Eigen::Vector2d d = poly[i] - poly[i - 1];
      const double nrm = d.norm();
      if (nrm > kEps) {
        tail_dir = d / nrm;
        break;
      }
    }
    return poly.back() + (target_s - cum_s.back()) * tail_dir;
  }

  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    if (target_s <= cum_s[i + 1] + kEps) {
      const double seg_len = cum_s[i + 1] - cum_s[i];
      if (seg_len <= kEps) {
        return poly[i + 1];
      }
      const double alpha = clampDouble((target_s - cum_s[i]) / seg_len, 0.0, 1.0);
      return poly[i] + alpha * (poly[i + 1] - poly[i]);
    }
  }
  return poly.back();
}

double strategyBrakeCap(ContingencyStrategy strategy,
                        const TruckDynamicLimits& limits,
                        double mrm_decel_mps2) {
  switch (strategy) {
    case ContingencyStrategy::kMrmControlledStop:
      return std::min(limits.max_brake_mps2, mrm_decel_mps2);
    case ContingencyStrategy::kStopAndWait:
      return std::min(limits.max_brake_mps2, 0.85 * limits.max_brake_mps2);
    case ContingencyStrategy::kYieldDecelerate:
      return std::min(limits.max_brake_mps2, 0.70 * limits.max_brake_mps2);
    case ContingencyStrategy::kKeepCruise:
    case ContingencyStrategy::kProceed:
    case ContingencyStrategy::kLaneChangeBypass:
      return std::min(limits.max_brake_mps2, 0.65 * limits.max_brake_mps2);
  }
  return std::min(limits.max_brake_mps2, 0.65 * limits.max_brake_mps2);
}

// 核心确定性运动学前向生成（支持所有策略与 MRM，保证全时域满足 49 t 动力学与 RK4 运动学）
StatusCode rolloutKinematicStrategy(const TruckState2D& initial_state,
                                    const TruckControl2D& initial_control,
                                    const TruckParameters& params,
                                    const TruckDynamicLimits& limits,
                                    const std::vector<Eigen::Vector2d>& target_poly,
                                    const TimeLayerGrid& time_grid,
                                    ContingencyStrategy strategy,
                                    double target_speed_mps,
                                    double dt_sec,
                                    double mrm_decel_mps2,
                                    bool respect_brake_lag,
                                    const KinematicBackendConfig& cfg,
                                    const std::atomic<bool>* abort_flag,
                                    TruckTrajectory2D& out_traj) {
  out_traj = TruckTrajectory2D{};
  if (!initial_state.isValid() || !initial_control.isValid() || !params.isValid() ||
      !limits.isValid() || target_poly.size() < 2 || !time_grid.isValid() ||
      !isFiniteScalar(target_speed_mps) || !isFiniteScalar(dt_sec) || dt_sec <= 0.0 ||
      !isFiniteScalar(mrm_decel_mps2) || mrm_decel_mps2 <= 0.0 || !cfg.isValid()) {
    return StatusCode::kInvalidInput;
  }

  const double t_start = time_grid.t_start_sec;
  const double t_end = time_grid.layer_end_sec.back();
  const double horizon_sec = t_end - t_start;
  if (horizon_sec <= kEps) {
    return StatusCode::kInvalidInput;
  }

  const int num_steps = std::max(1, static_cast<int>(std::ceil(horizon_sec / dt_sec - 1e-9)));
  const double dt = horizon_sec / static_cast<double>(num_steps);
  const double sf = cfg.dynamic_safety_factor;

  const double sr_lim = sf * limits.max_steer_rate_radps;
  const double sr_acc_lim = sf * limits.max_steer_accel_radps2;
  const double j_lim = sf * limits.max_jerk_mps3;
  const double max_steer_safe = sf * limits.max_steer_rad;
  const double max_lat_safe = sf * limits.max_lateral_accel_mps2;
  const double max_comb_safe = sf * limits.max_combined_accel_mps2;
  const double max_art_safe = sf * limits.max_articulation_rad;
  const double max_art_rate_safe = sf * limits.max_articulation_rate_radps;
  const double brake_strategy_cap = strategyBrakeCap(strategy, limits, mrm_decel_mps2);

  // 仅当初始未处于制动建压状态且开启制动滞后时，在 [0, brake_actuation_lag_sec) 内禁止施加负减速度
  const bool apply_brake_lag =
      respect_brake_lag && (limits.brake_actuation_lag_sec > kEps) &&
      (initial_control.accel_mps2 >= -1e-6);

  std::vector<TruckControl2D> controls;
  controls.reserve(static_cast<size_t>(num_steps));

  TruckState2D curr = initial_state;
  TruckControl2D prev_ctrl = initial_control;

  // 若初始控制本身略超出安全系数但仍合法，防止第一步因首步限幅突跳
  prev_ctrl.accel_mps2 = clampDouble(prev_ctrl.accel_mps2, -limits.max_brake_mps2, limits.max_accel_mps2);
  prev_ctrl.steer_rate_radps =
      clampDouble(prev_ctrl.steer_rate_radps, -limits.max_steer_rate_radps, limits.max_steer_rate_radps);

  const double clamped_target_v =
      clampDouble(target_speed_mps, limits.min_speed_mps, limits.max_speed_mps);

  for (int k = 0; k < num_steps; ++k) {
    if (abort_flag != nullptr && abort_flag->load(std::memory_order_acquire)) {
      return StatusCode::kSolverTimeout;
    }

    const double t_elapsed = static_cast<double>(k) * dt;
    const double abs_v = std::abs(curr.v);

    // 1. 路径前视转向控制（Pure Pursuit + 车速耦合曲率/防侧翻/防折头限幅）
    const double ld = clampDouble(cfg.lookahead_base_m + cfg.lookahead_time_sec * abs_v,
                                  cfg.min_lookahead_m, cfg.max_lookahead_m);
    const Eigen::Vector2d lookahead_pt = computeLookaheadPoint(target_poly, curr.tractorPos(), ld);
    const Eigen::Vector2d rel = lookahead_pt - curr.tractorPos();
    const double dist = std::max(rel.norm(), 0.5);
    const double alpha = wrapAnglePi(std::atan2(rel.y(), rel.x()) - curr.psi);

    double kappa_des = 0.0;
    if (abs_v > 0.05 || strategy != ContingencyStrategy::kMrmControlledStop) {
      kappa_des = 2.0 * std::sin(alpha) / dist;
    }

    // 针对下一周期可能达到的最大车速保守约束最大曲率
    const double v_next_upper = std::min(limits.max_speed_mps, abs_v + limits.max_accel_mps2 * dt);
    const double kappa_lim = sf * limits.maxCurvatureAtSpeedInvM(std::max(abs_v, v_next_upper), params);
    kappa_des = clampDouble(kappa_des, -kappa_lim, kappa_lim);

    // 铰接角接近防折头门限时抑制继续加大折角
    const double beta = curr.articulationRad();
    if (std::abs(beta) > 0.80 * max_art_safe) {
      if ((beta > 0.0 && kappa_des > 0.0) || (beta < 0.0 && kappa_des < 0.0)) {
        kappa_des = 0.0;
      }
    }

    double delta_des = std::atan(kappa_des * params.tractor_wheelbase_m);
    delta_des = clampDouble(delta_des, -max_steer_safe, max_steer_safe);

    // 二阶平滑转向角速率计算（严格满足 steer_rate 与 steer_accel 上限）
    const double sr_target = optimalFirstOrderRate(delta_des - curr.delta, sr_lim, sr_acc_lim, dt);
    double sr = clampDouble(sr_target, prev_ctrl.steer_rate_radps - sr_acc_lim * dt,
                            prev_ctrl.steer_rate_radps + sr_acc_lim * dt);
    sr = clampDouble(sr, -sr_lim, sr_lim);

    // 校验下一步转向角不越过物理与曲率边界（在转向角加速度可达范围内回调）
    const double delta_lim_step =
        std::min(max_steer_safe, std::atan(kappa_lim * params.tractor_wheelbase_m));
    const double sr_lo_acc = std::max(-sr_lim, prev_ctrl.steer_rate_radps - sr_acc_lim * dt);
    const double sr_hi_acc = std::min(sr_lim, prev_ctrl.steer_rate_radps + sr_acc_lim * dt);
    if (curr.delta + sr * dt > delta_lim_step) {
      const double sr_fix = (delta_lim_step - curr.delta) / dt;
      sr = clampDouble(sr_fix, sr_lo_acc, sr_hi_acc);
    } else if (curr.delta + sr * dt < -delta_lim_step) {
      const double sr_fix = (-delta_lim_step - curr.delta) / dt;
      sr = clampDouble(sr_fix, sr_lo_acc, sr_hi_acc);
    }

    // 检查下一步铰接角速率边界（若逼近上限则向 0 回正转向）
    {
      TruckState2D probe = curr;
      probe.delta = curr.delta + sr * dt;
      if (std::abs(probe.articulationRate(params)) > max_art_rate_safe) {
        const double sr_damp = optimalFirstOrderRate(-curr.delta, sr_lim, sr_acc_lim, dt);
        sr = clampDouble(sr_damp, sr_lo_acc, sr_hi_acc);
      }
    }

    // 2. 纵向速度与制动控制（弯道限速 + Kamm 附着椭圆 + 气压制动滞后 + jerk 限幅）
    double v_target_eff = clamped_target_v;
    const double abs_kappa_now = std::max(std::abs(curr.tractorCurvature(params)), std::abs(kappa_des));
    if (abs_kappa_now > 1e-4 && strategy != ContingencyStrategy::kStopAndWait &&
        strategy != ContingencyStrategy::kMrmControlledStop) {
      const double v_lat_cap = std::sqrt(0.88 * max_lat_safe / abs_kappa_now);
      const double v_yaw_cap = 0.88 * sf * limits.max_yaw_rate_radps / abs_kappa_now;
      v_target_eff = clampDouble(std::min({v_target_eff, v_lat_cap, v_yaw_cap}),
                                 limits.min_speed_mps, limits.max_speed_mps);
    }
    if (strategy == ContingencyStrategy::kStopAndWait ||
        strategy == ContingencyStrategy::kMrmControlledStop) {
      v_target_eff = std::max(0.0, limits.min_speed_mps);
    }

    // Kamm 轮胎附着椭圆 + 合成加速度圆耦合限幅（同时考虑当前步与下一步预测横向加速度）
    const double ay_curr = std::abs(curr.lateralAccel(params));
    const double delta_next_est = curr.delta + sr * dt;
    const double ay_next_est =
        std::abs(curr.v * curr.v * std::tan(delta_next_est) / params.tractor_wheelbase_m);
    const double ay_worst = std::max(ay_curr, ay_next_est);

    const double lat_ratio = ay_worst / max_lat_safe;
    const double ell_factor = (lat_ratio < 1.0) ? std::sqrt(1.0 - lat_ratio * lat_ratio) : 0.0;
    const double comb_rem = (ay_worst < max_comb_safe)
                                ? std::sqrt(max_comb_safe * max_comb_safe - ay_worst * ay_worst)
                                : 0.0;

    const double a_pos_cap = std::min(sf * limits.max_accel_mps2 * ell_factor, comb_rem);
    const double a_neg_cap = std::min(sf * brake_strategy_cap * ell_factor, comb_rem);

    const double v_err = v_target_eff - curr.v;
    double a_des = 0.0;
    if (v_err >= 0.0) {
      a_des = optimalFirstOrderRate(v_err, a_pos_cap, j_lim, dt);
    } else {
      a_des = optimalFirstOrderRate(v_err, a_neg_cap, j_lim, dt);
    }

    // 49 t 气压制动滞后窗口：建压完成前禁止输出负向制动力
    const bool in_brake_lag = apply_brake_lag && (t_elapsed < limits.brake_actuation_lag_sec - 1e-9);
    if (in_brake_lag && a_des < 0.0) {
      a_des = 0.0;
    }

    // 严格遵守最大加加速度（jerk）变化包络
    const double a_lo_jerk = prev_ctrl.accel_mps2 - j_lim * dt;
    const double a_hi_jerk = prev_ctrl.accel_mps2 + j_lim * dt;
    double a = clampDouble(a_des, a_lo_jerk, a_hi_jerk);
    if (in_brake_lag && a < 0.0) {
      a = 0.0;
    }
    a = clampDouble(a, -a_neg_cap, a_pos_cap);

    // 防止车速跌破 min_speed_mps（默认 0.0 防倒车）或超过 max_speed_mps
    const double v_next = curr.v + a * dt;
    if (v_next < limits.min_speed_mps) {
      a = (limits.min_speed_mps - curr.v) / dt;
    } else if (v_next > limits.max_speed_mps) {
      a = (limits.max_speed_mps - curr.v) / dt;
    }
    if (in_brake_lag && a < 0.0) {
      a = 0.0;
    }

    TruckControl2D u;
    u.accel_mps2 = a;
    u.steer_rate_radps = sr;
    controls.push_back(u);

    TruckState2D next_state;
    const StatusCode step_st = TruckKinematicModel::stepRK4(curr, u, dt, params, next_state);
    if (step_st != StatusCode::kOk) {
      return step_st;
    }
    curr = next_state;
    prev_ctrl = u;
  }

  return TruckKinematicModel::rollout(initial_state, controls, dt, t_start, params, out_traj);
}

// 精确计算两个 2D 凸多边形之间的最小欧氏距离（相交时返回 0）
double convexPolygonDistance(const ConvexPolygon2D& a, const ConvexPolygon2D& b) {
  if (!a.isValid() || !b.isValid()) {
    return std::numeric_limits<double>::infinity();
  }
  if (ConvexPolygon2D::intersects(a, b, 0.0)) {
    return 0.0;
  }
  double best = std::numeric_limits<double>::infinity();
  const size_t na = a.vertices.size();
  const size_t nb = b.vertices.size();
  Eigen::Vector2d xa = Eigen::Vector2d::Zero();
  Eigen::Vector2d xb = Eigen::Vector2d::Zero();
  for (size_t i = 0; i < na; ++i) {
    const Eigen::Vector2d& a0 = a.vertices[i];
    const Eigen::Vector2d& a1 = a.vertices[(i + 1) % na];
    for (size_t j = 0; j < nb; ++j) {
      const Eigen::Vector2d& b0 = b.vertices[j];
      const Eigen::Vector2d& b1 = b.vertices[(j + 1) % nb];
      const double d = ConvexPolygon2D::closestSegmentToSegment(a0, a1, b0, b1, xa, xb);
      if (d < best) {
        best = d;
      }
    }
  }
  return best;
}

int findLayerIndexForTime(const TimeLayerGrid& grid, double t_sec, double tol) {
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

// 仅用于已通过硬安全门禁的候选轨迹软代价评估
ContingencyCostBreakdown evaluateSoftCost(
    const TruckTrajectory2D& traj,
    const ContingencyCandidateSpec& spec,
    const TruckParameters& params,
    const ReferenceLine2D& ref_line,
    const TimeLayerGrid& time_grid,
    const std::vector<RoadReachabilitySet2D>& union_dynamic_sets,
    const std::vector<ModeConditionedCorridor2D>& mode_corridors,
    const ContingencyPlannerConfig& cfg) {
  ContingencyCostBreakdown cb;
  const auto& w = cfg.cost_weights;
  if (traj.points.empty()) {
    return cb;
  }

  const size_t M = traj.points.size();
  const double horizon = traj.totalDurationSec();

  // 1. 纵向进度落后代价
  const FrenetPoint2D f_start = ref_line.cartesianToFrenet(traj.points.front().state.tractorPos());
  const FrenetPoint2D f_end = ref_line.cartesianToFrenet(traj.points.back().state.tractorPos());
  const double ds = (f_start.valid && f_end.valid) ? std::max(0.0, f_end.s - f_start.s) : 0.0;
  const double ds_ref = std::max(0.0, cfg.cruise_speed_mps * horizon);
  const double shortfall = std::max(0.0, ds_ref - ds);
  cb.progress_cost = w.progress_shortfall_weight * shortfall;

  // 2. 速度跟踪、舒适性、车道偏移与按模式概率加权的软接近风险代价
  double sum_speed_sq = 0.0;
  double sum_comfort = 0.0;
  double sum_jerk_sq = 0.0;
  double sum_lane_sq = 0.0;
  double sum_risk = 0.0;

  for (size_t k = 0; k < M; ++k) {
    const auto& pt = traj.points[k];
    const auto& s = pt.state;
    const auto& u = pt.control;

    const double dv = s.v - cfg.cruise_speed_mps;
    sum_speed_sq += dv * dv;

    const double ay = s.lateralAccel(params);
    const double beta = s.articulationRad();
    sum_comfort += w.lon_accel_weight * u.accel_mps2 * u.accel_mps2 +
                   w.lateral_accel_weight * ay * ay +
                   w.steer_rate_weight * u.steer_rate_radps * u.steer_rate_radps +
                   w.articulation_weight * beta * beta;

    if (k + 1 < M) {
      const double dt = traj.points[k + 1].t_sec - pt.t_sec;
      if (dt > kEps) {
        const double j = (traj.points[k + 1].control.accel_mps2 - u.accel_mps2) / dt;
        sum_jerk_sq += j * j;
      }
    }

    const FrenetPoint2D fp = ref_line.cartesianToFrenet(s.tractorPos());
    if (fp.valid) {
      sum_lane_sq += fp.l * fp.l;
    }

    const int layer = findLayerIndexForTime(time_grid, pt.t_sec, cfg.validator_tol.corridor_tol);
    if (layer >= 0 && w.mode_risk_weight > 0.0) {
      const TruckFootprints2D fps = TruckKinematicModel::computeFootprints(s, params);
      const double H = w.risk_clearance_horizon_m;
      if (!mode_corridors.empty()) {
        double step_risk = 0.0;
        for (const auto& mc : mode_corridors) {
          if (static_cast<size_t>(layer) >= mc.dynamic_sets.size()) {
            continue;
          }
          double d_min = std::numeric_limits<double>::infinity();
          for (const auto& obs : mc.dynamic_sets[static_cast<size_t>(layer)].obstacles) {
            d_min = std::min(d_min, convexPolygonDistance(fps.tractor, obs.polygon));
            d_min = std::min(d_min, convexPolygonDistance(fps.trailer, obs.polygon));
          }
          if (d_min < H) {
            const double ratio = (H - d_min) / H;
            step_risk += std::max(0.0, mc.raw_probability) * ratio * ratio;
          }
        }
        sum_risk += step_risk;
      } else if (static_cast<size_t>(layer) < union_dynamic_sets.size()) {
        double d_min = std::numeric_limits<double>::infinity();
        for (const auto& obs : union_dynamic_sets[static_cast<size_t>(layer)].obstacles) {
          d_min = std::min(d_min, convexPolygonDistance(fps.tractor, obs.polygon));
          d_min = std::min(d_min, convexPolygonDistance(fps.trailer, obs.polygon));
        }
        if (d_min < H) {
          const double ratio = (H - d_min) / H;
          sum_risk += ratio * ratio;
        }
      }
    }
  }

  const double inv_m = 1.0 / static_cast<double>(M);
  cb.speed_cost = w.speed_tracking_weight * sum_speed_sq * inv_m;
  cb.comfort_cost = sum_comfort * inv_m +
                    ((M > 1) ? (w.jerk_weight * sum_jerk_sq / static_cast<double>(M - 1)) : 0.0);
  cb.lane_cost = w.lane_deviation_weight * sum_lane_sq * inv_m;
  cb.mode_risk_cost = w.mode_risk_weight * sum_risk * inv_m;
  cb.preference_cost = spec.preference_penalty;
  cb.total_cost = cb.progress_cost + cb.speed_cost + cb.comfort_cost + cb.lane_cost +
                  cb.mode_risk_cost + cb.preference_cost;
  return cb;
}

// 检查后端轨迹起点与请求初始状态的一致性（防止外部后端通过“瞬间瞬移”绕过安全校验）
bool checkInitialStateContinuity(const TruckTrajectory2D& traj,
                                 const TruckState2D& initial_state,
                                 double t_start_sec,
                                 double time_tol,
                                 std::string& out_reason) {
  if (traj.points.empty()) {
    out_reason = "后端返回空轨迹";
    return false;
  }
  const auto& p0 = traj.points.front();
  if (std::abs(p0.t_sec - t_start_sec) > std::max(1e-3, time_tol)) {
    out_reason = "后端轨迹起点时间与 TimeLayerGrid::t_start_sec 不对齐";
    return false;
  }
  const double pos_err = (p0.state.tractorPos() - initial_state.tractorPos()).norm();
  const double psi_err = std::abs(wrapAnglePi(p0.state.psi - initial_state.psi));
  const double psit_err = std::abs(wrapAnglePi(p0.state.psi_t - initial_state.psi_t));
  const double v_err = std::abs(p0.state.v - initial_state.v);
  const double d_err = std::abs(p0.state.delta - initial_state.delta);
  if (pos_err > 1e-2 || psi_err > 1e-2 || psit_err > 1e-2 || v_err > 5e-2 || d_err > 1e-2) {
    out_reason = "后端轨迹起点状态偏离自车初始状态（疑似跳变或未对齐）";
    return false;
  }
  return true;
}

// 当原始长主分支走廊不可行时，按 MRM 实际行驶起止点构造局部 MRM 路点分支以复验安全停车走廊
RoadTopologyBranch buildLocalMrmBranch(const TruckTrajectory2D& mrm_traj,
                                       const ReferenceLine2D& ref_line,
                                       int branch_id) {
  RoadTopologyBranch b;
  b.branch_id = branch_id;
  b.label = "mrm_local_stop";
  if (mrm_traj.points.empty()) {
    return b;
  }
  const Eigen::Vector2d p0 = mrm_traj.points.front().state.tractorPos();
  const Eigen::Vector2d p1 = mrm_traj.points.back().state.tractorPos();
  if ((p1 - p0).norm() > 0.25) {
    b.waypoints = {p0, p1};
  } else {
    // 车辆几乎静止：沿当前车头方向取 1 m 短参考段用于构造有效走廊种子
    const double psi = mrm_traj.points.front().state.psi;
    const Eigen::Vector2d dir(std::cos(psi), std::sin(psi));
    b.waypoints = {p0, p0 + 1.0 * dir};
  }
  (void)ref_line;
  return b;
}

// 在走廊为空时仍补充检查双刚体与路沿/障碍物的真实碰撞，确保审计报告完整准确
void augmentMrmCollisionReport(const TruckTrajectory2D& mrm_traj,
                               const TruckParameters& params,
                               const ReferenceLine2D& ref_line,
                               const std::vector<StaticRoadObstacle2D>& static_obstacles,
                               const std::vector<RoadReachabilitySet2D>& dynamic_sets,
                               const TimeLayerGrid& time_grid,
                               const TruckValidatorTolerance& tol,
                               TruckValidationReport& report) {
  TruckSweptEnvelope2D env;
  if (TruckKinematicModel::computeSweptEnvelope(mrm_traj, params, &ref_line, env) !=
      StatusCode::kOk) {
    return;
  }
  const auto left = ref_line.leftBoundaryPolyline();
  const auto right = ref_line.rightBoundaryPolyline();
  auto hitsCurb = [&](const ConvexPolygon2D& body) {
    for (size_t i = 0; i + 1 < left.size(); ++i) {
      if (ConvexPolygon2D::intersectsSegment(body, left[i], left[i + 1], -tol.obstacle_tol)) {
        return true;
      }
    }
    for (size_t i = 0; i + 1 < right.size(); ++i) {
      if (ConvexPolygon2D::intersectsSegment(body, right[i], right[i + 1], -tol.obstacle_tol)) {
        return true;
      }
    }
    return false;
  };
  auto hitsObs = [&](const ConvexPolygon2D& body, const std::vector<StaticRoadObstacle2D>& obs_list) {
    for (const auto& o : obs_list) {
      if (ConvexPolygon2D::intersects(body, o.polygon, -tol.obstacle_tol)) {
        return true;
      }
    }
    return false;
  };

  for (size_t k = 0; k < mrm_traj.points.size(); ++k) {
    const int layer = findLayerIndexForTime(time_grid, mrm_traj.points[k].t_sec, tol.corridor_tol);
    if (hitsCurb(env.footprints[k].tractor)) report.tractor_curb_collision = true;
    if (hitsCurb(env.footprints[k].trailer)) report.trailer_curb_collision = true;
    if (hitsObs(env.footprints[k].tractor, static_obstacles)) report.tractor_obstacle_collision = true;
    if (hitsObs(env.footprints[k].trailer, static_obstacles)) report.trailer_obstacle_collision = true;
    if (layer >= 0 && static_cast<size_t>(layer) < dynamic_sets.size()) {
      if (hitsObs(env.footprints[k].tractor, dynamic_sets[static_cast<size_t>(layer)].obstacles)) {
        report.tractor_obstacle_collision = true;
      }
      if (hitsObs(env.footprints[k].trailer, dynamic_sets[static_cast<size_t>(layer)].obstacles)) {
        report.trailer_obstacle_collision = true;
      }
    }
  }
}

struct BranchCorridorCache {
  StatusCode status{StatusCode::kOk};
  TimeLayeredRoadCorridor2D corridor{};
  std::vector<RoadReachabilitySet2D> dynamic_sets;
  std::vector<ActorLayerDecision> decisions;
  std::vector<ModeConditionedCorridor2D> mode_corridors;
};

}  // namespace

// ======================== KinematicTruckReferenceBackend ========================

KinematicTruckReferenceBackend::KinematicTruckReferenceBackend(KinematicBackendConfig cfg)
    : cfg_(cfg) {}

StatusCode KinematicTruckReferenceBackend::plan(const TruckPlanRequest& request,
                                                TruckPlanResult& out_result) {
  const auto t0 = std::chrono::steady_clock::now();
  out_result = TruckPlanResult{};
  out_result.backend_name = name();

  if (isAbortRequested()) {
    out_result.status = StatusCode::kSolverTimeout;
    out_result.diagnostic = "参考后端收到外部中止请求（abort）";
    return out_result.status;
  }
  if (!cfg_.isValid()) {
    out_result.status = StatusCode::kInvalidConfig;
    out_result.diagnostic = "KinematicBackendConfig 参数非法";
    return out_result.status;
  }
  if (!request.isValid()) {
    out_result.status = StatusCode::kInvalidInput;
    out_result.diagnostic = "TruckPlanRequest 输入非法";
    return out_result.status;
  }

  const RoadTopologyBranch* branch_ptr =
      (request.branch.waypoints.size() >= 2) ? &request.branch : nullptr;
  const std::vector<Eigen::Vector2d> target_poly =
      buildTargetPolyline(request.ref_line, branch_ptr, request.target_lateral_offset_m);

  const StatusCode st = rolloutKinematicStrategy(
      request.initial_state, request.initial_control, request.truck_params, request.dynamic_limits,
      target_poly, request.corridor.time_grid, request.strategy, request.target_speed_mps,
      request.dt_sec, cfg_.mrm_decel_mps2, request.respect_brake_lag, cfg_, &abort_requested_,
      out_result.trajectory);

  const auto t1 = std::chrono::steady_clock::now();
  out_result.solve_time_ms =
      std::chrono::duration<double, std::milli>(t1 - t0).count();
  out_result.status = st;
  if (st == StatusCode::kOk) {
    out_result.diagnostic = "kinematic reference rollout succeeded";
  } else {
    out_result.diagnostic =
        std::string("kinematic reference rollout failed: ") + statusCodeToString(st);
  }
  return st;
}

StatusCode KinematicTruckReferenceBackend::generateMrmStopTrajectory(
    const TruckState2D& initial_state,
    const TruckControl2D& initial_control,
    const TruckParameters& params,
    const TruckDynamicLimits& limits,
    const ReferenceLine2D& ref_line,
    const RoadTopologyBranch* primary_branch,
    const TimeLayerGrid& time_grid,
    double dt_sec,
    double mrm_decel_mps2,
    bool respect_brake_lag,
    TruckTrajectory2D& out_traj,
    const KinematicBackendConfig& cfg) {
  if (!ref_line.isValid()) {
    out_traj = TruckTrajectory2D{};
    return StatusCode::kInvalidInput;
  }
  const RoadTopologyBranch* branch_ptr =
      (primary_branch != nullptr && primary_branch->waypoints.size() >= 2) ? primary_branch : nullptr;
  const std::vector<Eigen::Vector2d> target_poly = buildTargetPolyline(ref_line, branch_ptr, 0.0);

  return rolloutKinematicStrategy(initial_state, initial_control, params, limits, target_poly,
                                  time_grid, ContingencyStrategy::kMrmControlledStop, 0.0, dt_sec,
                                  mrm_decel_mps2, respect_brake_lag, cfg, nullptr, out_traj);
}

// ======================== ContingencyPlanner ========================

std::vector<ContingencyCandidateSpec> ContingencyPlanner::buildDefaultCandidates(
    const std::vector<RoadTopologyBranch>& branches,
    double cruise_speed_mps,
    const TruckDynamicLimits& limits,
    int primary_branch_index) {
  std::vector<ContingencyCandidateSpec> specs;
  if (branches.empty() || !limits.isValid() || !isFiniteScalar(cruise_speed_mps) ||
      cruise_speed_mps < 0.0 || primary_branch_index < 0 ||
      primary_branch_index >= static_cast<int>(branches.size())) {
    return specs;
  }

  const double v_cruise = clampDouble(cruise_speed_mps, limits.min_speed_mps, limits.max_speed_mps);
  const double v_yield = clampDouble(0.55 * v_cruise, limits.min_speed_mps, limits.max_speed_mps);
  const double v_proceed = clampDouble(1.08 * v_cruise, limits.min_speed_mps, limits.max_speed_mps);

  int next_id = 0;

  // 1. 主车道保持巡航
  {
    ContingencyCandidateSpec s;
    s.candidate_id = next_id++;
    s.label = "keep_cruise";
    s.branch_index = primary_branch_index;
    s.strategy = ContingencyStrategy::kKeepCruise;
    s.target_speed_mps = v_cruise;
    s.target_lateral_offset_m = 0.0;
    s.preference_penalty = 0.0;
    specs.push_back(std::move(s));
  }

  // 2. 主车道减速让行
  {
    ContingencyCandidateSpec s;
    s.candidate_id = next_id++;
    s.label = "yield_decelerate";
    s.branch_index = primary_branch_index;
    s.strategy = ContingencyStrategy::kYieldDecelerate;
    s.target_speed_mps = v_yield;
    s.target_lateral_offset_m = 0.0;
    s.preference_penalty = 0.5;
    specs.push_back(std::move(s));
  }

  // 3. 主车道平稳停车等待
  {
    ContingencyCandidateSpec s;
    s.candidate_id = next_id++;
    s.label = "stop_and_wait";
    s.branch_index = primary_branch_index;
    s.strategy = ContingencyStrategy::kStopAndWait;
    s.target_speed_mps = std::max(0.0, limits.min_speed_mps);
    s.target_lateral_offset_m = 0.0;
    s.preference_penalty = 2.0;
    specs.push_back(std::move(s));
  }

  // 4. 主车道先行通过（若高于巡航速仍有提速空间）
  if (v_proceed > v_cruise + 0.1) {
    ContingencyCandidateSpec s;
    s.candidate_id = next_id++;
    s.label = "proceed";
    s.branch_index = primary_branch_index;
    s.strategy = ContingencyStrategy::kProceed;
    s.target_speed_mps = v_proceed;
    s.target_lateral_offset_m = 0.0;
    s.preference_penalty = 0.8;
    specs.push_back(std::move(s));
  }

  // 5. 备选拓扑分支可行绕行/换道
  for (size_t i = 0; i < branches.size(); ++i) {
    if (static_cast<int>(i) == primary_branch_index) {
      continue;
    }
    ContingencyCandidateSpec s;
    s.candidate_id = next_id++;
    s.label = "lane_change_" + branches[i].label;
    s.branch_index = static_cast<int>(i);
    s.strategy = ContingencyStrategy::kLaneChangeBypass;
    s.target_speed_mps = v_cruise;
    s.target_lateral_offset_m = 0.0;
    s.preference_penalty = 1.2;
    specs.push_back(std::move(s));
  }

  return specs;
}

ContingencyPlanResult ContingencyPlanner::plan(const ContingencyPlanRequest& request,
                                               ITruckTrajectoryBackend& backend,
                                               const ContingencyPlannerConfig& cfg) const {
  ContingencyPlanResult result;

  // 1. 严格配置与输入校验（拒绝 NaN / Inf / 非法配置 / 空分支）
  if (!cfg.isValid()) {
    result.status = StatusCode::kInvalidConfig;
    result.diagnostic = "ContingencyPlannerConfig 配置非法";
    return result;
  }
  if (!request.initial_state.isValid() || !request.initial_control.isValid() ||
      !request.truck_params.isValid() || !request.dynamic_limits.isValid() ||
      !request.ref_line.isValid() || !request.time_grid.isValid() ||
      !request.prediction_set.isValid() || request.branches.empty()) {
    result.status = StatusCode::kInvalidInput;
    result.diagnostic = "ContingencyPlanRequest 基础状态、车辆参数、参考线、时间网格、预测集或拓扑分支非法";
    return result;
  }
  if (cfg.primary_branch_index >= static_cast<int>(request.branches.size())) {
    result.status = StatusCode::kInvalidConfig;
    result.diagnostic = "primary_branch_index 超出 branches 范围";
    return result;
  }
  for (const auto& obs : request.static_obstacles) {
    if (!obs.isValid()) {
      result.status = StatusCode::kInvalidInput;
      result.diagnostic = "静态障碍物多边形非法";
      return result;
    }
  }

  std::vector<ContingencyCandidateSpec> candidates = request.candidates;
  if (candidates.empty()) {
    candidates = buildDefaultCandidates(request.branches, cfg.cruise_speed_mps,
                                        request.dynamic_limits, cfg.primary_branch_index);
  }
  if (candidates.empty()) {
    result.status = StatusCode::kInvalidInput;
    result.diagnostic = "未能生成有效 Contingency 候选集合";
    return result;
  }
  for (const auto& c : candidates) {
    if (!c.isValid() || c.branch_index >= static_cast<int>(request.branches.size())) {
      result.status = StatusCode::kInvalidInput;
      result.diagnostic = "存在非法 ContingencyCandidateSpec 或越界 branch_index";
      return result;
    }
  }

  // 2. 按唯一拓扑分支构建鲁棒并集硬安全走廊（以及可选模式条件软风险集合）
  PredictionCorridorBuilder corridor_builder;
  const ConvexPolygon2D tractor_local = request.truck_params.tractorLocalFootprint();
  std::map<int, BranchCorridorCache> branch_cache;

  // 始终先确保主分支进入缓存（供 MRM 兜底复用）
  std::vector<int> unique_branches;
  unique_branches.push_back(cfg.primary_branch_index);
  for (const auto& c : candidates) {
    if (std::find(unique_branches.begin(), unique_branches.end(), c.branch_index) ==
        unique_branches.end()) {
      unique_branches.push_back(c.branch_index);
    }
  }

  bool recorded_decisions = false;
  for (int b_idx : unique_branches) {
    BranchCorridorCache entry;
    entry.status = corridor_builder.buildRobustUnionCorridor(
        request.ref_line, request.branches[static_cast<size_t>(b_idx)], request.static_obstacles,
        request.prediction_set, tractor_local, request.time_grid, cfg.prediction_cfg,
        cfg.corridor_cfg, entry.corridor, entry.dynamic_sets, entry.decisions);

    if (!recorded_decisions && !entry.decisions.empty()) {
      result.prediction_decisions = entry.decisions;
      recorded_decisions = true;
    }

    // 若障碍物基础状态过期（kStalePrediction），立即拒绝普通候选并触发确定性 MRM 停车
    if (entry.status == StatusCode::kStalePrediction) {
      result.status = StatusCode::kStalePrediction;
      result.used_mrm_fallback = true;
      result.mrm_fully_certified = false;
      result.selected_strategy = ContingencyStrategy::kMrmControlledStop;
      result.mrm_reason = "障碍物基础状态时间戳过期（kStalePrediction），拒绝所有普通候选并触发 MRM 受控停车";
      result.diagnostic = result.mrm_reason;

      TruckTrajectory2D mrm_traj;
      const StatusCode mrm_st = KinematicTruckReferenceBackend::generateMrmStopTrajectory(
          request.initial_state, request.initial_control, request.truck_params,
          request.dynamic_limits, request.ref_line,
          &request.branches[static_cast<size_t>(cfg.primary_branch_index)], request.time_grid,
          cfg.dt_sec, cfg.mrm_decel_mps2, cfg.respect_brake_lag, mrm_traj);
      if (mrm_st == StatusCode::kOk) {
        result.selected_trajectory = mrm_traj;
        TruckSafetyValidator val;
        result.selected_validation_report = val.validateKinematicsAndDynamics(
            mrm_traj, request.truck_params, request.dynamic_limits,
            cfg.check_kinematic_consistency, cfg.validator_tol);
      }
      return result;
    }

    if (entry.status == StatusCode::kInvalidInput || entry.status == StatusCode::kInvalidConfig) {
      result.status = entry.status;
      result.diagnostic =
          std::string("构建鲁棒安全走廊失败（非法输入/配置）: ") + statusCodeToString(entry.status);
      return result;
    }

    // 可选：当指定主导交互障碍物且鲁棒走廊有效时，额外生成按模式条件障碍集用于软风险排序
    if (entry.status == StatusCode::kOk && cfg.focus_actor_track_id >= 0) {
      std::vector<ActorLayerDecision> mode_decisions;
      const StatusCode mw_st = corridor_builder.buildModeWiseCorridors(
          request.ref_line, request.branches[static_cast<size_t>(b_idx)], request.static_obstacles,
          request.prediction_set, cfg.focus_actor_track_id, tractor_local, request.time_grid,
          cfg.prediction_cfg, cfg.corridor_cfg, entry.mode_corridors, mode_decisions);
      if (mw_st != StatusCode::kOk) {
        entry.mode_corridors.clear();
      }
    }

    branch_cache.emplace(b_idx, std::move(entry));
  }

  // 3. 逐候选调用轨迹后端并执行强制独立硬安全门禁校验
  TruckSafetyValidator validator;
  result.evaluations.reserve(candidates.size());

  int best_idx = -1;
  double best_cost = std::numeric_limits<double>::infinity();

  for (size_t idx = 0; idx < candidates.size(); ++idx) {
    const auto& spec = candidates[idx];
    const auto& cache = branch_cache.at(spec.branch_index);

    CandidateEvaluation eval;
    eval.spec = spec;
    eval.corridor_status = cache.status;

    if (cache.status != StatusCode::kOk) {
      eval.backend_status = StatusCode::kEmptyCorridor;
      eval.hard_safe = false;
      eval.rejection_reason =
          std::string("鲁棒并集安全走廊不可行: ") + statusCodeToString(cache.status);
      result.evaluations.push_back(std::move(eval));
      continue;
    }

    TruckPlanRequest plan_req;
    plan_req.initial_state = request.initial_state;
    plan_req.initial_control = request.initial_control;
    plan_req.truck_params = request.truck_params;
    plan_req.dynamic_limits = request.dynamic_limits;
    plan_req.ref_line = request.ref_line;
    plan_req.branch = request.branches[static_cast<size_t>(spec.branch_index)];
    plan_req.corridor = cache.corridor;
    plan_req.static_obstacles = request.static_obstacles;
    plan_req.dynamic_sets = cache.dynamic_sets;
    plan_req.strategy = spec.strategy;
    plan_req.target_speed_mps = clampDouble(spec.target_speed_mps,
                                            request.dynamic_limits.min_speed_mps,
                                            request.dynamic_limits.max_speed_mps);
    plan_req.target_lateral_offset_m = spec.target_lateral_offset_m;
    plan_req.dt_sec = cfg.dt_sec;
    plan_req.respect_brake_lag = cfg.respect_brake_lag;
    plan_req.max_solve_time_ms = cfg.backend_timeout_ms;

    TruckPlanResult plan_res;
    const auto t0 = std::chrono::steady_clock::now();
    const StatusCode backend_st = backend.plan(plan_req, plan_res);
    const auto t1 = std::chrono::steady_clock::now();
    eval.backend_solve_time_ms =
        (plan_res.solve_time_ms > 0.0)
            ? plan_res.solve_time_ms
            : std::chrono::duration<double, std::milli>(t1 - t0).count();
    eval.backend_status = (backend_st != StatusCode::kOk) ? backend_st : plan_res.status;

    if (eval.backend_status != StatusCode::kOk) {
      eval.hard_safe = false;
      eval.rejection_reason = std::string("轨迹优化后端失败: ") +
                              statusCodeToString(eval.backend_status) + " (" +
                              plan_res.diagnostic + ")";
      result.evaluations.push_back(std::move(eval));
      continue;
    }

    eval.trajectory = plan_res.trajectory;

    // 独立起点连续性核验（防止外部后端通过瞬移伪造安全）
    std::string cont_err;
    if (!checkInitialStateContinuity(eval.trajectory, request.initial_state,
                                     request.time_grid.t_start_sec,
                                     cfg.validator_tol.corridor_tol, cont_err)) {
      eval.hard_safe = false;
      eval.validation_report.status = StatusCode::kTrajectoryViolation;
      eval.validation_report.diagnostic = cont_err;
      eval.rejection_reason = cont_err;
      result.evaluations.push_back(std::move(eval));
      continue;
    }

    // 强制独立全量硬安全门禁校验（49 t 动力学 + 牵引车/半挂车双刚体离散及步间扫掠包络 + 鲁棒走廊 + 路沿 + 动静态障碍）
    eval.validation_report = validator.validateAgainstRoadCorridor(
        eval.trajectory, request.truck_params, request.dynamic_limits, cache.corridor,
        request.ref_line, request.static_obstacles, cache.dynamic_sets,
        cfg.check_kinematic_consistency, cfg.validator_tol);

    if (eval.validation_report.status != StatusCode::kOk) {
      eval.hard_safe = false;
      eval.rejection_reason = std::string("独立安全门禁拦截: ") +
                              statusCodeToString(eval.validation_report.status) + " (" +
                              eval.validation_report.diagnostic + ")";
      result.evaluations.push_back(std::move(eval));
      continue;
    }

    // 仅对已认证 hard_safe == true 的候选计算软风险与效率代价
    eval.hard_safe = true;
    eval.cost = evaluateSoftCost(eval.trajectory, spec, request.truck_params, request.ref_line,
                                 request.time_grid, cache.dynamic_sets, cache.mode_corridors, cfg);

    if (eval.cost.total_cost < best_cost - 1e-12) {
      best_cost = eval.cost.total_cost;
      best_idx = static_cast<int>(idx);
    }
    result.evaluations.push_back(std::move(eval));
  }

  // 4. 若存在硬安全候选，返回软代价最低的已认证候选
  if (best_idx >= 0) {
    const auto& win = result.evaluations[static_cast<size_t>(best_idx)];
    result.status = StatusCode::kOk;
    result.used_mrm_fallback = false;
    result.mrm_fully_certified = false;
    result.selected_candidate_index = best_idx;
    result.selected_strategy = win.spec.strategy;
    result.selected_trajectory = win.trajectory;
    result.selected_validation_report = win.validation_report;
    result.diagnostic =
        std::string("选中通过硬安全门禁的最优候选: ") + win.spec.label + " (" +
        contingencyStrategyToString(win.spec.strategy) + ")";
    return result;
  }

  // 5. 全部候选均未通过硬安全门禁 -> 确定性触发 MRM 受控停车兜底（绝不沿用失效旧轨迹）
  result.used_mrm_fallback = true;
  result.selected_candidate_index = -1;
  result.selected_strategy = ContingencyStrategy::kMrmControlledStop;
  result.mrm_reason = "全部离散 Contingency 候选均未通过独立硬安全门禁，触发确定性 MRM 受控停车";

  const auto& primary_cache = branch_cache.at(cfg.primary_branch_index);
  TruckTrajectory2D mrm_traj;
  const StatusCode mrm_gen_st = KinematicTruckReferenceBackend::generateMrmStopTrajectory(
      request.initial_state, request.initial_control, request.truck_params,
      request.dynamic_limits, request.ref_line,
      &request.branches[static_cast<size_t>(cfg.primary_branch_index)], request.time_grid,
      cfg.dt_sec, cfg.mrm_decel_mps2, cfg.respect_brake_lag, mrm_traj);

  if (mrm_gen_st != StatusCode::kOk) {
    result.status = StatusCode::kSolverInfeasible;
    result.mrm_fully_certified = false;
    result.diagnostic = std::string("MRM 受控停车轨迹生成失败: ") + statusCodeToString(mrm_gen_st);
    return result;
  }

  result.selected_trajectory = mrm_traj;

  // 对 MRM 轨迹执行独立全量硬安全校验：优先使用主分支走廊；若主分支因远端堵塞而走廊为空，
  // 则针对 MRM 实际起止停车区间重新构建局部鲁棒并集走廊以验证是否能在障碍前安全停住。
  bool have_valid_mrm_corridor = (primary_cache.status == StatusCode::kOk);
  TimeLayeredRoadCorridor2D mrm_corridor = primary_cache.corridor;
  std::vector<RoadReachabilitySet2D> mrm_dynamic_sets = primary_cache.dynamic_sets;

  if (!have_valid_mrm_corridor) {
    const RoadTopologyBranch local_mrm_branch =
        buildLocalMrmBranch(mrm_traj, request.ref_line,
                            request.branches[static_cast<size_t>(cfg.primary_branch_index)].branch_id);
    std::vector<ActorLayerDecision> mrm_decisions;
    const StatusCode local_st = corridor_builder.buildRobustUnionCorridor(
        request.ref_line, local_mrm_branch, request.static_obstacles, request.prediction_set,
        tractor_local, request.time_grid, cfg.prediction_cfg, cfg.corridor_cfg, mrm_corridor,
        mrm_dynamic_sets, mrm_decisions);
    have_valid_mrm_corridor = (local_st == StatusCode::kOk);
  }

  if (have_valid_mrm_corridor) {
    result.selected_validation_report = validator.validateAgainstRoadCorridor(
        mrm_traj, request.truck_params, request.dynamic_limits, mrm_corridor, request.ref_line,
        request.static_obstacles, mrm_dynamic_sets, cfg.check_kinematic_consistency,
        cfg.validator_tol);
    if (result.selected_validation_report.status == StatusCode::kOk) {
      result.mrm_fully_certified = true;
      result.status = StatusCode::kOk;
      result.diagnostic =
          "全部常规候选不可行，已切换至通过全量硬安全认证的 MRM 受控停车轨迹";
      return result;
    }
  } else {
    // 即使局部 MRM 走廊亦无法构造（例如瞬时不可避碰撞）：返回动力学校验报告并补充真实碰撞诊断
    result.selected_validation_report = validator.validateKinematicsAndDynamics(
        mrm_traj, request.truck_params, request.dynamic_limits, cfg.check_kinematic_consistency,
        cfg.validator_tol);
    augmentMrmCollisionReport(mrm_traj, request.truck_params, request.ref_line,
                              request.static_obstacles, primary_cache.dynamic_sets,
                              request.time_grid, cfg.validator_tol,
                              result.selected_validation_report);
    result.selected_validation_report.status = StatusCode::kEmptyCorridor;
    result.selected_validation_report.diagnostic =
        "局部 MRM 走廊不可行，当前场景无可认证无碰撞停靠空间，输出最小风险制动轨迹";
  }

  result.mrm_fully_certified = false;
  result.status = StatusCode::kSolverInfeasible;
  result.diagnostic =
      "全部候选及 MRM 均无法满足全时域硬安全认证，已输出动力学可行最小风险制动轨迹并上报不可行";
  return result;
}

}  // namespace sando_core
