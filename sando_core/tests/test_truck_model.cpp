#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <Eigen/Core>

#include "sando_core/road_types.hpp"
#include "sando_core/truck_model.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ConvexPolygon2D;
using sando_core::ReferenceLine2D;
using sando_core::StatusCode;
using sando_core::SteadyTurnMetrics;
using sando_core::TruckControl2D;
using sando_core::TruckDynamicLimits;
using sando_core::TruckFootprints2D;
using sando_core::TruckKinematicModel;
using sando_core::TruckParameters;
using sando_core::TruckState2D;
using sando_core::TruckSweptEnvelope2D;
using sando_core::TruckTrajectory2D;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

TruckParameters paramsWithHitch(double hitch_offset_m) {
  TruckParameters params = TruckParameters::default49tSemiTrailer();
  params.hitch_offset_m = hitch_offset_m;
  return params;
}

Eigen::Vector2d headingDir(double heading_rad) {
  return Eigen::Vector2d(std::cos(heading_rad), std::sin(heading_rad));
}

std::vector<TruckControl2D> constantControls(std::size_t count, double accel, double steer_rate) {
  TruckControl2D u;
  u.accel_mps2 = accel;
  u.steer_rate_radps = steer_rate;
  return std::vector<TruckControl2D>(count, u);
}

struct SteadyTruth {
  double articulation_rad{0.0};
  double trailer_radius_m{0.0};
};

// 稳态铰接角解析真值：R_1 sin(beta) + x_hitch cos(beta) = L_2。
// 用半角正切 t = tan(beta/2) 独立求解：t = (R_1 - R_2) / (x_hitch + L_2)，R_2 = sqrt(R_1^2 + x_hitch^2 - L_2^2)。
SteadyTruth analyticSteadyTurn(double r1, double hitch_offset_m, double l2) {
  SteadyTruth out;
  out.trailer_radius_m = std::sqrt(r1 * r1 + hitch_offset_m * hitch_offset_m - l2 * l2);
  const double t = (r1 - out.trailer_radius_m) / (hitch_offset_m + l2);
  out.articulation_rad = 2.0 * std::atan(t);
  return out;
}

}  // namespace

// 用例 1：49 t 牵引半挂参数、几何长度与局部包络（含非法参数拒绝）
SANDO_TEST(truck_model, default_49t_parameters_and_geometry_lengths) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  SANDO_CHECK(params.isValid());
  SANDO_CHECK_NEAR(params.mass_kg, 49000.0, 1e-9);
  SANDO_CHECK_NEAR(params.tractor_wheelbase_m, 4.2, 1e-12);
  SANDO_CHECK_NEAR(params.hitch_offset_m, -0.3, 1e-12);
  SANDO_CHECK_NEAR(params.tractorLengthM(), 7.5, 1e-12);
  SANDO_CHECK_NEAR(params.trailerLengthM(), 13.0, 1e-12);
  // 列车直立纵向总长：牵引车前保险杠 +5.8 至挂车尾 -11.8（第五轮搭接计入）
  SANDO_CHECK_NEAR(params.totalStraightLengthM(), 17.6, 1e-12);
  SANDO_CHECK_NEAR(params.totalStraightLengthM(), 7.5 + 13.0 - 2.9, 1e-12);

  const ConvexPolygon2D tractor = params.tractorLocalFootprint();
  const ConvexPolygon2D trailer = params.trailerLocalFootprint();
  SANDO_CHECK(tractor.isValid());
  SANDO_CHECK(trailer.isValid());
  SANDO_CHECK_EQ(tractor.vertices.size(), std::size_t{4});
  SANDO_CHECK_EQ(trailer.vertices.size(), std::size_t{4});
  SANDO_CHECK_NEAR(tractor.signedArea(), 7.5 * 2.55, 1e-12);
  SANDO_CHECK_NEAR(trailer.signedArea(), 13.0 * 2.55, 1e-12);
  // 牵引车局部系原点在后轴中点：前悬 +5.8、后悬 -1.7、半宽 ±1.275
  SANDO_CHECK_NEAR(tractor.supportMax(Eigen::Vector2d(1.0, 0.0)), 5.8, 1e-12);
  SANDO_CHECK_NEAR(tractor.supportMin(Eigen::Vector2d(1.0, 0.0)), -1.7, 1e-12);
  SANDO_CHECK_NEAR(tractor.supportMax(Eigen::Vector2d(0.0, 1.0)), 1.275, 1e-12);
  SANDO_CHECK_NEAR(tractor.supportMin(Eigen::Vector2d(0.0, 1.0)), -1.275, 1e-12);
  // 挂车局部系原点在挂车后轴中点：牵引销前悬 1.5 + L_2 9.0 = 10.5、后悬 -2.5
  SANDO_CHECK_NEAR(trailer.supportMax(Eigen::Vector2d(1.0, 0.0)), 10.5, 1e-12);
  SANDO_CHECK_NEAR(trailer.supportMin(Eigen::Vector2d(1.0, 0.0)), -2.5, 1e-12);
  SANDO_CHECK_NEAR(trailer.supportMax(Eigen::Vector2d(0.0, 1.0)), 1.275, 1e-12);

  TruckParameters bad = params;
  bad.tractor_wheelbase_m = -1.0;
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.trailer_wheelbase_m = 0.0;
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.hitch_offset_m = -1.8;  // 越过牵引车后悬 -1.7 边界
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.hitch_offset_m = 5.9;  // 越过牵引车前悬 5.8 边界
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.hitch_offset_m = kNaN;
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.mass_kg = kNaN;
  SANDO_CHECK(!bad.isValid());
  bad = params;
  bad.trailer_half_width_m = -1.0;
  SANDO_CHECK(!bad.isValid());
}

// 用例 2：RK4 数值积分对表稳态圆周解析真值（含正/负/零牵引销偏移）
SANDO_TEST(truck_model, rk4_matches_steady_state_circular_off_tracking_for_signed_hitch_offsets) {
  const double r1 = 15.0;
  const double v = 5.0;
  const double dt = 0.01;
  const std::size_t steps = 4000;
  const double hitch_offsets[3] = {-0.3, 0.0, 0.4};

  for (int i = 0; i < 3; ++i) {
    const TruckParameters params = paramsWithHitch(hitch_offsets[i]);
    SANDO_CHECK(params.isValid());
    const double delta = std::atan(params.tractor_wheelbase_m / r1);
    const SteadyTruth truth =
        analyticSteadyTurn(r1, hitch_offsets[i], params.trailer_wheelbase_m);

    SteadyTurnMetrics metrics;
    SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(r1, params, metrics),
                       StatusCode::kOk);
    SANDO_CHECK_NEAR(metrics.tractor_turn_radius_m, r1, 1e-12);
    SANDO_CHECK_NEAR(metrics.trailer_turn_radius_m, truth.trailer_radius_m, 1e-10);
    SANDO_CHECK_NEAR(metrics.steady_articulation_rad, truth.articulation_rad, 1e-10);
    SANDO_CHECK_NEAR(metrics.off_tracking_m, r1 - truth.trailer_radius_m, 1e-10);

    TruckState2D init;
    init.v = v;
    init.delta = delta;
    init.psi_t = 0.0;
    TruckTrajectory2D traj;
    SANDO_CHECK_STATUS(
        TruckKinematicModel::rollout(init, constantControls(steps, 0.0, 0.0), dt, 0.0, params, traj),
        StatusCode::kOk);
    SANDO_CHECK_EQ(traj.points.size(), steps + 1);

    const TruckState2D& fin = traj.points.back().state;
    const Eigen::Vector2d center(0.0, r1);
    SANDO_CHECK_NEAR((fin.tractorPos() - center).norm(), r1, 1e-6);
    SANDO_CHECK_NEAR(fin.tractorCurvature(params), 1.0 / r1, 1e-12);

    const TruckFootprints2D fp = TruckKinematicModel::computeFootprints(fin, params);
    SANDO_CHECK(fp.isValid());
    const double r2_num = (fp.trailer_rear_axle_pos - center).norm();
    SANDO_CHECK_NEAR(r2_num, truth.trailer_radius_m, 1e-3);
    SANDO_CHECK_NEAR(fin.articulationRad(), truth.articulation_rad, 1e-3);
    SANDO_CHECK_NEAR(r1 - r2_num, metrics.off_tracking_m, 1e-3);
    // 稳态：挂车横摆角速度与牵引车一致，铰接角速率归零
    SANDO_CHECK_NEAR(fin.articulationRate(params), 0.0, 1e-3);
    SANDO_CHECK_NEAR(fin.trailerYawRate(params), fin.tractorYawRate(params), 1e-3);
  }
}

// 用例 3：挂车尾部外摆与内轮差指标、几何不可行半径拒绝
SANDO_TEST(truck_model, trailer_tail_swing_and_off_tracking_metrics) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const double r1 = 15.0;
  SteadyTurnMetrics m;
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(r1, params, m),
                     StatusCode::kOk);
  SANDO_CHECK(m.trailer_tail_outer_radius_m > m.trailer_turn_radius_m + params.trailer_half_width_m);
  SANDO_CHECK_NEAR(m.trailer_tail_outer_radius_m,
                   std::hypot(m.trailer_turn_radius_m + params.trailer_half_width_m,
                              params.trailer_rear_overhang_m),
                   1e-12);
  SANDO_CHECK_NEAR(m.tractor_front_outer_radius_m,
                   std::hypot(r1 + params.tractor_half_width_m,
                              params.tractor_front_overhang_m),
                   1e-12);
  SANDO_CHECK(m.swept_path_width_m > 2.0 * params.tractor_half_width_m);
  SANDO_CHECK_NEAR(m.swept_path_width_m,
                   std::max(m.tractor_front_outer_radius_m, m.trailer_tail_outer_radius_m) -
                       std::max(0.0, m.trailer_turn_radius_m - params.trailer_half_width_m),
                   1e-12);
  SANDO_CHECK(m.off_tracking_m > 0.0);
  SANDO_CHECK_NEAR(m.off_tracking_m, r1 - m.trailer_turn_radius_m, 1e-12);

  SteadyTurnMetrics bad;
  // R_1^2 + x_hitch^2 <= L_2^2：挂车后轴无法落在圆周上
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(8.0, params, bad),
                     StatusCode::kInvalidInput);
  const double r_edge = std::sqrt(81.0 - params.hitch_offset_m * params.hitch_offset_m);
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(r_edge, params, bad),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(0.0, params, bad),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(-3.0, params, bad),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(kNaN, params, bad),
                     StatusCode::kInvalidInput);
}

// 用例 4：60-80 km/h 曲率边界与含气压滞后的制动距离
SANDO_TEST(truck_model, highway_60_to_80_kmh_curvature_and_stopping_bounds) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  SANDO_CHECK(limits.isValid());

  const double v60 = 60.0 / 3.6;
  const double v80 = 80.0 / 3.6;
  SANDO_CHECK_NEAR(v60, 16.6666666666667, 1e-9);
  SANDO_CHECK_NEAR(v80, 22.2222222222222, 1e-9);

  const double r60 = limits.minTurningRadiusAtSpeedM(v60, params);
  const double r80 = limits.minTurningRadiusAtSpeedM(v80, params);
  // 防侧翻横向加速度门限 v^2 / a_y,max 支配转向几何、曲率与横摆角速度约束
  SANDO_CHECK_NEAR(r60, v60 * v60 / limits.max_lateral_accel_mps2, 1e-9);
  SANDO_CHECK_NEAR(r80, v80 * v80 / limits.max_lateral_accel_mps2, 1e-9);
  SANDO_CHECK_NEAR(r60, 111.111111111111, 1e-6);
  SANDO_CHECK_NEAR(r80, 197.530864197531, 1e-6);
  SANDO_CHECK(r60 > params.tractor_wheelbase_m / std::tan(limits.max_steer_rad));
  SANDO_CHECK(r60 > 1.0 / limits.max_curvature_inv_m);
  SANDO_CHECK(r60 > v60 / limits.max_yaw_rate_radps);
  SANDO_CHECK(r80 > r60);

  SANDO_CHECK(limits.maxCurvatureAtSpeedInvM(v80, params) <
              limits.maxCurvatureAtSpeedInvM(v60, params));
  double prev_kappa = std::numeric_limits<double>::infinity();
  for (int k = 0; k <= 40; ++k) {
    const double speed = 5.0 + 0.5 * static_cast<double>(k);
    const double kappa = limits.maxCurvatureAtSpeedInvM(speed, params);
    SANDO_CHECK(kappa <= prev_kappa + 1e-15);
    SANDO_CHECK_NEAR(kappa, 1.0 / limits.minTurningRadiusAtSpeedM(speed, params), 1e-12);
    prev_kappa = kappa;
  }

  const double lag = limits.brake_actuation_lag_sec;
  const double brake = limits.max_brake_mps2;
  SANDO_CHECK_NEAR(lag, 0.4, 1e-12);
  SANDO_CHECK_NEAR(limits.minStoppingDistanceM(v60), v60 * lag + v60 * v60 / (2.0 * brake),
                   1e-12);
  SANDO_CHECK_NEAR(limits.minStoppingDistanceM(v80), v80 * lag + v80 * v80 / (2.0 * brake),
                   1e-12);
  SANDO_CHECK_NEAR(limits.minStoppingDistanceM(v60), 41.3888888888889, 1e-6);
  SANDO_CHECK_NEAR(limits.minStoppingDistanceM(v80), 70.6172839506173, 1e-6);
  SANDO_CHECK(limits.minStoppingDistanceM(v80) > limits.minStoppingDistanceM(v60));
  // 忽略气压滞后会低估约 6.7 m（60 km/h）与 8.9 m（80 km/h）
  SANDO_CHECK(limits.minStoppingDistanceM(v60) - v60 * v60 / (2.0 * brake) > 6.6);
  SANDO_CHECK(limits.minStoppingDistanceM(v80) - v80 * v80 / (2.0 * brake) > 8.8);
}

// 用例 5：双刚体包络与牵引销铰接连续性
SANDO_TEST(truck_model, dual_body_footprints_hitch_continuity_under_articulation) {
  const TruckParameters params = paramsWithHitch(-0.3);
  TruckState2D state;
  state.x = 3.0;
  state.y = -4.0;
  state.psi = 0.5;
  state.psi_t = -0.2;
  state.v = 10.0;
  state.delta = 0.12;
  SANDO_CHECK(state.isValid());
  SANDO_CHECK_NEAR(state.articulationRad(), 0.7, 1e-12);

  const TruckFootprints2D fp = TruckKinematicModel::computeFootprints(state, params);
  SANDO_CHECK(fp.isValid());
  const Eigen::Vector2d tractor_dir = headingDir(state.psi);
  const Eigen::Vector2d trailer_dir = headingDir(state.psi_t);
  const Eigen::Vector2d hitch_expect = state.tractorPos() + params.hitch_offset_m * tractor_dir;
  SANDO_CHECK_NEAR((fp.hitch_pos - hitch_expect).norm(), 0.0, 1e-12);
  // 牵引销同时位于挂车后轴沿 psi_t 前移 L_2 处（同一空间点、两个刚体各自表述）
  SANDO_CHECK_NEAR((fp.hitch_pos - (fp.trailer_rear_axle_pos + params.trailer_wheelbase_m * trailer_dir))
                       .norm(),
                   0.0, 1e-12);
  SANDO_CHECK_NEAR(
      (fp.trailer_rear_axle_pos - (hitch_expect - params.trailer_wheelbase_m * trailer_dir))
          .norm(),
      0.0, 1e-12);
  SANDO_CHECK_NEAR((fp.hitch_pos - state.tractorPos()).norm(), std::abs(params.hitch_offset_m),
                   1e-12);

  SANDO_CHECK_EQ(fp.tractor.vertices.size(), std::size_t{4});
  SANDO_CHECK_EQ(fp.trailer.vertices.size(), std::size_t{4});
  SANDO_CHECK_NEAR(fp.tractor.signedArea(), 7.5 * 2.55, 1e-12);
  SANDO_CHECK_NEAR(fp.trailer.signedArea(), 13.0 * 2.55, 1e-12);
  // 第五轮牵引销位于牵引车车架包络内
  SANDO_CHECK(fp.tractor.contains(fp.hitch_pos, 1e-9));

  // 改变铰接角不改变两刚体包络面积（刚体不变形，只换航向）
  TruckState2D folded = state;
  folded.psi_t = state.psi - 0.9;
  SANDO_CHECK_NEAR(folded.articulationRad(), 0.9, 1e-12);
  const TruckFootprints2D fp2 = TruckKinematicModel::computeFootprints(folded, params);
  SANDO_CHECK(fp2.isValid());
  SANDO_CHECK_NEAR(fp2.tractor.signedArea(), fp.tractor.signedArea(), 1e-12);
  SANDO_CHECK_NEAR(fp2.trailer.signedArea(), fp.trailer.signedArea(), 1e-12);
  SANDO_CHECK_NEAR((fp2.hitch_pos - (folded.tractorPos() + params.hitch_offset_m * tractor_dir))
                       .norm(),
                   0.0, 1e-12);
}

// 用例 6：圆弧转弯扫掠凸包包含相邻步全部顶点，并量化内轮差与外摆
SANDO_TEST(truck_model,
           swept_envelope_convex_hull_encloses_step_endpoints_and_measures_off_tracking) {
  const TruckParameters params = paramsWithHitch(-0.3);
  const double r1 = 15.0;
  const double v = 5.0;
  const double dt = 0.01;
  const std::size_t steps = 1000;
  const double delta = std::atan(params.tractor_wheelbase_m / r1);

  SteadyTurnMetrics metrics;
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSteadyTurnMetrics(r1, params, metrics),
                     StatusCode::kOk);

  // 从稳态铰接角起步，保证整条 rollout 处于稳态圆周上
  TruckState2D init;
  init.v = v;
  init.delta = delta;
  init.psi_t = -metrics.steady_articulation_rad;
  TruckTrajectory2D traj;
  SANDO_CHECK_STATUS(
      TruckKinematicModel::rollout(init, constantControls(steps, 0.0, 0.0), dt, 0.0, params, traj),
      StatusCode::kOk);
  SANDO_CHECK(traj.isValid());
  SANDO_CHECK_NEAR(traj.totalDurationSec(), static_cast<double>(steps) * dt, 1e-12);

  // 参考线：牵引车后轴中点的稳态圆周路径（覆盖整段航向并留出挂车滞后余量）
  std::vector<Eigen::Vector2d> waypoints;
  std::vector<double> left_widths;
  std::vector<double> right_widths;
  for (double psi = -1.0; psi <= 4.6 + 1e-12; psi += 0.02) {
    waypoints.push_back(Eigen::Vector2d(r1 * std::sin(psi), r1 - r1 * std::cos(psi)));
    left_widths.push_back(3.0);
    right_widths.push_back(3.0);
  }
  ReferenceLine2D ref;
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints, left_widths, right_widths, ref),
                     StatusCode::kOk);
  SANDO_CHECK(ref.isValid());

  TruckSweptEnvelope2D env;
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSweptEnvelope(traj, params, &ref, env),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(env.footprints.size(), steps + 1);
  SANDO_CHECK_EQ(env.tractor_step_hulls.size(), steps);
  SANDO_CHECK_EQ(env.trailer_step_hulls.size(), steps);

  for (std::size_t k = 0; k < env.tractor_step_hulls.size(); ++k) {
    SANDO_CHECK(env.tractor_step_hulls[k].isValid());
    SANDO_CHECK(env.trailer_step_hulls[k].isValid());
    for (const auto& p : env.footprints[k].tractor.vertices) {
      SANDO_CHECK(env.tractor_step_hulls[k].contains(p, 1e-9));
    }
    for (const auto& p : env.footprints[k + 1].tractor.vertices) {
      SANDO_CHECK(env.tractor_step_hulls[k].contains(p, 1e-9));
    }
    for (const auto& p : env.footprints[k].trailer.vertices) {
      SANDO_CHECK(env.trailer_step_hulls[k].contains(p, 1e-9));
    }
    for (const auto& p : env.footprints[k + 1].trailer.vertices) {
      SANDO_CHECK(env.trailer_step_hulls[k].contains(p, 1e-9));
    }
  }

  // 稳态内轮差约 R_1 - R_2 ~= 3.0 m；max_outer_excursion_m 为全部顶点 max(|l|)，
  // 在 R_1 = 15 m 急弯下由挂车内侧后角切入量 R_1 - hypot(R_2 - W_2/2, L_{2r}) = 3.9835 m 主导
  const double expected_outer_swing =
      std::max(metrics.tractor_front_outer_radius_m, metrics.trailer_tail_outer_radius_m) - r1;
  const double expected_inner_vertex_cut_in =
      r1 - std::hypot(metrics.trailer_turn_radius_m - params.trailer_half_width_m,
                      params.trailer_rear_overhang_m);
  SANDO_CHECK(env.max_off_tracking_m > 0.5);
  SANDO_CHECK_NEAR(env.max_off_tracking_m, metrics.off_tracking_m, 0.05);
  SANDO_CHECK(env.max_outer_excursion_m > params.tractor_half_width_m);
  SANDO_CHECK_NEAR(env.max_outer_excursion_m,
                   std::max(expected_outer_swing, expected_inner_vertex_cut_in), 0.02);
}

// 用例 7：RK4 传播、rollout 与扫掠包络的非法输入拒绝
SANDO_TEST(truck_model, invalid_inputs_rejected_for_rk4_rollout_and_envelope) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  TruckState2D state;
  state.v = 5.0;
  state.delta = 0.1;
  const TruckControl2D zero_control;
  TruckState2D next;

  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, zero_control, 0.01, params, next),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, zero_control, 0.0, params, next),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, zero_control, -0.1, params, next),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, zero_control, kNaN, params, next),
                     StatusCode::kInvalidInput);

  TruckState2D nan_state = state;
  nan_state.x = kNaN;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(nan_state, zero_control, 0.01, params, next),
                     StatusCode::kInvalidInput);
  nan_state = state;
  nan_state.psi_t = kNaN;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(nan_state, zero_control, 0.01, params, next),
                     StatusCode::kInvalidInput);
  TruckControl2D nan_control;
  nan_control.accel_mps2 = kNaN;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, nan_control, 0.01, params, next),
                     StatusCode::kInvalidInput);
  nan_control = zero_control;
  nan_control.steer_rate_radps = kNaN;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, nan_control, 0.01, params, next),
                     StatusCode::kInvalidInput);

  // 前轮转角接近 +/-pi/2（tan 发散）
  TruckState2D steep = state;
  steep.delta = 0.5 * sando_core::kPi - 5e-4;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(steep, zero_control, 0.01, params, next),
                     StatusCode::kInvalidInput);
  steep.delta = -(0.5 * sando_core::kPi - 5e-4);
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(steep, zero_control, 0.01, params, next),
                     StatusCode::kInvalidInput);
  TruckState2D ramp = state;
  ramp.delta = 1.0;
  TruckControl2D fast_steer;
  fast_steer.steer_rate_radps = 1.0;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(ramp, fast_steer, 0.6, params, next),
                     StatusCode::kInvalidInput);

  TruckParameters bad_params = params;
  bad_params.tractor_wheelbase_m = -1.0;
  SANDO_CHECK_STATUS(TruckKinematicModel::stepRK4(state, zero_control, 0.01, bad_params, next),
                     StatusCode::kInvalidInput);

  TruckTrajectory2D traj;
  SANDO_CHECK_STATUS(TruckKinematicModel::rollout(state, {}, 0.01, 0.0, params, traj),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(
      TruckKinematicModel::rollout(state, constantControls(3, 0.0, 0.0), 0.0, 0.0, params, traj),
      StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(
      TruckKinematicModel::rollout(nan_state, constantControls(3, 0.0, 0.0), 0.01, 0.0, params, traj),
      StatusCode::kInvalidInput);
  std::vector<TruckControl2D> bad_seq = constantControls(3, 0.0, 0.0);
  bad_seq[1].accel_mps2 = kNaN;
  SANDO_CHECK_STATUS(TruckKinematicModel::rollout(state, bad_seq, 0.01, 0.0, params, traj),
                     StatusCode::kInvalidInput);

  SANDO_CHECK_STATUS(
      TruckKinematicModel::rollout(state, constantControls(4, 0.0, 0.0), 0.01, 0.0, params, traj),
      StatusCode::kOk);

  TruckSweptEnvelope2D env;
  ReferenceLine2D empty_ref;
  SANDO_CHECK(!empty_ref.isValid());
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSweptEnvelope(traj, params, &empty_ref, env),
                     StatusCode::kInvalidInput);
  TruckTrajectory2D empty_traj;
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSweptEnvelope(empty_traj, params, nullptr, env),
                     StatusCode::kInvalidInput);
  TruckTrajectory2D broken_traj = traj;
  broken_traj.points[1].t_sec = broken_traj.points[0].t_sec;
  SANDO_CHECK(!broken_traj.isValid());
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSweptEnvelope(broken_traj, params, nullptr, env),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(TruckKinematicModel::computeSweptEnvelope(traj, params, nullptr, env),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(env.footprints.size(), std::size_t{5});
  SANDO_CHECK_EQ(env.tractor_step_hulls.size(), std::size_t{4});
}

SANDO_TEST_MAIN()
