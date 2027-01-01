#include <Eigen/Core>

#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ConvexPolygon2D;
using sando_core::CorridorMode;
using sando_core::DynamicRoadObstacle2D;
using sando_core::ReferenceLine2D;
using sando_core::RoadCorridorBuilder2D;
using sando_core::RoadCorridorBuildConfig2D;
using sando_core::RoadReachabilityEngine2D;
using sando_core::RoadReachabilitySet2D;
using sando_core::RoadTopologyBranch;
using sando_core::StaticRoadObstacle2D;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;
using sando_core::TimeLayeredRoadCorridor2D;
using sando_core::TruckControl2D;
using sando_core::TruckDynamicLimits;
using sando_core::TruckKinematicModel;
using sando_core::TruckParameters;
using sando_core::TruckSafetyValidator;
using sando_core::TruckState2D;
using sando_core::TruckTrajectory2D;
using sando_core::TruckTrajectoryPoint2D;
using sando_core::TruckValidationReport;
using sando_core::TruckValidatorTolerance;

constexpr double kPi = sando_core::kPi;

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

TruckControl2D control(double accel, double steer_rate) {
  TruckControl2D c;
  c.accel_mps2 = accel;
  c.steer_rate_radps = steer_rate;
  return c;
}

std::vector<TruckControl2D> constantControls(size_t count, double accel, double steer_rate) {
  return std::vector<TruckControl2D>(count, control(accel, steer_rate));
}

TruckTrajectory2D rolloutOrFail(const TruckState2D& initial,
                                const std::vector<TruckControl2D>& controls,
                                double dt,
                                double t_start,
                                const TruckParameters& params) {
  TruckTrajectory2D traj;
  SANDO_CHECK_STATUS(TruckKinematicModel::rollout(initial, controls, dt, t_start, params, traj),
                     StatusCode::kOk);
  return traj;
}

double steadyArticulationRad(double radius_m, const TruckParameters& params) {
  sando_core::SteadyTurnMetrics metrics;
  SANDO_CHECK_STATUS(
      TruckKinematicModel::computeSteadyTurnMetrics(radius_m, params, metrics), StatusCode::kOk);
  return metrics.steady_articulation_rad;
}

TruckState2D makeArcState(const Eigen::Vector2d& center,
                          double radius_m,
                          double theta,
                          double speed_mps,
                          const TruckParameters& params,
                          double beta_rad) {
  TruckState2D state;
  state.x = center.x() + radius_m * std::cos(theta);
  state.y = center.y() + radius_m * std::sin(theta);
  state.psi = sando_core::wrapAnglePi(theta + 0.5 * kPi);
  state.v = speed_mps;
  state.delta = std::atan(params.tractor_wheelbase_m / radius_m);
  state.psi_t = sando_core::wrapAnglePi(state.psi - beta_rad);
  return state;
}

std::vector<Eigen::Vector2d> makeArcWaypoints(const Eigen::Vector2d& center,
                                              double radius_m,
                                              double theta_start,
                                              double theta_end,
                                              int num_segments) {
  std::vector<Eigen::Vector2d> waypoints;
  waypoints.reserve(static_cast<size_t>(num_segments) + 1);
  for (int i = 0; i <= num_segments; ++i) {
    const double theta = theta_start + (theta_end - theta_start) *
                                            static_cast<double>(i) /
                                            static_cast<double>(num_segments);
    waypoints.push_back(center + radius_m * V2(std::cos(theta), std::sin(theta)));
  }
  return waypoints;
}

ReferenceLine2D makeRef(const std::vector<Eigen::Vector2d>& waypoints,
                        double left_width_m,
                        double right_width_m) {
  ReferenceLine2D ref;
  const std::vector<double> left(waypoints.size(), left_width_m);
  const std::vector<double> right(waypoints.size(), right_width_m);
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints, left, right, ref), StatusCode::kOk);
  SANDO_CHECK(ref.isValid());
  return ref;
}

RoadTopologyBranch makeBranch(const std::vector<Eigen::Vector2d>& waypoints) {
  RoadTopologyBranch branch;
  branch.branch_id = 0;
  branch.label = "lane";
  branch.waypoints = waypoints;
  return branch;
}

TimeLayerGrid singleLayerGrid(double end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = {end_sec};
  return grid;
}

RoadCorridorBuildConfig2D staticConfig() {
  RoadCorridorBuildConfig2D cfg;
  cfg.mode = CorridorMode::kStaticOnly;
  cfg.local_lon_margin_m = 8.0;
  cfg.local_lat_margin_m = 8.0;
  cfg.map_min_m = V2(-500.0, -500.0);
  cfg.map_max_m = V2(500.0, 500.0);
  cfg.safety_margin_m = 0.0;
  cfg.default_heading_tol_rad = 0.15;
  return cfg;
}

ConvexPolygon2D smallEgo() { return ConvexPolygon2D::fromAsymmetricBox(0.5, 0.5, 0.5); }

StaticRoadObstacle2D makeBoxObstacle(int id,
                                     const Eigen::Vector2d& center,
                                     double heading_rad,
                                     double half_length_m,
                                     double half_width_m) {
  StaticRoadObstacle2D obstacle;
  obstacle.id = id;
  obstacle.polygon = ConvexPolygon2D::fromOrientedBox(center, heading_rad, half_length_m,
                                                      half_width_m);
  SANDO_CHECK(obstacle.isValid());
  return obstacle;
}

RoadReachabilitySet2D makeDynamicSet(int id,
                                     const Eigen::Vector2d& center,
                                     double half_length_m,
                                     double half_width_m) {
  DynamicRoadObstacle2D obstacle;
  obstacle.id = id;
  obstacle.stamp_sec = 0.0;
  obstacle.center_m = center;
  obstacle.heading_rad = 0.0;
  obstacle.half_length_m = half_length_m;
  obstacle.half_width_m = half_width_m;
  obstacle.v_lon_max_mps = 0.0;
  obstacle.v_lat_max_mps = 0.0;
  SANDO_CHECK(obstacle.isValid());

  std::vector<RoadReachabilitySet2D> sets;
  SANDO_CHECK_STATUS(
      RoadReachabilityEngine2D{}.computeLayerReachability({obstacle}, singleLayerGrid(11.0), 100.0,
                                                          sets),
      StatusCode::kOk);
  SANDO_CHECK_EQ(sets.size(), static_cast<size_t>(1));
  SANDO_CHECK_EQ(sets[0].obstacles.size(), static_cast<size_t>(1));
  return sets[0];
}

TruckTrajectory2D makeStraightTrajectory(double x0, double speed, double dt, size_t num_steps) {
  TruckState2D initial;
  initial.x = x0;
  initial.y = 0.0;
  initial.psi = 0.0;
  initial.v = speed;
  initial.delta = 0.0;
  initial.psi_t = 0.0;
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  return rolloutOrFail(initial, constantControls(num_steps, 0.0, 0.0), dt, 0.0, params);
}

}  // namespace

// 1. 72 km/h (20 m/s) 大半径弯道（R = 250 m）RK4 轨迹满足 49 t 全部 12 项约束与运动学一致性。
SANDO_TEST(truck_validator, highway_cruise_and_gentle_curve_pass_all_49t_limits) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double radius = 250.0;
  const double speed = 20.0;
  const Eigen::Vector2d center(0.0, radius);
  const double beta = steadyArticulationRad(radius, params);

  const TruckState2D initial = makeArcState(center, radius, -0.5 * kPi, speed, params, beta);
  const TruckTrajectory2D traj =
      rolloutOrFail(initial, constantControls(200, 0.0, 0.0), 0.05, 0.0, params);
  SANDO_CHECK(traj.isValid());

  const TruckValidationReport report =
      TruckSafetyValidator{}.validateKinematicsAndDynamics(traj, params, limits, true);
  SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  SANDO_CHECK(report.max_speed_violation_mps <= 0.0);
  SANDO_CHECK(report.max_lon_accel_violation_mps2 <= 0.0);
  SANDO_CHECK(report.max_jerk_violation_mps3 <= 0.0);
  SANDO_CHECK(report.max_steer_violation_rad <= 0.0);
  SANDO_CHECK(report.max_steer_rate_violation_radps <= 0.0);
  SANDO_CHECK(report.max_steer_accel_violation_radps2 <= 0.0);
  SANDO_CHECK(report.max_curvature_violation_inv_m <= 0.0);
  SANDO_CHECK(report.max_yaw_rate_violation_radps <= 0.0);
  SANDO_CHECK(report.max_lateral_accel_violation_mps2 <= 0.0);
  SANDO_CHECK(report.max_tire_friction_violation <= 0.0);
  SANDO_CHECK(report.max_articulation_violation_rad <= 0.0);
  SANDO_CHECK(report.max_articulation_rate_violation_radps <= 0.0);
  SANDO_CHECK(report.max_kinematic_residual <= 1e-6);
}

// 2. 逐项单点超限反例：超速、加/制动、jerk、转向角加速度、侧翻横向加速度与 Kamm 附着椭圆。
SANDO_TEST(truck_validator, dynamic_and_tire_friction_limits_enforced) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const TruckSafetyValidator validator;

  // 80 km/h 超速（24 m/s > 22.22 m/s）。
  {
    const TruckTrajectory2D traj = makeStraightTrajectory(0.0, 24.0, 0.05, 20);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_speed_violation_mps > 0.0);
  }

  // 49 t 加速超限（+1.8 m/s^2 > 1.2）。
  {
    TruckState2D initial;
    initial.x = 0.0;
    initial.v = 10.0;
    const TruckTrajectory2D traj =
        rolloutOrFail(initial, constantControls(20, 1.8, 0.0), 0.05, 0.0, params);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_lon_accel_violation_mps2 > 0.0);
  }

  // 49 t 制动超限（-4.5 m/s^2，幅值 > 4.0）。
  {
    TruckState2D initial;
    initial.x = 0.0;
    initial.v = 10.0;
    const TruckTrajectory2D traj =
        rolloutOrFail(initial, constantControls(20, -4.5, 0.0), 0.05, 0.0, params);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_lon_accel_violation_mps2 > 0.0);
  }

  // 纵向 jerk 超限：0.1 s 内加速度从 0 跳变到 1.0 m/s^2（jerk = 10 > 2.5）。
  {
    TruckState2D initial;
    initial.x = 0.0;
    initial.v = 10.0;
    const std::vector<TruckControl2D> controls{
        control(0.0, 0.0), control(0.0, 0.0), control(1.0, 0.0),
        control(0.0, 0.0), control(0.0, 0.0)};
    const TruckTrajectory2D traj = rolloutOrFail(initial, controls, 0.1, 0.0, params);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_jerk_violation_mps3 > 0.0);
  }

  // 转向角加速度超限：0.1 s 内转向角速率从 0 跳变到 0.4 rad/s（4 > 1.5）。
  {
    TruckState2D initial;
    initial.x = 0.0;
    initial.v = 10.0;
    const std::vector<TruckControl2D> controls{
        control(0.0, 0.0), control(0.0, 0.0), control(0.0, 0.4),
        control(0.0, 0.0), control(0.0, 0.0)};
    const TruckTrajectory2D traj = rolloutOrFail(initial, controls, 0.1, 0.0, params);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_steer_accel_violation_radps2 > 0.0);
  }

  // 80 km/h 急弯侧翻横向加速度超限：v = 22 m/s, R = 150 m => a_y = 3.23 > 2.5。
  {
    const double radius = 150.0;
    const double speed = 22.0;
    const Eigen::Vector2d center(0.0, radius);
    const double beta = steadyArticulationRad(radius, params);
    const TruckState2D initial = makeArcState(center, radius, -0.5 * kPi, speed, params, beta);
    const TruckTrajectory2D traj =
        rolloutOrFail(initial, constantControls(20, 0.0, 0.0), 0.05, 0.0, params);
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_lateral_accel_violation_mps2 > 0.0);
  }

  // Kamm 轮胎附着椭圆：单项均合法，纵横向合成后椭圆范数 > 1。
  {
    const double radius = 112.5;
    const double speed = 15.0;
    const Eigen::Vector2d center(0.0, radius);
    const double beta = steadyArticulationRad(radius, params);

    // 单独制动 -3.5 m/s^2：合法。
    {
      TruckState2D initial;
      initial.x = 0.0;
      initial.v = speed;
      const TruckTrajectory2D traj =
          rolloutOrFail(initial, constantControls(10, -3.5, 0.0), 0.05, 0.0, params);
      const TruckValidationReport report =
          validator.validateKinematicsAndDynamics(traj, params, limits, true);
      SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
      SANDO_CHECK(report.max_lon_accel_violation_mps2 <= 0.0);
      SANDO_CHECK(report.max_tire_friction_violation <= 0.0);
    }

    // 单独横向加速度 2.0 m/s^2：合法。
    {
      const TruckState2D initial = makeArcState(center, radius, -0.5 * kPi, speed, params, beta);
      const TruckTrajectory2D traj =
          rolloutOrFail(initial, constantControls(10, 0.0, 0.0), 0.05, 0.0, params);
      const TruckValidationReport report =
          validator.validateKinematicsAndDynamics(traj, params, limits, true);
      SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
      SANDO_CHECK(report.max_lateral_accel_violation_mps2 <= 0.0);
      SANDO_CHECK(report.max_tire_friction_violation <= 0.0);
    }

    // 同时制动 -3.5 与横向 2.0：单项不超限，但椭圆范数 1.185 > 1 被拦截。
    {
      const TruckState2D initial = makeArcState(center, radius, -0.5 * kPi, speed, params, beta);
      const TruckTrajectory2D traj =
          rolloutOrFail(initial, constantControls(10, -3.5, 0.0), 0.05, 0.0, params);
      const TruckValidationReport report =
          validator.validateKinematicsAndDynamics(traj, params, limits, true);
      SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
      SANDO_CHECK(report.max_lon_accel_violation_mps2 <= 0.0);
      SANDO_CHECK(report.max_lateral_accel_violation_mps2 <= 0.0);
      SANDO_CHECK(report.max_tire_friction_violation > 0.0);
    }
  }
}

// 3. 铰接角、铰接角速率与挂车航向篡改（非完整运动学一致性）拦截。
SANDO_TEST(truck_validator, jackknife_articulation_and_kinematic_consistency_enforced) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const TruckSafetyValidator validator;

  // 铰接角超限：|beta| = 1.3 rad > 1.15 rad。
  {
    TruckTrajectory2D traj;
    TruckTrajectoryPoint2D p0;
    p0.t_sec = 0.0;
    p0.state.x = 0.0;
    p0.state.y = 0.0;
    p0.state.psi = 0.0;
    p0.state.v = 5.0;
    p0.state.delta = 0.0;
    p0.state.psi_t = -1.3;
    p0.control = control(0.0, 0.0);
    TruckTrajectoryPoint2D p1 = p0;
    p1.t_sec = 0.1;
    traj.points = {p0, p1};
    SANDO_CHECK(traj.isValid());
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, false);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_articulation_violation_rad > 0.0);
  }

  // 铰接角速率超限：v = 10 m/s, delta = 0.5 rad, beta = 0 => 铰接角速率约 1.35 > 0.6 rad/s。
  {
    TruckTrajectory2D traj;
    TruckTrajectoryPoint2D p0;
    p0.t_sec = 0.0;
    p0.state.x = 0.0;
    p0.state.y = 0.0;
    p0.state.psi = 0.0;
    p0.state.v = 10.0;
    p0.state.delta = 0.5;
    p0.state.psi_t = 0.0;
    p0.control = control(0.0, 0.0);
    TruckTrajectoryPoint2D p1 = p0;
    p1.t_sec = 0.1;
    traj.points = {p0, p1};
    SANDO_CHECK(traj.isValid());
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, false);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_articulation_rate_violation_radps > 0.0);
  }

  // 篡改某一步挂车航向 psi_t，破坏单节铰接半挂非完整运动学方程。
  {
    TruckState2D initial;
    initial.x = 0.0;
    initial.v = 10.0;
    TruckTrajectory2D traj =
        rolloutOrFail(initial, constantControls(40, 0.0, 0.0), 0.05, 0.0, params);
    SANDO_CHECK(traj.points.size() > 10);
    traj.points[10].state.psi_t += 0.25;
    SANDO_CHECK(traj.isValid());
    const TruckValidationReport report =
        validator.validateKinematicsAndDynamics(traj, params, limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.max_kinematic_residual > 0.05);
  }
}

// 4. 宽大圆弧弯道（R = 30 m，左右路宽各 6 m）49 t 双刚体扫掠包络安全通过走廊。
SANDO_TEST(truck_validator, wide_curve_dual_body_corridor_passes) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double radius = 30.0;
  const Eigen::Vector2d center(0.0, radius);
  const double theta_start = -0.5 * kPi;
  const double theta_end = theta_start + 2.4;
  const double speed = 8.0;
  const double beta = steadyArticulationRad(radius, params);

  const std::vector<Eigen::Vector2d> waypoints =
      makeArcWaypoints(center, radius, theta_start, theta_end, 36);
  const ReferenceLine2D ref = makeRef(waypoints, 6.0, 6.0);
  const RoadTopologyBranch branch = makeBranch(waypoints);

  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, params.tractorLocalFootprint(),
                         singleLayerGrid(3.0), staticConfig(), corridor),
                     StatusCode::kOk);

  const double theta0 = theta_start + 0.8;
  const TruckState2D initial = makeArcState(center, radius, theta0, speed, params, beta);
  const TruckTrajectory2D traj =
      rolloutOrFail(initial, constantControls(30, 0.0, 0.0), 0.05, 0.0, params);
  SANDO_CHECK(traj.points.size() > 2);

  const TruckValidationReport report = TruckSafetyValidator{}.validateAgainstRoadCorridor(
      traj, params, limits, corridor, ref, {}, {}, true);
  SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  SANDO_CHECK(report.max_tractor_corridor_violation_m <= 1e-6);
  SANDO_CHECK(report.max_trailer_corridor_violation_m <= 1e-6);
  SANDO_CHECK(!report.tractor_curb_collision);
  SANDO_CHECK(!report.trailer_curb_collision);
  SANDO_CHECK(!report.tractor_obstacle_collision);
  SANDO_CHECK(!report.trailer_obstacle_collision);
}

// 5. Phase 3 标志性测试：牵引车沿参考线安全，半挂车内轮差切弯撞内侧路沿。
SANDO_TEST(truck_validator, trailer_off_tracking_clips_inner_curb_while_tractor_stays_safe) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double radius = 14.0;
  const Eigen::Vector2d center(0.0, radius);
  const double theta_start = -0.5 * kPi;
  const double theta_end = theta_start + 2.4;
  const double speed = 3.0;
  const double beta = steadyArticulationRad(radius, params);

  // 左转内侧（参考线左侧）仅 2.5 m 宽，可容纳牵引车半宽 1.275 m，但小于挂车内轮差 + 半宽约 4.5 m。
  const std::vector<Eigen::Vector2d> waypoints =
      makeArcWaypoints(center, radius, theta_start, theta_end, 28);
  const ReferenceLine2D ref = makeRef(waypoints, 2.5, 6.0);
  const RoadTopologyBranch branch = makeBranch(waypoints);

  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, smallEgo(), singleLayerGrid(5.0), staticConfig(),
                         corridor),
                     StatusCode::kOk);

  const double theta0 = theta_start + 0.9;
  const TruckState2D initial = makeArcState(center, radius, theta0, speed, params, beta);
  const TruckTrajectory2D traj =
      rolloutOrFail(initial, constantControls(80, 0.0, 0.0), 0.05, 0.0, params);

  const TruckValidationReport report = TruckSafetyValidator{}.validateAgainstRoadCorridor(
      traj, params, limits, corridor, ref, {}, {}, true);
  SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(!report.tractor_curb_collision);
  SANDO_CHECK(report.trailer_curb_collision);
  SANDO_CHECK(report.max_tractor_corridor_violation_m <= 1e-6);
  SANDO_CHECK(report.max_trailer_corridor_violation_m > 0.0);
}

// 6. 静态多边形障碍与动态时间层 RoadReachabilitySet2D 精准区分牵引车/半挂车碰撞。
SANDO_TEST(truck_validator, static_and_dynamic_obstacle_collision_distinguishes_tractor_vs_trailer) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();

  std::vector<Eigen::Vector2d> waypoints;
  for (int x = -10; x <= 80; x += 10) {
    waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(waypoints, 6.0, 6.0);
  const RoadTopologyBranch branch = makeBranch(waypoints);

  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, smallEgo(), singleLayerGrid(11.0), staticConfig(),
                         corridor),
                     StatusCode::kOk);

  // 直道：x0 = 10 m, v = 5 m/s, t = 0..10 s，终点 x = 60 m。
  const TruckTrajectory2D traj = makeStraightTrajectory(10.0, 5.0, 0.1, 100);
  const TruckSafetyValidator validator;

  // 静态障碍仅擦碰牵引车车头（x = 64 m），挂车最远仅到 x = 61.2 m。
  {
    const StaticRoadObstacle2D obstacle = makeBoxObstacle(1, V2(64.0, 0.0), 0.0, 0.5, 0.5);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        traj, params, limits, corridor, ref, {obstacle}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.tractor_obstacle_collision);
    SANDO_CHECK(!report.trailer_obstacle_collision);
    SANDO_CHECK(!report.tractor_curb_collision);
    SANDO_CHECK(!report.trailer_curb_collision);
  }

  // 静态障碍仅擦碰半挂车尾部（x = 0 m），牵引车起点最靠后仅到 x = 8.3 m。
  {
    const StaticRoadObstacle2D obstacle = makeBoxObstacle(2, V2(0.0, 0.0), 0.0, 0.5, 0.5);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        traj, params, limits, corridor, ref, {obstacle}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(!report.tractor_obstacle_collision);
    SANDO_CHECK(report.trailer_obstacle_collision);
  }

  // 动态可达集障碍仅擦碰牵引车车头（x = 64 m）。
  {
    const RoadReachabilitySet2D dynamic_set = makeDynamicSet(11, V2(64.0, 0.0), 0.5, 0.5);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        traj, params, limits, corridor, ref, {}, {dynamic_set}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(report.tractor_obstacle_collision);
    SANDO_CHECK(!report.trailer_obstacle_collision);
  }

  // 动态可达集障碍仅擦碰半挂车尾部（x = 0 m）。
  {
    const RoadReachabilitySet2D dynamic_set = makeDynamicSet(12, V2(0.0, 0.0), 0.5, 0.5);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        traj, params, limits, corridor, ref, {}, {dynamic_set}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
    SANDO_CHECK(!report.tractor_obstacle_collision);
    SANDO_CHECK(report.trailer_obstacle_collision);
  }
}

// 7. 轨迹时间越界、非法走廊、空走廊、非法参考线与动态层数不匹配的错误码。
SANDO_TEST(truck_validator, time_out_of_corridor_grid_and_invalid_inputs_rejected) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const TruckSafetyValidator validator;

  std::vector<Eigen::Vector2d> waypoints;
  for (int x = -10; x <= 30; x += 10) {
    waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(waypoints, 6.0, 6.0);
  const RoadTopologyBranch branch = makeBranch(waypoints);

  TimeLayeredRoadCorridor2D valid_corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, smallEgo(), singleLayerGrid(1.0), staticConfig(),
                         valid_corridor),
                     StatusCode::kOk);

  // 轨迹 t = 0..3 s 超出 corridor.time_grid 覆盖上限 1.0 s。
  const TruckTrajectory2D long_traj = makeStraightTrajectory(0.0, 5.0, 0.1, 30);
  {
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        long_traj, params, limits, valid_corridor, ref, {}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kInvalidInput);
  }

  // 非法走廊（默认空结构：TimeLayerGrid 非法）。
  {
    const TimeLayeredRoadCorridor2D bad_corridor;
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        long_traj, params, limits, bad_corridor, ref, {}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kInvalidInput);
  }

  // 非法参考线。
  {
    const ReferenceLine2D bad_ref;
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        long_traj, params, limits, valid_corridor, bad_ref, {}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kInvalidInput);
  }

  // 空走廊：路宽 1.0 m 装不下 2.0 m 宽自车包络，ego_ref 层为空。
  {
    const std::vector<Eigen::Vector2d> narrow_waypoints{V2(0.0, 0.0), V2(20.0, 0.0)};
    const ReferenceLine2D narrow_ref = makeRef(narrow_waypoints, 0.5, 0.5);
    const RoadTopologyBranch narrow_branch = makeBranch(narrow_waypoints);
    TimeLayeredRoadCorridor2D narrow_corridor;
    SANDO_CHECK_STATUS(
        RoadCorridorBuilder2D{}.buildCorridor(
            narrow_ref, narrow_branch, {}, {}, ConvexPolygon2D::fromAsymmetricBox(1.0, 1.0, 1.0),
            singleLayerGrid(1.0), staticConfig(), narrow_corridor),
        StatusCode::kEmptyCorridor);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        long_traj, params, limits, narrow_corridor, narrow_ref, {}, {}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kEmptyCorridor);
  }

  // 动态可达集层数与 TimeLayerGrid 层数不匹配（2 层 vs 1 层，且不等于 1）。
  {
    const RoadReachabilitySet2D dynamic_set = makeDynamicSet(21, V2(5.0, 0.0), 0.5, 0.5);
    const TruckValidationReport report = validator.validateAgainstRoadCorridor(
        long_traj, params, limits, valid_corridor, ref, {}, {dynamic_set, dynamic_set}, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kInvalidInput);
  }
}

SANDO_TEST_MAIN()
