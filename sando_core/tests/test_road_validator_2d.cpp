#include <cmath>
#include <utility>
#include <vector>

#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/road_validator_2d.hpp"
#include "test_common.hpp"

namespace {

using Eigen::Vector2d;
using sando_core::ConvexPolygon2D;
using sando_core::ControlPointBasis;
using sando_core::CorridorMode;
using sando_core::CubicSegment2D;
using sando_core::DynamicLimits2D;
using sando_core::DynamicNormType;
using sando_core::HalfspacePolytope2D;
using sando_core::PiecewiseCubicTrajectory2D;
using sando_core::ReferenceLine2D;
using sando_core::RoadCorridorBuildConfig2D;
using sando_core::RoadCorridorBuilder2D;
using sando_core::RoadReachabilitySet2D;
using sando_core::RoadSafetyValidator2D;
using sando_core::RoadTopologyBranch;
using sando_core::RoadValidationReport2D;
using sando_core::StaticRoadObstacle2D;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;
using sando_core::TimeLayeredRoadCorridor2D;

constexpr double kDt = 0.5;  // 与 TimeLayerGrid 每层时长对齐

// 轴对齐矩形多面体：A * x <= b；xmin > xmax 时得到自相矛盾的合法但空多面体
HalfspacePolytope2D makeBox(double xmin, double xmax, double ymin, double ymax) {
  HalfspacePolytope2D poly;
  poly.A.resize(4, 2);
  poly.b.resize(4);
  poly.A << -1.0, 0.0,
            1.0, 0.0,
            0.0, -1.0,
            0.0, 1.0;
  poly.b << -xmin, xmax, -ymin, ymax;
  poly.interior_seed = Vector2d(0.5 * (xmin + xmax), 0.5 * (ymin + ymax));
  return poly;
}

TimeLayerGrid makeGrid(std::vector<double> layer_ends) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = std::move(layer_ends);
  return grid;
}

// 直线双空间段道路（waypoints 沿 +x），两层时间网格，每层时长 kDt
struct StraightRoad {
  ReferenceLine2D ref;
  TimeLayeredRoadCorridor2D corridor;
  StatusCode status{StatusCode::kInvalidInput};
};

StraightRoad buildStraightRoad(double half_width_m,
                               const ConvexPolygon2D& build_footprint,
                               const std::vector<double>& heading_min,
                               const std::vector<double>& heading_max) {
  StraightRoad road;
  const std::vector<Vector2d> waypoints{Vector2d(0.0, 0.0), Vector2d(20.0, 0.0),
                                        Vector2d(40.0, 0.0)};
  const std::vector<double> widths{half_width_m, half_width_m, half_width_m};
  if (ReferenceLine2D::fromWaypoints(waypoints, widths, widths, road.ref) != StatusCode::kOk) {
    return road;
  }

  RoadTopologyBranch branch;
  branch.branch_id = 0;
  branch.label = "straight_merge";
  branch.waypoints = {Vector2d(2.0, 0.0), Vector2d(14.0, 0.0), Vector2d(26.0, 0.0)};
  branch.segment_heading_min_rad = heading_min;
  branch.segment_heading_max_rad = heading_max;

  const std::vector<double> layer_ends{kDt, 2.0 * kDt};
  const TimeLayerGrid grid = makeGrid(layer_ends);
  // 动态时间分层模式要求动态可达集层数与时间层数一致（障碍留空即可）
  std::vector<RoadReachabilitySet2D> dynamic_sets(layer_ends.size());

  RoadCorridorBuildConfig2D cfg;
  RoadCorridorBuilder2D builder;
  road.status = builder.buildCorridor(road.ref, branch, {}, dynamic_sets, build_footprint, grid,
                                      cfg, road.corridor);
  return road;
}

// 两段匀速轨迹：段内加速度为 0，段间位置/速度连续（C^2）
PiecewiseCubicTrajectory2D makeConstantVelocityTraj(const Vector2d& p0,
                                                    const Vector2d& v0,
                                                    const Vector2d& v1) {
  PiecewiseCubicTrajectory2D traj;
  traj.t_start_sec = 0.0;
  traj.initial_heading_rad = 0.0;
  const Vector2d p1 = p0 + v0 * kDt;
  const Vector2d p2 = p1 + v1 * kDt;
  traj.segments.push_back(CubicSegment2D::fromHermite(kDt, p0, v0, p1, v0));
  traj.segments.push_back(CubicSegment2D::fromHermite(kDt, p1, v1, p2, v1));
  return traj;
}

// 两段起止速度均为 0 的"跳跃"轨迹：段内加速度与加加速度显著非零
PiecewiseCubicTrajectory2D makeHopTraj(double x0) {
  PiecewiseCubicTrajectory2D traj;
  traj.t_start_sec = 0.0;
  traj.initial_heading_rad = 0.0;
  const Vector2d zero = Vector2d::Zero();
  traj.segments.push_back(
      CubicSegment2D::fromHermite(kDt, Vector2d(x0, 0.0), zero, Vector2d(x0 + 1.0, 0.0), zero));
  traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(x0 + 1.0, 0.0), zero, Vector2d(x0 + 2.0, 0.0), zero));
  return traj;
}

RoadValidationReport2D validateTraj(const RoadSafetyValidator2D& validator,
                                    const PiecewiseCubicTrajectory2D& traj,
                                    const StraightRoad& road,
                                    const ConvexPolygon2D& ego_local,
                                    const DynamicLimits2D& limits,
                                    ControlPointBasis basis = ControlPointBasis::kBezier,
                                    double sample_dt = 0.01) {
  return validator.validateRoadTrajectory(traj, road.corridor, road.ref, {}, {}, ego_local, limits,
                                          basis, sample_dt);
}

}  // namespace

// 1. 走廊自身合法性：合法连通 / 空多面体 / 分离层 / 单点接触 / 结构不匹配
SANDO_TEST(road_validator_2d, validate_road_corridor_connectivity_and_errors) {
  const RoadSafetyValidator2D validator;

  TimeLayeredRoadCorridor2D ok_corridor;
  ok_corridor.branch_id = 0;
  ok_corridor.mode = CorridorMode::kTimeLayeredDynamic;
  ok_corridor.time_grid = makeGrid({kDt, 2.0 * kDt});
  ok_corridor.segment_heading_min_rad = {-0.1};
  ok_corridor.segment_heading_max_rad = {0.1};
  ok_corridor.raw_layers = {{makeBox(-5.0, 5.0, -3.0, 3.0)}, {makeBox(-3.0, 7.0, -3.0, 3.0)}};
  ok_corridor.ego_ref_layers = {{makeBox(-4.0, 4.0, -2.0, 2.0)},
                                {makeBox(-2.0, 6.0, -2.0, 2.0)}};
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(ok_corridor).status, StatusCode::kOk);

  // 第 1 层 raw 与 ego_ref 均为合法但空的多面体（x >= 2 且 x <= 1）
  TimeLayeredRoadCorridor2D empty_corridor = ok_corridor;
  empty_corridor.raw_layers[1] = {makeBox(2.0, 1.0, -3.0, 3.0)};
  empty_corridor.ego_ref_layers[1] = {makeBox(2.0, 1.0, -2.0, 2.0)};
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(empty_corridor).status,
                     StatusCode::kEmptyCorridor);

  // 两层在空间上彻底分离，不存在非空交集
  TimeLayeredRoadCorridor2D disconnected_corridor = ok_corridor;
  disconnected_corridor.raw_layers[1] = {makeBox(100.0, 110.0, -3.0, 3.0)};
  disconnected_corridor.ego_ref_layers[1] = {makeBox(100.0, 110.0, -2.0, 2.0)};
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(disconnected_corridor).status,
                     StatusCode::kDisconnectedCorridor);

  // 两层仅在单点 (10, 10) 边界接触，仍应判定连通
  TimeLayeredRoadCorridor2D touching_corridor = ok_corridor;
  touching_corridor.raw_layers = {{makeBox(0.0, 10.0, 0.0, 10.0)},
                                  {makeBox(10.0, 20.0, 10.0, 20.0)}};
  touching_corridor.ego_ref_layers = touching_corridor.raw_layers;
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(touching_corridor).status, StatusCode::kOk);

  // 动态模式下 raw_layers 层数与 TimeLayerGrid 层数不匹配
  TimeLayeredRoadCorridor2D layer_mismatch = ok_corridor;
  layer_mismatch.raw_layers.pop_back();
  layer_mismatch.ego_ref_layers.pop_back();
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(layer_mismatch).status,
                     StatusCode::kInvalidInput);

  // 航向区间长度与每层空间分段数不匹配
  TimeLayeredRoadCorridor2D heading_mismatch = ok_corridor;
  heading_mismatch.segment_heading_min_rad = {-0.1, -0.1};
  heading_mismatch.segment_heading_max_rad = {0.1, 0.1};
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(heading_mismatch).status,
                     StatusCode::kInvalidInput);

  // 静态/最坏情况模式必须只有 1 层
  TimeLayeredRoadCorridor2D static_mode_wrong_layers = ok_corridor;
  static_mode_wrong_layers.mode = CorridorMode::kStaticOnly;
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(static_mode_wrong_layers).status,
                     StatusCode::kInvalidInput);
}

// 2. 连续时间控制点证书与独立密集整车采样一致（Bézier 与 MINVO 双基）
SANDO_TEST(road_validator_2d, validate_road_trajectory_certificate_matches_dense_sampling) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D ego_local = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.9);
  const StraightRoad road = buildStraightRoad(4.0, ego_local, {}, {});
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(road.corridor).status, StatusCode::kOk);

  const PiecewiseCubicTrajectory2D traj = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(8.0, 0.0));

  for (const ControlPointBasis basis : {ControlPointBasis::kBezier, ControlPointBasis::kMinvo}) {
    const RoadValidationReport2D report =
        validateTraj(validator, traj, road, ego_local, DynamicLimits2D{}, basis, 0.01);
    SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
    SANDO_CHECK(!report.boundary_collision_detected);
    SANDO_CHECK(!report.obstacle_collision_detected);
    SANDO_CHECK(report.max_ref_corridor_violation <= 1e-6);
    SANDO_CHECK(report.max_footprint_corridor_violation <= 1e-6);
  }
}

// 3. 参考点在内缩走廊内，但非对称车体角点刮擦路沿
SANDO_TEST(road_validator_2d, validate_road_trajectory_detects_footprint_curb_intrusion) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D build_footprint = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.8);
  const StraightRoad road = buildStraightRoad(3.0, build_footprint, {}, {});
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(road.corridor).status, StatusCode::kOk);

  // 校验用实际车体：左侧仅 0.8 m，右侧 3.3 m，右前/右后角越过右路沿 y = -3.0
  ConvexPolygon2D asymmetric_body;
  asymmetric_body.vertices = {Vector2d(2.0, -3.3), Vector2d(2.0, 0.8), Vector2d(-1.0, 0.8),
                              Vector2d(-1.0, -3.3)};
  SANDO_CHECK(asymmetric_body.isValid());

  const PiecewiseCubicTrajectory2D traj = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(8.0, 0.0));
  const RoadValidationReport2D report = validateTraj(validator, traj, road, asymmetric_body,
                                                     DynamicLimits2D{});

  SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(report.boundary_collision_detected);
  // 参考点仍在按构建车体内缩后的参考走廊内（双层独立校验的可观测差异）
  SANDO_CHECK(report.max_ref_corridor_violation <= 1e-6);
  SANDO_CHECK(report.max_footprint_corridor_violation > 0.0);
}

// 4. 航向超出段认证区间 [h_min, h_max]
SANDO_TEST(road_validator_2d, validate_road_trajectory_detects_heading_interval_violation) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D ego_local = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.8);
  const StraightRoad road = buildStraightRoad(4.0, ego_local, {}, {});
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);

  // 默认航向区间为直道切向 +/-0.15 rad；v = (8, 2) 对应约 0.245 rad
  const PiecewiseCubicTrajectory2D traj = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(8.0, 2.0), Vector2d(8.0, 2.0));
  const RoadValidationReport2D report =
      validateTraj(validator, traj, road, ego_local, DynamicLimits2D{});

  SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(report.max_heading_interval_violation > 0.0);
  SANDO_CHECK_NEAR(report.max_heading_interval_violation, std::atan2(2.0, 8.0) - 0.15, 1e-6);
  SANDO_CHECK(!report.boundary_collision_detected);
}

// 5. 整车包络与静态障碍 / 动态层可达多边形碰撞
SANDO_TEST(road_validator_2d, validate_road_trajectory_detects_static_and_dynamic_obstacle_collision) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D ego_local = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.8);
  const StraightRoad road = buildStraightRoad(4.0, ego_local, {}, {});
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);

  const PiecewiseCubicTrajectory2D traj = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(8.0, 0.0));

  StaticRoadObstacle2D static_obstacle;
  static_obstacle.id = 1;
  static_obstacle.polygon = ConvexPolygon2D::fromOrientedBox(Vector2d(5.0, 0.0), 0.0, 1.0, 0.6);
  const RoadValidationReport2D static_report = validator.validateRoadTrajectory(
      traj, road.corridor, road.ref, {static_obstacle}, {}, ego_local, DynamicLimits2D{},
      ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(static_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(static_report.obstacle_collision_detected);

  std::vector<RoadReachabilitySet2D> dynamic_sets(1);
  dynamic_sets[0].layer_index = 0;
  dynamic_sets[0].t_start_sec = 0.0;
  dynamic_sets[0].t_end_sec = 2.0 * kDt;
  StaticRoadObstacle2D reachable;
  reachable.id = 2;
  reachable.polygon = ConvexPolygon2D::fromOrientedBox(Vector2d(7.0, 0.0), 0.0, 1.0, 0.6);
  dynamic_sets[0].obstacles.push_back(reachable);

  const RoadValidationReport2D dynamic_report = validator.validateRoadTrajectory(
      traj, road.corridor, road.ref, {}, dynamic_sets, ego_local, DynamicLimits2D{},
      ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(dynamic_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(dynamic_report.obstacle_collision_detected);
}

// 6. 时间网格与输入错误
SANDO_TEST(road_validator_2d, validate_road_trajectory_rejects_time_grid_and_input_errors) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D ego_local = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.8);
  const StraightRoad road = buildStraightRoad(4.0, ego_local, {}, {});
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);

  const PiecewiseCubicTrajectory2D traj = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(8.0, 0.0));
  SANDO_CHECK_STATUS(validateTraj(validator, traj, road, ego_local, DynamicLimits2D{}).status,
                     StatusCode::kOk);

  // 段数与 TimeLayerGrid 层数不匹配
  PiecewiseCubicTrajectory2D one_segment;
  one_segment.t_start_sec = 0.0;
  one_segment.segments.push_back(
      CubicSegment2D::fromHermite(kDt, Vector2d(2.0, 0.0), Vector2d(8.0, 0.0),
                                  Vector2d(6.0, 0.0), Vector2d(8.0, 0.0)));
  SANDO_CHECK_STATUS(validateTraj(validator, one_segment, road, ego_local, DynamicLimits2D{}).status,
                     StatusCode::kInvalidInput);

  // 段时长与 TimeLayerGrid 层时长不对齐
  PiecewiseCubicTrajectory2D bad_dt = traj;
  bad_dt.segments[0].dt = 0.4;
  SANDO_CHECK_STATUS(validateTraj(validator, bad_dt, road, ego_local, DynamicLimits2D{}).status,
                     StatusCode::kInvalidInput);

  // 起点时间与 TimeLayerGrid::t_start_sec 不对齐
  PiecewiseCubicTrajectory2D bad_start = traj;
  bad_start.t_start_sec = 0.2;
  SANDO_CHECK_STATUS(validateTraj(validator, bad_start, road, ego_local, DynamicLimits2D{}).status,
                     StatusCode::kInvalidInput);

  // 采样步长非正
  SANDO_CHECK_STATUS(validateTraj(validator, traj, road, ego_local, DynamicLimits2D{},
                                  ControlPointBasis::kBezier, 0.0).status,
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(validateTraj(validator, traj, road, ego_local, DynamicLimits2D{},
                                  ControlPointBasis::kBezier, -0.01).status,
                     StatusCode::kInvalidInput);

  // 显式分配的多面体下标越界
  PiecewiseCubicTrajectory2D bad_assignment = traj;
  bad_assignment.assigned_polytope_indices = {0, 7};
  SANDO_CHECK_STATUS(
      validateTraj(validator, bad_assignment, road, ego_local, DynamicLimits2D{}).status,
      StatusCode::kInvalidInput);
}

// 7. L_inf / L_1 / L_2 区分、动力学超限与 C^0/C^1/C^2 断连
SANDO_TEST(road_validator_2d, validate_road_trajectory_enforces_norms_and_c2_continuity) {
  const RoadSafetyValidator2D validator;
  const ConvexPolygon2D ego_local = ConvexPolygon2D::fromAsymmetricBox(2.0, 1.0, 0.8);
  // 放开航向区间到 +/-0.7 rad，使 2D 对角速度用例只受范数约束
  const std::vector<double> heading_min{-0.7, -0.7};
  const std::vector<double> heading_max{0.7, 0.7};
  const StraightRoad road = buildStraightRoad(4.0, ego_local, heading_min, heading_max);
  SANDO_CHECK_STATUS(road.status, StatusCode::kOk);
  SANDO_CHECK_STATUS(validator.validateRoadCorridor(road.corridor).status, StatusCode::kOk);

  // ---- 2D 对角速度 (0.6, 0.45)：L_inf = 0.6, L_1 = 1.05, L_2 = 0.75，限值 1.0 ----
  const PiecewiseCubicTrajectory2D diagonal = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(0.6, 0.45), Vector2d(0.6, 0.45));

  DynamicLimits2D linf_limits;
  linf_limits.norm_type = DynamicNormType::kLinf;
  linf_limits.max_vel_mps = 1.0;
  const RoadValidationReport2D linf_report =
      validateTraj(validator, diagonal, road, ego_local, linf_limits);
  SANDO_CHECK_STATUS(linf_report.status, StatusCode::kOk);
  SANDO_CHECK_NEAR(linf_report.max_velocity_violation, -0.4, 1e-9);

  DynamicLimits2D l1_limits = linf_limits;
  l1_limits.norm_type = DynamicNormType::kL1;
  const RoadValidationReport2D l1_report = validateTraj(validator, diagonal, road, ego_local, l1_limits);
  SANDO_CHECK_STATUS(l1_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(l1_report.max_velocity_violation, 0.05, 1e-9);

  DynamicLimits2D l2_limits = linf_limits;
  l2_limits.norm_type = DynamicNormType::kL2;
  const RoadValidationReport2D l2_report = validateTraj(validator, diagonal, road, ego_local, l2_limits);
  SANDO_CHECK_STATUS(l2_report.status, StatusCode::kOk);
  SANDO_CHECK_NEAR(l2_report.max_velocity_violation, -0.25, 1e-9);

  SANDO_CHECK(linf_report.max_velocity_violation < l2_report.max_velocity_violation);
  SANDO_CHECK(l2_report.max_velocity_violation < l1_report.max_velocity_violation);

  // ---- 速度超限 ----
  const PiecewiseCubicTrajectory2D fast = makeConstantVelocityTraj(
      Vector2d(2.0, 0.0), Vector2d(16.0, 0.0), Vector2d(16.0, 0.0));
  DynamicLimits2D wide_limits;
  wide_limits.max_vel_mps = 10.0;
  wide_limits.max_accel_mps2 = 100.0;
  wide_limits.max_jerk_mps3 = 1000.0;
  const RoadValidationReport2D fast_report = validateTraj(validator, fast, road, ego_local, wide_limits);
  SANDO_CHECK_STATUS(fast_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(fast_report.max_velocity_violation, 6.0, 1e-9);

  // ---- 加速度超限（段内 acc = 24 m/s^2，jerk = 96 m/s^3）----
  const PiecewiseCubicTrajectory2D hop = makeHopTraj(2.0);
  DynamicLimits2D accel_limits = wide_limits;
  accel_limits.max_accel_mps2 = 6.0;
  const RoadValidationReport2D accel_report =
      validateTraj(validator, hop, road, ego_local, accel_limits);
  SANDO_CHECK_STATUS(accel_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(accel_report.max_accel_violation, 18.0, 1e-9);
  SANDO_CHECK(accel_report.max_jerk_violation <= 1e-6);

  // ---- 加加速度超限 ----
  DynamicLimits2D jerk_limits = wide_limits;
  jerk_limits.max_jerk_mps3 = 10.0;
  const RoadValidationReport2D jerk_report = validateTraj(validator, hop, road, ego_local, jerk_limits);
  SANDO_CHECK_STATUS(jerk_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(jerk_report.max_jerk_violation, 86.0, 1e-9);
  SANDO_CHECK(jerk_report.max_accel_violation <= 1e-6);

  // ---- C^0 断连：位置缺口 0.5 m ----
  PiecewiseCubicTrajectory2D c0_traj;
  c0_traj.t_start_sec = 0.0;
  c0_traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(6.0, 0.0), Vector2d(8.0, 0.0)));
  c0_traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(6.5, 0.0), Vector2d(8.0, 0.0), Vector2d(10.5, 0.0), Vector2d(8.0, 0.0)));
  const RoadValidationReport2D c0_report =
      validateTraj(validator, c0_traj, road, ego_local, DynamicLimits2D{});
  SANDO_CHECK_STATUS(c0_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(c0_report.max_continuity_violation, 0.5, 1e-9);

  // ---- C^1 断连：速度缺口 1.0 m/s ----
  PiecewiseCubicTrajectory2D c1_traj;
  c1_traj.t_start_sec = 0.0;
  c1_traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(6.0, 0.0), Vector2d(8.0, 0.0)));
  c1_traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(6.0, 0.0), Vector2d(9.0, 0.0), Vector2d(10.5, 0.0), Vector2d(9.0, 0.0)));
  const RoadValidationReport2D c1_report =
      validateTraj(validator, c1_traj, road, ego_local, DynamicLimits2D{});
  SANDO_CHECK_STATUS(c1_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(c1_report.max_continuity_violation, 1.0, 1e-9);

  // ---- C^2 断连：位置/速度连续但加速度缺口 2.0 m/s^2 ----
  CubicSegment2D constant_accel_segment;
  constant_accel_segment.dt = kDt;
  constant_accel_segment.a = Vector2d::Zero();
  constant_accel_segment.b = Vector2d(1.0, 0.0);
  constant_accel_segment.c = Vector2d(8.0, 0.0);
  constant_accel_segment.d = Vector2d(6.0, 0.0);
  PiecewiseCubicTrajectory2D c2_traj;
  c2_traj.t_start_sec = 0.0;
  c2_traj.segments.push_back(CubicSegment2D::fromHermite(
      kDt, Vector2d(2.0, 0.0), Vector2d(8.0, 0.0), Vector2d(6.0, 0.0), Vector2d(8.0, 0.0)));
  c2_traj.segments.push_back(constant_accel_segment);
  const RoadValidationReport2D c2_report =
      validateTraj(validator, c2_traj, road, ego_local, DynamicLimits2D{});
  SANDO_CHECK_STATUS(c2_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK_NEAR(c2_report.max_continuity_violation, 2.0, 1e-9);
  SANDO_CHECK(c2_report.max_accel_violation <= 1e-6);
}

SANDO_TEST_MAIN()
