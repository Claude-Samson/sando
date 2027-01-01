#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/safety_validator.hpp"
#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ControlPointBasis;
using sando_core::CorridorMode;
using sando_core::CubicSegment3D;
using sando_core::DynamicLimits3D;
using sando_core::DynamicNormType;
using sando_core::HalfspacePolytope3D;
using sando_core::InflatedObstacleBox;
using sando_core::PiecewiseCubicTrajectory3D;
using sando_core::ReachabilitySet;
using sando_core::SafetyValidator;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;
using sando_core::TimeLayeredCorridor;

HalfspacePolytope3D makeBoxPoly(const Eigen::Vector3d& min_corner,
                                const Eigen::Vector3d& max_corner) {
  HalfspacePolytope3D poly;
  poly.A.resize(6, 3);
  poly.A << 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 1.0, 0.0,
      0.0, -1.0;
  poly.b.resize(6);
  poly.b << max_corner.x(), -min_corner.x(), max_corner.y(), -min_corner.y(), max_corner.z(),
      -min_corner.z();
  poly.interior_seed = 0.5 * (min_corner + max_corner);
  return poly;
}

TimeLayerGrid makeGrid(const std::vector<double>& layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = layer_end_sec;
  return grid;
}

TimeLayeredCorridor makeCorridor(const TimeLayerGrid& grid, CorridorMode mode,
                                 std::vector<std::vector<HalfspacePolytope3D>> layers) {
  TimeLayeredCorridor corridor;
  corridor.mode = mode;
  corridor.time_grid = grid;
  corridor.layers = std::move(layers);
  return corridor;
}

TimeLayeredCorridor bigBoxCorridor(const TimeLayerGrid& grid, double half_extent) {
  const Eigen::Vector3d lower = Eigen::Vector3d::Constant(-half_extent);
  const Eigen::Vector3d upper = Eigen::Vector3d::Constant(half_extent);
  std::vector<std::vector<HalfspacePolytope3D>> layers;
  for (std::size_t n = 0; n < grid.layer_end_sec.size(); ++n) {
    layers.push_back({makeBoxPoly(lower, upper)});
  }
  return makeCorridor(grid, CorridorMode::kTimeLayeredDynamic, std::move(layers));
}

// 将全局三次多项式 p(t) = a t^3 + b t^2 + c t + d 在 [t0, t1] 上精确切分为一段
CubicSegment3D splitCubic(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                          const Eigen::Vector3d& c, const Eigen::Vector3d& d, double t0,
                          double t1) {
  CubicSegment3D seg;
  seg.dt = t1 - t0;
  seg.a = a;
  seg.b = 3.0 * a * t0 + b;
  seg.c = 3.0 * a * t0 * t0 + 2.0 * b * t0 + c;
  seg.d = ((a * t0 + b) * t0 + c) * t0 + d;
  return seg;
}

PiecewiseCubicTrajectory3D splitTrajectory(const Eigen::Vector3d& a, const Eigen::Vector3d& b,
                                           const Eigen::Vector3d& c, const Eigen::Vector3d& d,
                                           double t_split, double t_end) {
  PiecewiseCubicTrajectory3D traj;
  traj.t_start_sec = 0.0;
  traj.segments.push_back(splitCubic(a, b, c, d, 0.0, t_split));
  traj.segments.push_back(splitCubic(a, b, c, d, t_split, t_end));
  return traj;
}

PiecewiseCubicTrajectory3D constantVelocityTrajectory(const Eigen::Vector3d& vel, double dt,
                                                     int num_segments) {
  PiecewiseCubicTrajectory3D traj;
  traj.t_start_sec = 0.0;
  for (int i = 0; i < num_segments; ++i) {
    CubicSegment3D seg;
    seg.dt = dt;
    seg.a = Eigen::Vector3d::Zero();
    seg.b = Eigen::Vector3d::Zero();
    seg.c = vel;
    seg.d = vel * (dt * static_cast<double>(i));
    traj.segments.push_back(seg);
  }
  return traj;
}

DynamicLimits3D generousLimits() {
  DynamicLimits3D limits;
  limits.norm_type = DynamicNormType::kLinf;
  limits.max_vel_mps = Eigen::Vector3d(5.0, 5.0, 5.0);
  limits.max_accel_mps2 = Eigen::Vector3d(20.0, 20.0, 20.0);
  limits.max_jerk_mps3 = Eigen::Vector3d(100.0, 100.0, 100.0);
  return limits;
}

}  // namespace

SANDO_TEST(safety_validator, validate_corridor_accepts_connected_layers) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto lower = Eigen::Vector3d(-1.0, -1.0, -1.0);
  const auto upper = Eigen::Vector3d(1.0, 1.0, 1.0);

  const auto layered = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                    {{makeBoxPoly(lower, upper)}, {makeBoxPoly(lower, upper)}});
  SANDO_CHECK_STATUS(validator.validateCorridor(layered).status, StatusCode::kOk);

  const auto static_corridor = makeCorridor(makeGrid({1.0}), CorridorMode::kStaticOnly,
                                            {{makeBoxPoly(lower, upper)}});
  SANDO_CHECK_STATUS(validator.validateCorridor(static_corridor).status, StatusCode::kOk);
}

SANDO_TEST(safety_validator, validate_corridor_detects_empty_layers) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5});

  const auto invalid_poly_corridor = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                                 {{HalfspacePolytope3D{}}});
  const auto invalid_report = validator.validateCorridor(invalid_poly_corridor);
  SANDO_CHECK_STATUS(invalid_report.status, StatusCode::kEmptyCorridor);
  SANDO_CHECK_EQ(invalid_report.worst_segment_index, 0);

  // 半空问矛盾（x <= 1 且 x >= 2）的多面体
  const auto contradictory = makeBoxPoly(Eigen::Vector3d(2.0, -1.0, -1.0),
                                        Eigen::Vector3d(1.0, 1.0, 1.0));
  const auto contradictory_corridor = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                                   {{contradictory}});
  SANDO_CHECK_STATUS(validator.validateCorridor(contradictory_corridor).status,
                     StatusCode::kEmptyCorridor);

  // 时间层数与时间网格不匹配
  const auto box = makeBoxPoly(Eigen::Vector3d(-1.0, -1.0, -1.0), Eigen::Vector3d(1.0, 1.0, 1.0));
  const auto mismatched = makeCorridor(makeGrid({0.5, 1.0}), CorridorMode::kTimeLayeredDynamic,
                                      {{box}});
  SANDO_CHECK_STATUS(validator.validateCorridor(mismatched).status, StatusCode::kInvalidInput);
}

SANDO_TEST(safety_validator, validate_corridor_detects_disconnection) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto box_a = makeBoxPoly(Eigen::Vector3d(-1.0, -1.0, -1.0), Eigen::Vector3d(1.0, 1.0, 1.0));
  const auto far_box = makeBoxPoly(Eigen::Vector3d(9.0, -1.0, -1.0), Eigen::Vector3d(11.0, 1.0, 1.0));

  const auto disconnected = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                        {{box_a}, {far_box}});
  const auto report = validator.validateCorridor(disconnected);
  SANDO_CHECK_STATUS(report.status, StatusCode::kDisconnectedCorridor);
  SANDO_CHECK_EQ(report.worst_segment_index, 0);
}

// 相邻时间层仅在边界/单点接触时必须判为 kOk（精确 3D Seidel LP）
SANDO_TEST(safety_validator, validate_corridor_accepts_boundary_contact) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});

  const auto unit_box = makeBoxPoly(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(1.0, 1.0, 1.0));
  const auto face_adjacent = makeBoxPoly(Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(2.0, 1.0, 1.0));
  const auto face_corridor = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                         {{unit_box}, {face_adjacent}});
  SANDO_CHECK_STATUS(validator.validateCorridor(face_corridor).status, StatusCode::kOk);

  const auto point_adjacent = makeBoxPoly(Eigen::Vector3d(1.0, 1.0, 1.0), Eigen::Vector3d(2.0, 2.0, 2.0));
  const auto point_corridor = makeCorridor(grid, CorridorMode::kTimeLayeredDynamic,
                                          {{unit_box}, {point_adjacent}});
  SANDO_CHECK_STATUS(validator.validateCorridor(point_corridor).status, StatusCode::kOk);
}

SANDO_TEST(safety_validator, validate_trajectory_accepts_c2_trajectory_in_both_bases) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto corridor = bigBoxCorridor(grid, 10.0);
  const auto traj = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.2, 0.0),
                                   Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::Zero(), 0.5, 1.0);
  SANDO_CHECK(traj.isValid());

  const DynamicLimits3D limits = generousLimits();
  const ControlPointBasis bases[2] = {ControlPointBasis::kBezier, ControlPointBasis::kMinvo};
  for (ControlPointBasis basis : bases) {
    const auto report = validator.validateTrajectory(traj, corridor, {}, limits, basis, 0.01);
    SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
    SANDO_CHECK(report.max_corridor_violation <= 1e-6);
    SANDO_CHECK(report.max_velocity_violation <= 1e-6);
    SANDO_CHECK(report.max_continuity_violation <= 1e-5);
  }
}

SANDO_TEST(safety_validator, validate_trajectory_rejects_misalignment) {
  SafetyValidator validator;
  const auto limits = generousLimits();
  const auto traj = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.2, 0.0),
                                   Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::Zero(), 0.5, 1.0);

  // 段数与时间层数不一致
  const auto three_layer_corridor = bigBoxCorridor(makeGrid({0.4, 0.8, 1.2}), 10.0);
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, three_layer_corridor, {}, limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kInvalidInput);

  // 段时长与时间层时长不一致
  const auto shifted_grid_corridor = bigBoxCorridor(makeGrid({0.4, 1.0}), 10.0);
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, shifted_grid_corridor, {}, limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kInvalidInput);

  // 轨迹起点时间与 TimeLayerGrid::t_start_sec 未对齐
  auto delayed_traj = traj;
  delayed_traj.t_start_sec = 0.2;
  const auto grid = makeGrid({0.5, 1.0});
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(delayed_traj, bigBoxCorridor(grid, 10.0), {}, limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kInvalidInput);

  // 空轨迹 / 非法采样步长 / 非法动力学上限
  PiecewiseCubicTrajectory3D empty_traj;
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(empty_traj, bigBoxCorridor(grid, 10.0), {}, limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, bigBoxCorridor(grid, 10.0), {}, limits,
                                             ControlPointBasis::kBezier, 0.0)
                         .status,
                     StatusCode::kInvalidInput);
  DynamicLimits3D invalid_limits = limits;
  invalid_limits.max_vel_mps = Eigen::Vector3d(0.0, 5.0, 5.0);
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, bigBoxCorridor(grid, 10.0), {}, invalid_limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kInvalidInput);
}

SANDO_TEST(safety_validator, validate_trajectory_detects_corridor_violation) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto tight = bigBoxCorridor(grid, 1.0);
  // y(t) = 2 t^2 在 t = 1 时达到 2，超出 [-1, 1]^3 走廊
  const auto traj = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 2.0, 0.0),
                                   Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::Zero(), 0.5, 1.0);

  const auto report = validator.validateTrajectory(traj, tight, {}, generousLimits(),
                                                  ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(report.max_corridor_violation > 1e-6);
}

SANDO_TEST(safety_validator, validate_trajectory_enforces_all_norms) {
  SafetyValidator validator;
  const double dt = 0.5;
  const auto grid = makeGrid({dt, 2.0 * dt});
  const auto corridor = bigBoxCorridor(grid, 10.0);
  const DynamicNormType norms[3] = {DynamicNormType::kLinf, DynamicNormType::kL1,
                                   DynamicNormType::kL2};

  for (DynamicNormType norm : norms) {
    // 速度超限
    {
      const auto traj = constantVelocityTrajectory(Eigen::Vector3d(2.0, 2.0, 2.0), dt, 2);
      DynamicLimits3D limits;
      limits.norm_type = norm;
      limits.max_vel_mps = Eigen::Vector3d(1.0, 1.0, 1.0);
      const auto report = validator.validateTrajectory(traj, corridor, {}, limits,
                                                      ControlPointBasis::kBezier, 0.01);
      SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
      SANDO_CHECK(report.max_velocity_violation > 0.0);
    }
    // 加速度超限（acc = 2 b = 2）
    {
      const auto traj = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(1.0, 1.0, 1.0),
                                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), dt, 2.0 * dt);
      DynamicLimits3D limits;
      limits.norm_type = norm;
      limits.max_vel_mps = Eigen::Vector3d(100.0, 100.0, 100.0);
      limits.max_accel_mps2 = Eigen::Vector3d(1.0, 1.0, 1.0);
      const auto report = validator.validateTrajectory(traj, corridor, {}, limits,
                                                      ControlPointBasis::kMinvo, 0.01);
      SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
      SANDO_CHECK(report.max_accel_violation > 0.0);
    }
    // 加加速度超限（jerk = 6 a = 6）
    {
      const auto traj = splitTrajectory(Eigen::Vector3d(1.0, 1.0, 1.0), Eigen::Vector3d::Zero(),
                                       Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero(), dt, 2.0 * dt);
      DynamicLimits3D limits;
      limits.norm_type = norm;
      limits.max_vel_mps = Eigen::Vector3d(100.0, 100.0, 100.0);
      limits.max_accel_mps2 = Eigen::Vector3d(100.0, 100.0, 100.0);
      limits.max_jerk_mps3 = Eigen::Vector3d(1.0, 1.0, 1.0);
      const auto report = validator.validateTrajectory(traj, corridor, {}, limits,
                                                      ControlPointBasis::kBezier, 0.01);
      SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
      SANDO_CHECK(report.max_jerk_violation > 0.0);
    }
  }
}

// L1/L2 必须比 Linf 更严格：对角线速度在 Linf 下合法、在 L1/L2 下越界。
SANDO_TEST(safety_validator, validate_trajectory_norms_discriminate_diagonal_velocity) {
  SafetyValidator validator;
  const double dt = 0.5;
  const auto grid = makeGrid({dt, 2.0 * dt});
  const auto corridor = bigBoxCorridor(grid, 10.0);
  const auto traj = constantVelocityTrajectory(Eigen::Vector3d(0.8, 0.8, 0.0), dt, 2);

  DynamicLimits3D linf_limits;
  linf_limits.norm_type = DynamicNormType::kLinf;
  linf_limits.max_vel_mps = Eigen::Vector3d(1.0, 1.0, 1.0);
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, corridor, {}, linf_limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kOk);

  DynamicLimits3D l1_limits = linf_limits;
  l1_limits.norm_type = DynamicNormType::kL1;
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, corridor, {}, l1_limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kTrajectoryViolation);

  DynamicLimits3D l2_limits = linf_limits;
  l2_limits.norm_type = DynamicNormType::kL2;
  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(traj, corridor, {}, l2_limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kTrajectoryViolation);
}

SANDO_TEST(safety_validator, validate_trajectory_detects_continuity_breaks) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto corridor = bigBoxCorridor(grid, 10.0);
  const auto limits = generousLimits();
  const auto base = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.2, 0.0),
                                   Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::Zero(), 0.5, 1.0);

  SANDO_CHECK_STATUS(validator
                         .validateTrajectory(base, corridor, {}, limits,
                                             ControlPointBasis::kBezier, 0.01)
                         .status,
                     StatusCode::kOk);

  // C^0 断连：第二段起点平移 0.1 m
  auto c0_broken = base;
  c0_broken.segments.at(1).d += Eigen::Vector3d(0.1, 0.0, 0.0);
  const auto c0_report = validator.validateTrajectory(c0_broken, corridor, {}, limits,
                                                     ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(c0_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(c0_report.max_continuity_violation > 1e-3);

  // C^1 断连：第二段初速度差 0.1 m/s
  auto c1_broken = base;
  c1_broken.segments.at(1).c += Eigen::Vector3d(0.1, 0.0, 0.0);
  const auto c1_report = validator.validateTrajectory(c1_broken, corridor, {}, limits,
                                                     ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK(c1_broken.segments.at(1).isValid());
  SANDO_CHECK_STATUS(c1_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(c1_report.max_continuity_violation > 1e-3);

  // C^2 断连：第二段二阶系数差 0.1，加速度跳变 0.2 m/s^2
  auto c2_broken = base;
  c2_broken.segments.at(1).b += Eigen::Vector3d(0.1, 0.0, 0.0);
  const auto c2_report = validator.validateTrajectory(c2_broken, corridor, {}, limits,
                                                     ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(c2_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(c2_report.max_continuity_violation > 0.2 - 1e-9);
}

SANDO_TEST(safety_validator, validate_trajectory_detects_obstacle_intrusion) {
  SafetyValidator validator;
  const auto grid = makeGrid({0.5, 1.0});
  const auto corridor = bigBoxCorridor(grid, 10.0);
  const auto traj = splitTrajectory(Eigen::Vector3d::Zero(), Eigen::Vector3d(0.0, 0.2, 0.0),
                                   Eigen::Vector3d(0.5, 0.0, 0.0), Eigen::Vector3d::Zero(), 0.5, 1.0);

  ReachabilitySet reach_set;
  reach_set.layer_index = 0;
  reach_set.t_start_sec = 0.0;
  reach_set.t_end_sec = 1.0;
  InflatedObstacleBox box;
  box.obstacle_id = 11;
  box.min_corner_m = Eigen::Vector3d(0.2, -0.05, -0.1);
  box.max_corner_m = Eigen::Vector3d(0.3, 0.15, 0.1);
  reach_set.obstacle_boxes.push_back(box);

  const auto report = validator.validateTrajectory(traj, corridor, {reach_set}, generousLimits(),
                                                  ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(report.max_obstacle_intrusion > 1e-6);

  // 障碍物盒远离轨迹时不报入侵
  ReachabilitySet clear_set = reach_set;
  clear_set.obstacle_boxes.at(0).min_corner_m = Eigen::Vector3d(5.0, 5.0, 5.0);
  clear_set.obstacle_boxes.at(0).max_corner_m = Eigen::Vector3d(6.0, 6.0, 6.0);
  const auto clear_report = validator.validateTrajectory(traj, corridor, {clear_set}, generousLimits(),
                                                        ControlPointBasis::kBezier, 0.01);
  SANDO_CHECK_STATUS(clear_report.status, StatusCode::kOk);
}

SANDO_TEST_MAIN()
