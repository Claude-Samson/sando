#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "sando_core/reachability_engine.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::DynamicObstacle;
using sando_core::EgoEnvelope3D;
using sando_core::InflatedObstacleBox;
using sando_core::ReachabilityEngine;
using sando_core::ReachabilitySet;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;

EgoEnvelope3D makeEgo(const Eigen::Vector3d& half_extents_m) {
  EgoEnvelope3D ego;
  ego.half_extents_m = half_extents_m;
  return ego;
}

TimeLayerGrid makeGrid(double t_ref_sec, double t_start_sec,
                       const std::vector<double>& layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = t_ref_sec;
  grid.t_start_sec = t_start_sec;
  grid.layer_end_sec = layer_end_sec;
  return grid;
}

DynamicObstacle makeObstacle(int id, const Eigen::Vector3d& position_m,
                             const Eigen::Vector3d& half_extents_m) {
  DynamicObstacle obs;
  obs.id = id;
  obs.position_m = position_m;
  obs.half_extents_m = half_extents_m;
  return obs;
}

Eigen::Vector3d halfExtentsOf(const InflatedObstacleBox& box) {
  return 0.5 * (box.max_corner_m - box.min_corner_m);
}

}  // namespace

// 修复 P0-3：速度与误差均为 0 时，障碍物盒仍必须保留 obs.half_extents_m + ego.half_extents_m 本体。
SANDO_TEST(reachability, zero_motion_preserves_body_extents) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {0.5});
  const auto obs = makeObstacle(7, Eigen::Vector3d(1.0, 2.0, 3.0), Eigen::Vector3d(0.5, 0.6, 0.7));

  std::vector<ReachabilitySet> sets;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, makeEgo(Eigen::Vector3d(0.2, 0.3, 0.4)),
                                                     grid, 1.0, sets),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(sets.size(), std::size_t{1});
  SANDO_CHECK_EQ(sets.at(0).obstacle_boxes.size(), std::size_t{1});
  const auto& box = sets.at(0).obstacle_boxes.at(0);
  SANDO_CHECK_EQ(box.obstacle_id, 7);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(box), Eigen::Vector3d(0.7, 0.9, 1.1), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(box.min_corner_m, Eigen::Vector3d(0.3, 1.1, 1.9), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(box.max_corner_m, Eigen::Vector3d(1.7, 2.9, 4.1), 1e-15);

  // 自车尺寸为 0 时必须严格退化为障碍物本体尺寸，不得丢失本体
  std::vector<ReachabilitySet> body_only;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, makeEgo(Eigen::Vector3d::Zero()), grid,
                                                     1.0, body_only),
                     StatusCode::kOk);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(body_only.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(0.5, 0.6, 0.7), 1e-15);
}

// 修复 P1-3：自车尺寸 ego.half_extents_m 仅叠加一次（不得双重膨胀）。
SANDO_TEST(reachability, ego_extents_added_exactly_once) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  DynamicObstacle obs = makeObstacle(1, Eigen::Vector3d(4.0, 0.0, 1.0), Eigen::Vector3d(0.5, 0.5, 0.5));
  obs.vel_bound.max_abs_vel_mps = Eigen::Vector3d(1.0, 1.0, 1.0);

  std::vector<ReachabilitySet> without_ego;
  std::vector<ReachabilitySet> with_ego;
  SANDO_CHECK_STATUS(engine.computeLayerReachability(
                         {obs}, makeEgo(Eigen::Vector3d::Zero()), grid, 1.0, without_ego),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(engine.computeLayerReachability(
                         {obs}, makeEgo(Eigen::Vector3d(0.3, 0.2, 0.1)), grid, 1.0, with_ego),
                     StatusCode::kOk);

  const auto& base = without_ego.at(0).obstacle_boxes.at(0);
  const auto& inflated = with_ego.at(0).obstacle_boxes.at(0);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(base), Eigen::Vector3d(1.5, 1.5, 1.5), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(inflated) - halfExtentsOf(base),
                          Eigen::Vector3d(0.3, 0.2, 0.1), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(base.min_corner_m - inflated.min_corner_m,
                          Eigen::Vector3d(0.3, 0.2, 0.1), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(inflated.max_corner_m - base.max_corner_m,
                          Eigen::Vector3d(0.3, 0.2, 0.1), 1e-15);
}

// per-axis 各向异性盒包络 vs L2 球外包络（以 maxCoeff 为半径）。
SANDO_TEST(reachability, per_axis_versus_l2_velocity_envelope) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  DynamicObstacle obs = makeObstacle(3, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  obs.vel_bound.max_abs_vel_mps = Eigen::Vector3d(1.0, 2.0, 3.0);

  std::vector<ReachabilitySet> per_axis;
  std::vector<ReachabilitySet> l2_ball;
  obs.vel_bound.use_l2_ball = false;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, makeEgo(Eigen::Vector3d::Zero()), grid,
                                                     1.0, per_axis),
                     StatusCode::kOk);
  obs.vel_bound.use_l2_ball = true;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, makeEgo(Eigen::Vector3d::Zero()), grid,
                                                     1.0, l2_ball),
                     StatusCode::kOk);

  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(per_axis.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(1.1, 2.1, 3.1), 1e-15);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(l2_ball.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(3.1, 3.1, 3.1), 1e-15);
}

// 修复 P0-5/P1-2：t_start_sec（A_time 偏移）与通信/感知延迟必须显式进入外推时域。
SANDO_TEST(reachability, a_time_offset_and_delays_extend_horizon) {
  ReachabilityEngine engine;
  DynamicObstacle obs = makeObstacle(1, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
  obs.vel_bound.max_abs_vel_mps = Eigen::Vector3d(1.0, 1.0, 1.0);
  obs.uncertainty.communication_delay_sec = 0.1;
  obs.uncertainty.perception_delay_sec = 0.05;

  std::vector<ReachabilitySet> from_ref;
  std::vector<ReachabilitySet> from_late_start;
  SANDO_CHECK_STATUS(engine.computeLayerReachability(
                         {obs}, makeEgo(Eigen::Vector3d::Zero()), makeGrid(0.0, 0.0, {1.0}), 1.0,
                         from_ref),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(engine.computeLayerReachability(
                         {obs}, makeEgo(Eigen::Vector3d::Zero()), makeGrid(0.0, 1.0, {2.0}), 1.0,
                         from_late_start),
                     StatusCode::kOk);

  // 1.0 s（t_end - stamp）+ 0.15 s（延迟）与 2.0 s + 0.15 s
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(from_ref.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(1.15, 1.15, 1.15), 1e-12);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(from_late_start.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(2.15, 2.15, 2.15), 1e-12);

  DynamicObstacle no_delay = obs;
  no_delay.uncertainty.communication_delay_sec = 0.0;
  no_delay.uncertainty.perception_delay_sec = 0.0;
  std::vector<ReachabilitySet> without_delay;
  SANDO_CHECK_STATUS(engine.computeLayerReachability(
                         {no_delay}, makeEgo(Eigen::Vector3d::Zero()), makeGrid(0.0, 1.0, {2.0}),
                         1.0, without_delay),
                     StatusCode::kOk);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(from_late_start.at(0).obstacle_boxes.at(0)) -
                              halfExtentsOf(without_delay.at(0).obstacle_boxes.at(0)),
                          Eigen::Vector3d(0.15, 0.15, 0.15), 1e-12);
}

SANDO_TEST(reachability, stale_and_future_predictions_rejected) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {0.5});
  const auto ego = makeEgo(Eigen::Vector3d::Zero());
  std::vector<ReachabilitySet> sets;

  DynamicObstacle stale = makeObstacle(1, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  stale.stamp_sec = -1.0001;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({stale}, ego, grid, 1.0, sets),
                     StatusCode::kStalePrediction);

  // age == max_stale_sec 属于合法边界
  DynamicObstacle boundary = stale;
  boundary.stamp_sec = -1.0;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({boundary}, ego, grid, 1.0, sets),
                     StatusCode::kOk);

  DynamicObstacle future = makeObstacle(2, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  future.stamp_sec = 0.5;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({future}, ego, grid, 1.0, sets),
                     StatusCode::kStalePrediction);

  ReachabilitySet worst_case;
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({future}, ego, grid, 1.0, worst_case),
                     StatusCode::kStalePrediction);
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({stale}, ego, grid, 1.0, worst_case),
                     StatusCode::kStalePrediction);
}

SANDO_TEST(reachability, invalid_inputs_and_configs_rejected) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {0.5});
  const auto ego = makeEgo(Eigen::Vector3d(0.1, 0.1, 0.1));
  const double nan_value = std::numeric_limits<double>::quiet_NaN();
  std::vector<ReachabilitySet> sets;

  DynamicObstacle nan_position = makeObstacle(1, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  nan_position.position_m.x() = nan_value;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({nan_position}, ego, grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  DynamicObstacle inf_extent = makeObstacle(2, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  inf_extent.half_extents_m.y() = std::numeric_limits<double>::infinity();
  SANDO_CHECK_STATUS(engine.computeLayerReachability({inf_extent}, ego, grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  DynamicObstacle negative_extent =
      makeObstacle(3, Eigen::Vector3d::Zero(), Eigen::Vector3d(-0.1, 0.1, 0.1));
  SANDO_CHECK_STATUS(engine.computeLayerReachability({negative_extent}, ego, grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  DynamicObstacle nan_velocity = makeObstacle(4, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  nan_velocity.vel_bound.max_abs_vel_mps.z() = nan_value;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({nan_velocity}, ego, grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  DynamicObstacle negative_delay =
      makeObstacle(5, Eigen::Vector3d::Zero(), Eigen::Vector3d(0.1, 0.1, 0.1));
  negative_delay.uncertainty.communication_delay_sec = -0.1;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({negative_delay}, ego, grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, makeEgo(Eigen::Vector3d(0.1, nan_value, 0.1)),
                                                     grid, 1.0, sets),
                     StatusCode::kInvalidInput);

  // 非单调 / 空 / t_start < t_ref 时间网格
  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, ego, makeGrid(0.0, 0.0, {1.0, 0.5}), 1.0,
                                                     sets),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, ego, makeGrid(0.0, 0.0, {}), 1.0, sets),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, ego, makeGrid(1.0, 0.5, {2.0}), 1.0, sets),
                     StatusCode::kInvalidInput);

  // 负 / 非有限 max_stale_sec
  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, ego, grid, -0.1, sets),
                     StatusCode::kInvalidConfig);
  SANDO_CHECK_STATUS(engine.computeLayerReachability({}, ego, grid, nan_value, sets),
                     StatusCode::kInvalidConfig);

  ReachabilitySet worst;
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({nan_position}, ego, grid, 1.0, worst),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({}, ego, grid, -1.0, worst),
                     StatusCode::kInvalidConfig);
}

SANDO_TEST(reachability, shuffled_obstacles_produce_identical_sorted_boxes) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {0.5, 1.0});
  const auto ego = makeEgo(Eigen::Vector3d(0.2, 0.2, 0.2));

  DynamicObstacle o1 = makeObstacle(1, Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.2, 0.2, 0.2));
  o1.vel_bound.max_abs_vel_mps = Eigen::Vector3d(0.5, 0.0, 0.0);
  DynamicObstacle o2 = makeObstacle(2, Eigen::Vector3d(0.0, 2.0, 1.0), Eigen::Vector3d(0.3, 0.1, 0.2));
  DynamicObstacle o3 = makeObstacle(3, Eigen::Vector3d(-1.0, -1.0, 0.5), Eigen::Vector3d(0.1, 0.1, 0.1));
  o3.vel_bound.max_abs_vel_mps = Eigen::Vector3d(0.0, 0.0, 1.0);

  std::vector<ReachabilitySet> first;
  std::vector<ReachabilitySet> second;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({o3, o1, o2}, ego, grid, 5.0, first),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(engine.computeLayerReachability({o2, o3, o1}, ego, grid, 5.0, second),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(first.size(), std::size_t{2});
  SANDO_CHECK_EQ(second.size(), std::size_t{2});

  for (std::size_t n = 0; n < first.size(); ++n) {
    SANDO_CHECK_EQ(first.at(n).obstacle_boxes.size(), std::size_t{3});
    SANDO_CHECK_EQ(second.at(n).obstacle_boxes.size(), std::size_t{3});
    for (std::size_t k = 0; k < 3; ++k) {
      const auto& lhs = first.at(n).obstacle_boxes.at(k);
      const auto& rhs = second.at(n).obstacle_boxes.at(k);
      SANDO_CHECK_EQ(lhs.obstacle_id, rhs.obstacle_id);
      SANDO_CHECK_MATRIX_NEAR(lhs.min_corner_m, rhs.min_corner_m, 0.0);
      SANDO_CHECK_MATRIX_NEAR(lhs.max_corner_m, rhs.max_corner_m, 0.0);
    }
    SANDO_CHECK_EQ(first.at(n).obstacle_boxes.at(0).obstacle_id, 1);
    SANDO_CHECK_EQ(first.at(n).obstacle_boxes.at(1).obstacle_id, 2);
    SANDO_CHECK_EQ(first.at(n).obstacle_boxes.at(2).obstacle_id, 3);
  }
}

SANDO_TEST(reachability, worst_case_uses_last_layer_horizon) {
  ReachabilityEngine engine;
  const auto grid = makeGrid(0.0, 0.0, {0.5, 1.0, 1.5});
  const auto ego = makeEgo(Eigen::Vector3d(0.1, 0.1, 0.1));
  DynamicObstacle obs = makeObstacle(5, Eigen::Vector3d(2.0, 0.0, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));
  obs.vel_bound.max_abs_vel_mps = Eigen::Vector3d(0.5, 0.0, 0.0);

  std::vector<ReachabilitySet> layers;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, ego, grid, 5.0, layers),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(layers.size(), std::size_t{3});
  SANDO_CHECK_NEAR(layers.back().t_end_sec, 1.5, 1e-15);
  SANDO_CHECK_MATRIX_NEAR(halfExtentsOf(layers.back().obstacle_boxes.at(0)),
                          Eigen::Vector3d(1.1, 0.35, 0.35), 1e-15);

  ReachabilitySet worst;
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({obs}, ego, grid, 5.0, worst),
                     StatusCode::kOk);
  SANDO_CHECK_NEAR(worst.t_start_sec, 0.0, 1e-15);
  SANDO_CHECK_NEAR(worst.t_end_sec, 1.5, 1e-15);
  SANDO_CHECK_EQ(worst.obstacle_boxes.size(), std::size_t{1});
  SANDO_CHECK_MATRIX_NEAR(worst.obstacle_boxes.at(0).min_corner_m,
                          layers.back().obstacle_boxes.at(0).min_corner_m, 0.0);
  SANDO_CHECK_MATRIX_NEAR(worst.obstacle_boxes.at(0).max_corner_m,
                          layers.back().obstacle_boxes.at(0).max_corner_m, 0.0);

  // 单层时间轴时最坏情况集与唯一时间层完全一致
  const auto single_grid = makeGrid(0.0, 0.0, {0.5});
  ReachabilitySet single_worst;
  std::vector<ReachabilitySet> single_layers;
  SANDO_CHECK_STATUS(engine.computeWorstCaseReachability({obs}, ego, single_grid, 5.0, single_worst),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obs}, ego, single_grid, 5.0, single_layers),
                     StatusCode::kOk);
  SANDO_CHECK_MATRIX_NEAR(single_worst.obstacle_boxes.at(0).max_corner_m,
                          single_layers.at(0).obstacle_boxes.at(0).max_corner_m, 0.0);
}

SANDO_TEST_MAIN()
