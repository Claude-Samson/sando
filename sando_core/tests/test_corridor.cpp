#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "sando_core/corridor_builder.hpp"
#include "sando_core/polytope.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::CorridorBuildConfig;
using sando_core::CorridorBuilder;
using sando_core::CorridorMode;
using sando_core::HalfspacePolytope3D;
using sando_core::InflatedObstacleBox;
using sando_core::ReachabilitySet;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;
using sando_core::TimeLayeredCorridor;

CorridorBuildConfig makeConfig(CorridorMode mode) {
  CorridorBuildConfig cfg;
  cfg.mode = mode;
  cfg.local_bbox_half_extents_m = Eigen::Vector3d(3.0, 3.0, 3.0);
  cfg.map_min_m = Eigen::Vector3d(-200.0, -200.0, -10.0);
  cfg.map_max_m = Eigen::Vector3d(200.0, 200.0, 10.0);
  cfg.safety_margin_m = 0.0;
  return cfg;
}

InflatedObstacleBox makeBox(int id, const Eigen::Vector3d& center_m, const Eigen::Vector3d& half_m) {
  InflatedObstacleBox box;
  box.obstacle_id = id;
  box.min_corner_m = center_m - half_m;
  box.max_corner_m = center_m + half_m;
  return box;
}

TimeLayerGrid makeGrid(const std::vector<double>& layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = layer_end_sec;
  return grid;
}

ReachabilitySet makeSet(int layer_index, const std::vector<InflatedObstacleBox>& boxes) {
  ReachabilitySet set;
  set.layer_index = layer_index;
  set.t_start_sec = 0.0;
  set.t_end_sec = 1.0;
  set.obstacle_boxes = boxes;
  return set;
}

std::vector<Eigen::Vector3d> pathAlongX() {
  return {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(5.0, 0.0, 0.0)};
}

std::vector<Eigen::Vector3d> twoSegmentPathAlongX() {
  return {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(2.5, 0.0, 0.0),
          Eigen::Vector3d(5.0, 0.0, 0.0)};
}

std::vector<Eigen::Vector3d> boxProbes(const InflatedObstacleBox& box) {
  std::vector<Eigen::Vector3d> probes;
  probes.push_back(0.5 * (box.min_corner_m + box.max_corner_m));
  for (int i = 0; i < 8; ++i) {
    Eigen::Vector3d corner;
    corner.x() = (i & 1) ? box.max_corner_m.x() : box.min_corner_m.x();
    corner.y() = (i & 2) ? box.max_corner_m.y() : box.min_corner_m.y();
    corner.z() = (i & 4) ? box.max_corner_m.z() : box.min_corner_m.z();
    probes.push_back(corner);
  }
  return probes;
}

// 障碍物盒中心 + 8 个顶点均不得被严格包含于走廊内（允许切边界）
void expectBoxExcluded(const HalfspacePolytope3D& poly, const InflatedObstacleBox& box) {
  SANDO_CHECK(poly.isValid());
  for (const auto& probe : boxProbes(box)) {
    SANDO_CHECK(!poly.contains(probe, -1e-9));
  }
}

void expectStrictlyInside(const HalfspacePolytope3D& poly, const Eigen::Vector3d& point) {
  SANDO_CHECK(poly.isValid());
  SANDO_CHECK(poly.maxViolation(point) < -1e-9);
}

}  // namespace

// 同一输入（含障碍物乱序）连续构造两次，多面体 (A, b) 必须逐元素完全一致。
SANDO_TEST(corridor, deterministic_polytopes_for_shuffled_obstacles) {
  CorridorBuilder builder;
  const auto cfg = makeConfig(CorridorMode::kStaticOnly);
  const auto grid = makeGrid({1.0});
  const std::vector<InflatedObstacleBox> obstacles{
      makeBox(1, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25)),
      makeBox(2, Eigen::Vector3d(4.0, -1.2, 0.5), Eigen::Vector3d(0.3, 0.3, 0.3)),
      makeBox(3, Eigen::Vector3d(1.0, -2.0, 2.0), Eigen::Vector3d(0.2, 0.4, 0.3))};
  const std::vector<InflatedObstacleBox> shuffled{obstacles.at(2), obstacles.at(0),
                                                  obstacles.at(1)};

  TimeLayeredCorridor first;
  TimeLayeredCorridor second;
  SANDO_CHECK_STATUS(
      builder.buildCorridor(twoSegmentPathAlongX(), obstacles, {}, grid, cfg, first),
      StatusCode::kOk);
  SANDO_CHECK_STATUS(
      builder.buildCorridor(twoSegmentPathAlongX(), shuffled, {}, grid, cfg, second),
      StatusCode::kOk);
  SANDO_CHECK_EQ(first.numTimeLayers(), 1);
  SANDO_CHECK_EQ(second.numTimeLayers(), 1);
  SANDO_CHECK_EQ(first.numSpatialSegments(0), 2);
  SANDO_CHECK_EQ(second.numSpatialSegments(0), 2);

  for (int p = 0; p < first.numSpatialSegments(0); ++p) {
    const auto& lhs = first.layers.at(0).at(static_cast<std::size_t>(p));
    const auto& rhs = second.layers.at(0).at(static_cast<std::size_t>(p));
    SANDO_CHECK_MATRIX_NEAR(lhs.A, rhs.A, 0.0);
    SANDO_CHECK_MATRIX_NEAR(lhs.b, rhs.b, 0.0);
    SANDO_CHECK_MATRIX_NEAR(lhs.interior_seed, rhs.interior_seed, 0.0);
  }
}

// 精确障碍物排除 + 参考线段严格包含。
SANDO_TEST(corridor, obstacles_excluded_and_path_strictly_contained) {
  CorridorBuilder builder;
  const auto cfg = makeConfig(CorridorMode::kStaticOnly);
  const auto grid = makeGrid({1.0});
  const std::vector<InflatedObstacleBox> obstacles{
      makeBox(1, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25)),
      makeBox(2, Eigen::Vector3d(4.0, -1.2, 0.5), Eigen::Vector3d(0.3, 0.3, 0.3))};
  const auto path = twoSegmentPathAlongX();

  TimeLayeredCorridor corridor;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, obstacles, {}, grid, cfg, corridor),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), 2);

  for (int p = 0; p < corridor.numSpatialSegments(0); ++p) {
    const auto& poly = corridor.layers.at(0).at(static_cast<std::size_t>(p));
    SANDO_CHECK(poly.isNonEmpty());
    for (const auto& box : obstacles) {
      expectBoxExcluded(poly, box);
    }
    const std::size_t idx = static_cast<std::size_t>(p);
    expectStrictlyInside(poly, path.at(idx));
    expectStrictlyInside(poly, 0.5 * (path.at(idx) + path.at(idx + 1)));
    expectStrictlyInside(poly, path.at(idx + 1));
  }
}

// 修复 P1-4：kStaticOnly 严格忽略 dynamic_sets。
SANDO_TEST(corridor, static_only_mode_ignores_dynamic_sets) {
  CorridorBuilder builder;
  const auto grid = makeGrid({1.0});
  const auto path = pathAlongX();
  const auto dynamic_box = makeBox(9, Eigen::Vector3d(2.5, 0.8, 0.0), Eigen::Vector3d(0.5, 0.5, 0.5));
  const auto dynamic_set = makeSet(0, {dynamic_box});

  TimeLayeredCorridor clean;
  TimeLayeredCorridor with_dynamic;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, grid, makeConfig(CorridorMode::kStaticOnly),
                                           clean),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {dynamic_set}, grid,
                                           makeConfig(CorridorMode::kStaticOnly), with_dynamic),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(clean.numTimeLayers(), 1);
  SANDO_CHECK_EQ(with_dynamic.numTimeLayers(), 1);
  SANDO_CHECK_MATRIX_NEAR(clean.layers.at(0).at(0).A, with_dynamic.layers.at(0).at(0).A, 0.0);
  SANDO_CHECK_MATRIX_NEAR(clean.layers.at(0).at(0).b, with_dynamic.layers.at(0).at(0).b, 0.0);

  const Eigen::Vector3d probe(2.5, 0.31, 0.0);
  SANDO_CHECK(with_dynamic.layers.at(0).at(0).contains(probe, 1e-9));

  // 对照：时间分层模式下同一动态障碍物盒会被真实排除
  TimeLayeredCorridor layered;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {dynamic_set}, grid,
                                           makeConfig(CorridorMode::kTimeLayeredDynamic), layered),
                     StatusCode::kOk);
  SANDO_CHECK(layered.layers.at(0).at(0).maxViolation(probe) > 1e-6);
}

// kWorstCaseStatic：合并全部动态层，仅输出 1 层。
SANDO_TEST(corridor, worst_case_static_mode_merges_all_layers_into_one) {
  CorridorBuilder builder;
  const auto grid = makeGrid({0.5, 1.0});
  const auto path = pathAlongX();
  const auto far_box = makeBox(1, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));
  const auto near_box = makeBox(1, Eigen::Vector3d(2.0, 1.0, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));

  TimeLayeredCorridor corridor;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {makeSet(0, {far_box}), makeSet(1, {near_box})},
                                           grid, makeConfig(CorridorMode::kWorstCaseStatic), corridor),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(corridor.numTimeLayers(), 1);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), 1);
  SANDO_CHECK_EQ(corridor.mappedLayerIndex(0), 0);
  SANDO_CHECK_EQ(corridor.mappedLayerIndex(3), 0);

  const auto& poly = corridor.layers.at(0).at(0);
  expectBoxExcluded(poly, far_box);
  expectBoxExcluded(poly, near_box);
  expectStrictlyInside(poly, Eigen::Vector3d(2.5, 0.0, 0.0));
}

// kTimeLayeredDynamic：输出 N 层，且随时间层膨胀走廊严格收缩。
SANDO_TEST(corridor, time_layered_mode_shrinks_with_later_layers) {
  CorridorBuilder builder;
  const auto grid = makeGrid({0.5, 1.0});
  const auto path = pathAlongX();
  const auto early_box = makeBox(1, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));
  const auto late_box = makeBox(1, Eigen::Vector3d(2.0, 1.0, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));

  TimeLayeredCorridor corridor;
  SANDO_CHECK_STATUS(
      builder.buildCorridor(path, {}, {makeSet(0, {early_box}), makeSet(1, {late_box})}, grid,
                            makeConfig(CorridorMode::kTimeLayeredDynamic), corridor),
      StatusCode::kOk);
  SANDO_CHECK(corridor.mode == CorridorMode::kTimeLayeredDynamic);
  SANDO_CHECK_EQ(corridor.numTimeLayers(), 2);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), 1);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(1), 1);
  SANDO_CHECK_EQ(corridor.mappedLayerIndex(1), 1);

  const auto& early_poly = corridor.layers.at(0).at(0);
  const auto& late_poly = corridor.layers.at(1).at(0);
  expectBoxExcluded(early_poly, early_box);
  expectBoxExcluded(late_poly, late_box);

  // 该点位于早期时间层走廊内，但被晚期时间层膨胀后的障碍物推出走廊
  const Eigen::Vector3d probe(2.0, 1.6, 0.0);
  SANDO_CHECK(early_poly.contains(probe, 1e-9));
  SANDO_CHECK(late_poly.maxViolation(probe) > 1e-6);
  SANDO_CHECK(late_poly.maxViolation(probe) > early_poly.maxViolation(probe));
}

SANDO_TEST(corridor, empty_corridor_when_reference_segment_is_covered) {
  CorridorBuilder builder;
  const auto grid = makeGrid({1.0});
  const auto flooded = makeBox(1, Eigen::Vector3d(2.5, 0.0, 0.0), Eigen::Vector3d(0.5, 0.5, 0.5));

  TimeLayeredCorridor corridor;
  SANDO_CHECK_STATUS(builder.buildCorridor(pathAlongX(), {flooded}, {}, grid,
                                           makeConfig(CorridorMode::kStaticOnly), corridor),
                     StatusCode::kEmptyCorridor);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), 1);
  SANDO_CHECK(!corridor.layers.at(0).at(0).isValid());
}

SANDO_TEST(corridor, invalid_config_and_input_rejected) {
  CorridorBuilder builder;
  const auto grid = makeGrid({1.0});
  const auto path = pathAlongX();
  TimeLayeredCorridor corridor;

  CorridorBuildConfig zero_bbox = makeConfig(CorridorMode::kStaticOnly);
  zero_bbox.local_bbox_half_extents_m = Eigen::Vector3d(0.0, 3.0, 3.0);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, grid, zero_bbox, corridor),
                     StatusCode::kInvalidConfig);

  CorridorBuildConfig negative_margin = makeConfig(CorridorMode::kStaticOnly);
  negative_margin.safety_margin_m = -0.1;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, grid, negative_margin, corridor),
                     StatusCode::kInvalidConfig);

  CorridorBuildConfig inverted_map = makeConfig(CorridorMode::kStaticOnly);
  inverted_map.map_min_m = Eigen::Vector3d(200.0, 200.0, 10.0);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, grid, inverted_map, corridor),
                     StatusCode::kInvalidConfig);

  const auto cfg = makeConfig(CorridorMode::kStaticOnly);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, makeGrid({1.0, 0.5}), cfg, corridor),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {}, {}, makeGrid({}), cfg, corridor),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(builder.buildCorridor({Eigen::Vector3d(0.0, 0.0, 0.0)}, {}, {}, grid, cfg,
                                           corridor),
                     StatusCode::kInvalidInput);

  const double nan_value = std::nan("");
  SANDO_CHECK_STATUS(builder.buildCorridor({Eigen::Vector3d(0.0, 0.0, 0.0),
                                            Eigen::Vector3d(nan_value, 0.0, 0.0)},
                                           {}, {}, grid, cfg, corridor),
                     StatusCode::kInvalidInput);

  InflatedObstacleBox inverted_box;
  inverted_box.obstacle_id = 4;
  inverted_box.min_corner_m = Eigen::Vector3d(1.0, 1.0, 1.0);
  inverted_box.max_corner_m = Eigen::Vector3d(-1.0, -1.0, -1.0);
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {inverted_box}, {}, grid, cfg, corridor),
                     StatusCode::kInvalidInput);

  // 动态层数与时间网格不匹配
  const auto box = makeBox(2, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));
  SANDO_CHECK_STATUS(
      builder.buildCorridor(path, {}, {makeSet(0, {box})}, makeGrid({0.5, 1.0}),
                            makeConfig(CorridorMode::kTimeLayeredDynamic), corridor),
      StatusCode::kInvalidInput);

  // 动态层内障碍物盒非法
  InflatedObstacleBox nan_box = box;
  nan_box.max_corner_m.z() = nan_value;
  SANDO_CHECK_STATUS(
      builder.buildCorridor(path, {}, {makeSet(0, {nan_box})}, grid,
                            makeConfig(CorridorMode::kTimeLayeredDynamic), corridor),
      StatusCode::kInvalidInput);
}

// safety_margin_m > 0 必须真实内缩走廊（同一探针点由内部变为外部）。
SANDO_TEST(corridor, safety_margin_shrinks_corridor) {
  CorridorBuilder builder;
  const auto grid = makeGrid({1.0});
  const auto path = pathAlongX();
  const auto obstacle = makeBox(1, Eigen::Vector3d(2.0, 1.5, 1.0), Eigen::Vector3d(0.25, 0.25, 0.25));
  const Eigen::Vector3d probe(2.0, 1.6, 0.0);

  TimeLayeredCorridor without_margin;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {obstacle}, {}, grid,
                                           makeConfig(CorridorMode::kStaticOnly), without_margin),
                     StatusCode::kOk);
  SANDO_CHECK(without_margin.layers.at(0).at(0).contains(probe, 1e-9));

  CorridorBuildConfig with_margin_cfg = makeConfig(CorridorMode::kStaticOnly);
  with_margin_cfg.safety_margin_m = 0.5;
  TimeLayeredCorridor with_margin;
  SANDO_CHECK_STATUS(builder.buildCorridor(path, {obstacle}, {}, grid, with_margin_cfg, with_margin),
                     StatusCode::kOk);
  SANDO_CHECK(with_margin.layers.at(0).at(0).maxViolation(probe) > 1e-6);
}

SANDO_TEST_MAIN()
