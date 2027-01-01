#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ConvexPolygon2D;
using sando_core::CorridorMode;
using sando_core::DynamicRoadObstacle2D;
using sando_core::HalfspacePolytope2D;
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

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

RoadCorridorBuildConfig2D baseConfig(CorridorMode mode) {
  RoadCorridorBuildConfig2D cfg;
  cfg.mode = mode;
  cfg.local_lon_margin_m = 6.0;
  cfg.local_lat_margin_m = 6.0;
  cfg.map_min_m = V2(-500.0, -500.0);
  cfg.map_max_m = V2(500.0, 500.0);
  cfg.safety_margin_m = 0.0;
  cfg.default_heading_tol_rad = 0.15;
  return cfg;
}

TimeLayerGrid makeGrid(std::vector<double> layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = std::move(layer_end_sec);
  return grid;
}

RoadTopologyBranch makeBranch(int id, std::string label, std::vector<Eigen::Vector2d> waypoints) {
  RoadTopologyBranch branch;
  branch.branch_id = id;
  branch.label = std::move(label);
  branch.waypoints = std::move(waypoints);
  return branch;
}

StaticRoadObstacle2D makeBoxObstacle(int id, const Eigen::Vector2d& center, double heading,
                                     double half_length, double half_width) {
  StaticRoadObstacle2D obstacle;
  obstacle.id = id;
  obstacle.polygon = ConvexPolygon2D::fromOrientedBox(center, heading, half_length, half_width);
  return obstacle;
}

// 与 test_corridor.cpp 一致：顶点只要不严格位于走廊内部即视为被排除（允许落在边界上）。
void expectVerticesExcluded(const HalfspacePolytope2D& poly, const ConvexPolygon2D& obstacle) {
  SANDO_CHECK(poly.isValid());
  for (const auto& vertex : obstacle.vertices) {
    SANDO_CHECK(!poly.contains(vertex, -1e-9));
  }
}

ReferenceLine2D makeStraightRef(const std::vector<Eigen::Vector2d>& waypoints, double left,
                                double right) {
  ReferenceLine2D ref;
  const std::vector<double> widths(waypoints.size(), left);
  const std::vector<double> right_widths(waypoints.size(), right);
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints, widths, right_widths, ref),
                     StatusCode::kOk);
  return ref;
}

}  // namespace

// 场景 1：圆弧弯道。raw_layers 不穿越内外路沿；沿弯道放置的整车多边形严格位于 raw_layers 内。
SANDO_TEST(road_corridor_2d, arc_curve_keeps_full_footprint_inside_raw_layers) {
  const double radius = 20.0;
  const double start_angle = -sando_core::kPi / 2.0;
  const double sweep = sando_core::kPi / 3.0;
  const int num_segments = 6;
  const Eigen::Vector2d center(0.0, radius);

  std::vector<Eigen::Vector2d> waypoints;
  for (int i = 0; i <= num_segments; ++i) {
    const double angle = start_angle + sweep * static_cast<double>(i) / num_segments;
    waypoints.push_back(center + radius * V2(std::cos(angle), std::sin(angle)));
  }
  const ReferenceLine2D ref = makeStraightRef(waypoints, 3.5, 3.5);
  SANDO_CHECK(ref.isValid());
  SANDO_CHECK(ref.totalLengthM() > 20.0 && ref.totalLengthM() < 21.0);

  const RoadTopologyBranch branch = makeBranch(0, "arc", waypoints);
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(2.0, 2.0, 1.0);
  SANDO_CHECK(ego.isValid());

  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, ego, makeGrid({1.0}),
                         baseConfig(CorridorMode::kStaticOnly), corridor),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(corridor.numTimeLayers(), 1);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), num_segments);

  for (int p = 0; p < corridor.numSpatialSegments(0); ++p) {
    const auto& raw = corridor.raw_layers[0][static_cast<size_t>(p)];
    const auto& ego_ref = corridor.ego_ref_layers[0][static_cast<size_t>(p)];
    SANDO_CHECK(raw.isValid());
    SANDO_CHECK(raw.isNonEmpty());
    SANDO_CHECK(ego_ref.isValid());
    SANDO_CHECK(ego_ref.isNonEmpty());

    const Eigen::Vector2d a = branch.waypoints[static_cast<size_t>(p)];
    const Eigen::Vector2d b = branch.waypoints[static_cast<size_t>(p) + 1];
    const Eigen::Vector2d midpoint = 0.5 * (a + b);
    const Eigen::Vector2d tangent = (b - a).normalized();
    const Eigen::Vector2d left_normal(-tangent.y(), tangent.x());

    SANDO_CHECK(raw.contains(midpoint, 1e-9));
    SANDO_CHECK(raw.maxViolation(midpoint + 3.75 * left_normal) > 1e-9);
    SANDO_CHECK(raw.maxViolation(midpoint - 3.75 * left_normal) > 1e-9);

    const ConvexPolygon2D footprint =
        ego.transformed(midpoint, std::atan2(tangent.y(), tangent.x()));
    SANDO_CHECK(raw.maxFootprintViolation(footprint) <= 1e-9);
  }
}

// 场景 2：十字路口 90° 转弯。路口转角路沿静态障碍物被 raw_layers 排除，ego_ref_layers 合法非空。
SANDO_TEST(road_corridor_2d, right_angle_junction_excludes_corner_curb_obstacle) {
  const std::vector<Eigen::Vector2d> waypoints{V2(0.0, 0.0), V2(10.0, 0.0), V2(10.0, 10.0)};
  const ReferenceLine2D ref = makeStraightRef(waypoints, 3.5, 3.5);
  const RoadTopologyBranch branch = makeBranch(0, "turn90", waypoints);
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(1.8, 1.8, 0.9);
  SANDO_CHECK(ego.isValid());

  const StaticRoadObstacle2D corner = makeBoxObstacle(7, V2(12.2, 2.0), 0.0, 0.6, 0.6);
  SANDO_CHECK(corner.isValid());

  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {corner}, {}, ego, makeGrid({1.0}),
                         baseConfig(CorridorMode::kStaticOnly), corridor),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(corridor.numTimeLayers(), 1);
  SANDO_CHECK_EQ(corridor.numSpatialSegments(0), 2);

  for (int p = 0; p < corridor.numSpatialSegments(0); ++p) {
    const auto& raw = corridor.raw_layers[0][static_cast<size_t>(p)];
    const auto& ego_ref = corridor.ego_ref_layers[0][static_cast<size_t>(p)];
    SANDO_CHECK(raw.isValid());
    SANDO_CHECK(ego_ref.isValid());
    SANDO_CHECK(ego_ref.isNonEmpty());
    expectVerticesExcluded(raw, corner.polygon);
    SANDO_CHECK(!raw.contains(corner.polygon.vertices.front(), -1e-9));
  }
}

// 场景 3：窄路整车包络拦截。路宽 2.2 m 装不下 2.5 m 车宽；放宽至 3.6 m 后可通行。
SANDO_TEST(road_corridor_2d, narrow_road_rejects_oversized_vehicle_envelope) {
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(1.5, 1.5, 1.25);
  SANDO_CHECK(ego.isValid());
  const auto cfg = baseConfig(CorridorMode::kStaticOnly);
  const auto grid = makeGrid({1.0});
  const std::vector<Eigen::Vector2d> waypoints{V2(0.0, 0.0), V2(10.0, 0.0)};

  const ReferenceLine2D narrow_ref = makeStraightRef(waypoints, 1.1, 1.1);
  const RoadTopologyBranch narrow_branch = makeBranch(0, "narrow", waypoints);
  TimeLayeredRoadCorridor2D narrow;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         narrow_ref, narrow_branch, {}, {}, ego, grid, cfg, narrow),
                     StatusCode::kEmptyCorridor);
  SANDO_CHECK(narrow.raw_layers[0][0].isValid());
  SANDO_CHECK(narrow.raw_layers[0][0].isNonEmpty());
  SANDO_CHECK(!narrow.ego_ref_layers[0][0].isValid());

  const ReferenceLine2D wide_ref = makeStraightRef(waypoints, 1.8, 1.8);
  const RoadTopologyBranch wide_branch = makeBranch(1, "wide", waypoints);
  TimeLayeredRoadCorridor2D wide;
  SANDO_CHECK_STATUS(
      RoadCorridorBuilder2D{}.buildCorridor(wide_ref, wide_branch, {}, {}, ego, grid, cfg, wide),
      StatusCode::kOk);
  SANDO_CHECK(wide.ego_ref_layers[0][0].isValid());
  SANDO_CHECK(wide.ego_ref_layers[0][0].isNonEmpty());
}

// 场景 4：多拓扑并线。右车道被堵死，keep_lane 无解而 left_lane_change 可行，整体返回 kOk。
SANDO_TEST(road_corridor_2d, topology_corridors_lane_change_bypasses_blocked_lane) {
  const std::vector<Eigen::Vector2d> ref_waypoints{V2(0.0, 0.0), V2(10.0, 0.0), V2(20.0, 0.0)};
  const ReferenceLine2D ref = makeStraightRef(ref_waypoints, 3.5, 3.5);

  const RoadTopologyBranch keep_lane =
      makeBranch(0, "keep_lane", {V2(0.0, -1.75), V2(20.0, -1.75)});
  const RoadTopologyBranch left_lane_change =
      makeBranch(1, "left_lane_change", {V2(0.0, -1.75), V2(10.0, 1.75), V2(20.0, 1.75)});
  const StaticRoadObstacle2D blocker = makeBoxObstacle(1, V2(10.0, -1.75), 0.0, 1.0, 0.6);
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(1.8, 1.8, 0.8);
  SANDO_CHECK(ego.isValid());

  std::vector<TimeLayeredRoadCorridor2D> corridors;
  std::vector<StatusCode> statuses;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildTopologyCorridors(
                         ref, {keep_lane, left_lane_change}, {blocker}, {}, ego,
                         makeGrid({1.0}), baseConfig(CorridorMode::kStaticOnly), corridors, statuses),
                     StatusCode::kOk);
  SANDO_CHECK(corridors.size() == 2);
  SANDO_CHECK(statuses.size() == 2);
  SANDO_CHECK_STATUS(statuses[0], StatusCode::kEmptyCorridor);
  SANDO_CHECK_STATUS(statuses[1], StatusCode::kOk);
}

// 场景 5：2D 有向动态障碍可达集。各向异性膨胀、零速保留本体、时延延展与错误码。
SANDO_TEST(road_corridor_2d, reachability_anisotropic_expansion_and_error_codes) {
  const RoadReachabilityEngine2D engine;
  const double heading = sando_core::kPi / 4.0;
  const Eigen::Vector2d lon(std::cos(heading), std::sin(heading));
  const Eigen::Vector2d lat(-std::sin(heading), std::cos(heading));
  const auto grid = makeGrid({0.5, 1.0});

  DynamicRoadObstacle2D obstacle;
  obstacle.id = 1;
  obstacle.stamp_sec = 0.0;
  obstacle.center_m = V2(0.0, 0.0);
  obstacle.heading_rad = heading;
  obstacle.half_length_m = 1.0;
  obstacle.half_width_m = 0.5;
  obstacle.v_lon_max_mps = 10.0;
  obstacle.v_lat_max_mps = 0.5;
  SANDO_CHECK(obstacle.isValid());

  std::vector<RoadReachabilitySet2D> sets;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obstacle}, grid, 1.0, sets),
                     StatusCode::kOk);
  SANDO_CHECK(sets.size() == 2);

  const auto& late_poly = sets[1].obstacles.at(0).polygon;
  SANDO_CHECK(late_poly.isValid());
  SANDO_CHECK_NEAR(late_poly.supportMax(lon), 11.0, 1e-9);
  SANDO_CHECK_NEAR(late_poly.supportMin(lon), -11.0, 1e-9);
  SANDO_CHECK_NEAR(late_poly.supportMax(lat), 1.0, 1e-9);
  SANDO_CHECK_NEAR(late_poly.supportMin(lat), -1.0, 1e-9);
  SANDO_CHECK(late_poly.supportMax(lon) > late_poly.supportMax(lat));

  const auto& early_poly = sets[0].obstacles.at(0).polygon;
  SANDO_CHECK_NEAR(early_poly.supportMax(lon), 6.0, 1e-9);
  SANDO_CHECK_NEAR(early_poly.supportMax(lat), 0.75, 1e-9);

  DynamicRoadObstacle2D still;
  still.id = 2;
  still.heading_rad = heading;
  still.half_length_m = 2.0;
  still.half_width_m = 1.0;
  still.v_lon_max_mps = 0.0;
  still.v_lat_max_mps = 0.0;
  std::vector<RoadReachabilitySet2D> still_sets;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({still}, grid, 1.0, still_sets),
                     StatusCode::kOk);
  const auto& still_poly = still_sets[0].obstacles.at(0).polygon;
  SANDO_CHECK_NEAR(still_poly.supportMax(lon), 2.0, 1e-9);
  SANDO_CHECK_NEAR(still_poly.supportMax(lat), 1.0, 1e-9);

  DynamicRoadObstacle2D delayed = obstacle;
  delayed.id = 3;
  delayed.uncertainty.communication_delay_sec = 0.3;
  delayed.uncertainty.perception_delay_sec = 0.2;
  std::vector<RoadReachabilitySet2D> delayed_sets;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({delayed}, grid, 1.0, delayed_sets),
                     StatusCode::kOk);
  SANDO_CHECK_NEAR(delayed_sets[1].obstacles.at(0).polygon.supportMax(lon), 16.0, 1e-9);

  TimeLayerGrid shifted = makeGrid({0.6, 1.0});
  shifted.t_start_sec = 0.4;
  std::vector<RoadReachabilitySet2D> shifted_sets;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obstacle}, shifted, 1.0, shifted_sets),
                     StatusCode::kOk);
  SANDO_CHECK_NEAR(shifted_sets[0].t_start_sec, 0.4, 1e-12);
  SANDO_CHECK_NEAR(shifted_sets[1].t_start_sec, 0.6, 1e-12);

  std::vector<RoadReachabilitySet2D> scratch;
  DynamicRoadObstacle2D stale = obstacle;
  stale.stamp_sec = -5.0;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({stale}, grid, 1.0, scratch),
                     StatusCode::kStalePrediction);

  DynamicRoadObstacle2D future = obstacle;
  future.stamp_sec = 0.5;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({future}, grid, 1.0, scratch),
                     StatusCode::kStalePrediction);

  SANDO_CHECK_STATUS(engine.computeLayerReachability({obstacle}, grid, -1.0, scratch),
                     StatusCode::kInvalidConfig);

  DynamicRoadObstacle2D nan_obstacle = obstacle;
  nan_obstacle.half_length_m = std::nan("");
  SANDO_CHECK_STATUS(engine.computeLayerReachability({nan_obstacle}, grid, 1.0, scratch),
                     StatusCode::kInvalidInput);

  DynamicRoadObstacle2D negative = obstacle;
  negative.half_width_m = -1.0;
  SANDO_CHECK_STATUS(engine.computeLayerReachability({negative}, grid, 1.0, scratch),
                     StatusCode::kInvalidInput);

  TimeLayerGrid bad_grid;
  bad_grid.layer_end_sec.clear();
  SANDO_CHECK_STATUS(engine.computeLayerReachability({obstacle}, bad_grid, 1.0, scratch),
                     StatusCode::kInvalidInput);
}

// 场景 6：三种模式隔离与分层收缩。
SANDO_TEST(road_corridor_2d, corridor_modes_isolation_and_layer_shrink) {
  const std::vector<Eigen::Vector2d> waypoints{V2(0.0, 0.0), V2(10.0, 0.0)};
  const ReferenceLine2D ref = makeStraightRef(waypoints, 3.5, 3.5);
  const RoadTopologyBranch branch = makeBranch(0, "keep", waypoints);
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(1.8, 1.8, 0.8);
  SANDO_CHECK(ego.isValid());

  const StaticRoadObstacle2D layer0_box = makeBoxObstacle(1, V2(5.0, 2.0), 0.0, 0.5, 0.5);
  const StaticRoadObstacle2D layer1_box = makeBoxObstacle(2, V2(5.0, 1.0), 0.0, 0.5, 0.5);
  RoadReachabilitySet2D set0;
  set0.layer_index = 0;
  set0.t_start_sec = 0.0;
  set0.t_end_sec = 0.5;
  set0.obstacles = {layer0_box};
  RoadReachabilitySet2D set1;
  set1.layer_index = 1;
  set1.t_start_sec = 0.5;
  set1.t_end_sec = 1.0;
  set1.obstacles = {layer1_box};
  const std::vector<RoadReachabilitySet2D> dynamic_sets{set0, set1};
  const auto grid = makeGrid({0.5, 1.0});

  TimeLayeredRoadCorridor2D clean;
  TimeLayeredRoadCorridor2D with_dynamic;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, {}, ego, grid,
                         baseConfig(CorridorMode::kStaticOnly), clean),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, dynamic_sets, ego, grid,
                         baseConfig(CorridorMode::kStaticOnly), with_dynamic),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(clean.numTimeLayers(), 1);
  SANDO_CHECK_EQ(with_dynamic.numTimeLayers(), 1);
  SANDO_CHECK_MATRIX_NEAR(clean.raw_layers[0][0].A, with_dynamic.raw_layers[0][0].A, 0.0);
  SANDO_CHECK_MATRIX_NEAR(clean.raw_layers[0][0].b, with_dynamic.raw_layers[0][0].b, 0.0);

  TimeLayeredRoadCorridor2D worst;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, dynamic_sets, ego, grid,
                         baseConfig(CorridorMode::kWorstCaseStatic), worst),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(worst.numTimeLayers(), 1);

  TimeLayeredRoadCorridor2D layered;
  SANDO_CHECK_STATUS(RoadCorridorBuilder2D{}.buildCorridor(
                         ref, branch, {}, dynamic_sets, ego, grid,
                         baseConfig(CorridorMode::kTimeLayeredDynamic), layered),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(layered.numTimeLayers(), 2);

  const Eigen::Vector2d probe(5.0, 1.2);
  SANDO_CHECK(layered.raw_layers[0][0].contains(probe, 1e-9));
  SANDO_CHECK(layered.raw_layers[1][0].maxViolation(probe) > 1e-6);
  SANDO_CHECK(layered.raw_layers[1][0].maxViolation(probe) >
              layered.raw_layers[0][0].maxViolation(probe));
}

// 场景 7：确定性与异常输入。乱序障碍物两次构造 (A, b) 逐元素一致；非法输入返回错误码。
SANDO_TEST(road_corridor_2d, deterministic_and_invalid_inputs) {
  const std::vector<Eigen::Vector2d> waypoints{V2(0.0, 0.0), V2(10.0, 0.0)};
  const ReferenceLine2D ref = makeStraightRef(waypoints, 3.5, 3.5);
  const RoadTopologyBranch branch = makeBranch(0, "keep", waypoints);
  const ConvexPolygon2D ego = ConvexPolygon2D::fromAsymmetricBox(1.8, 1.8, 0.8);
  const auto grid = makeGrid({1.0});
  const auto cfg = baseConfig(CorridorMode::kStaticOnly);
  const RoadCorridorBuilder2D builder;

  const StaticRoadObstacle2D o1 = makeBoxObstacle(1, V2(3.0, 2.2), 0.0, 0.4, 0.4);
  const StaticRoadObstacle2D o2 = makeBoxObstacle(2, V2(7.0, -2.0), 0.3, 0.4, 0.4);
  TimeLayeredRoadCorridor2D first;
  TimeLayeredRoadCorridor2D second;
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {o1, o2}, {}, ego, grid, cfg, first),
                     StatusCode::kOk);
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {o2, o1}, {}, ego, grid, cfg, second),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(first.numSpatialSegments(0), 1);
  for (int p = 0; p < first.numSpatialSegments(0); ++p) {
    const auto& a = first.raw_layers[0][static_cast<size_t>(p)];
    const auto& b = second.raw_layers[0][static_cast<size_t>(p)];
    SANDO_CHECK_MATRIX_NEAR(a.A, b.A, 0.0);
    SANDO_CHECK_MATRIX_NEAR(a.b, b.b, 0.0);
    SANDO_CHECK_MATRIX_NEAR(a.interior_seed, b.interior_seed, 0.0);
  }

  TimeLayeredRoadCorridor2D scratch;

  RoadCorridorBuildConfig2D zero_margin = cfg;
  zero_margin.local_lon_margin_m = 0.0;
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {}, ego, grid, zero_margin, scratch),
                     StatusCode::kInvalidConfig);

  RoadCorridorBuildConfig2D inverted_map = cfg;
  inverted_map.map_min_m = V2(500.0, 500.0);
  inverted_map.map_max_m = V2(-500.0, -500.0);
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {}, ego, grid, inverted_map, scratch),
                     StatusCode::kInvalidConfig);

  RoadCorridorBuildConfig2D wide_heading = cfg;
  wide_heading.default_heading_tol_rad = sando_core::kPi + 0.1;
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {}, ego, grid, wide_heading, scratch),
                     StatusCode::kInvalidConfig);

  RoadCorridorBuildConfig2D negative_margin = cfg;
  negative_margin.safety_margin_m = -0.1;
  SANDO_CHECK_STATUS(
      builder.buildCorridor(ref, branch, {}, {}, ego, grid, negative_margin, scratch),
      StatusCode::kInvalidConfig);

  SANDO_CHECK_STATUS(
      builder.buildCorridor(ref, branch, {}, {}, ego, makeGrid({1.0, 0.5}), cfg, scratch),
      StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {}, ego, makeGrid({}), cfg, scratch),
                     StatusCode::kInvalidInput);

  const ReferenceLine2D empty_ref;
  SANDO_CHECK_STATUS(builder.buildCorridor(empty_ref, branch, {}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  const ConvexPolygon2D invalid_ego = ConvexPolygon2D::fromAsymmetricBox(1.8, 1.8, 0.0);
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {}, invalid_ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  const RoadTopologyBranch single_point = makeBranch(9, "single", {V2(0.0, 0.0)});
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, single_point, {}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  const RoadTopologyBranch nan_waypoint =
      makeBranch(10, "nan", {V2(0.0, 0.0), V2(std::nan(""), 0.0)});
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, nan_waypoint, {}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  RoadTopologyBranch bad_heading = makeBranch(11, "bad", waypoints);
  bad_heading.segment_heading_min_rad = {-0.1, 0.1};
  bad_heading.segment_heading_max_rad = {0.1, 0.2};
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, bad_heading, {}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  RoadTopologyBranch inverted_heading = makeBranch(12, "inverted", waypoints);
  inverted_heading.segment_heading_min_rad = {0.5};
  inverted_heading.segment_heading_max_rad = {0.1};
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, inverted_heading, {}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);

  RoadReachabilitySet2D one_set;
  one_set.obstacles = {o1};
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {}, {one_set}, ego, makeGrid({0.5, 1.0}),
                                           baseConfig(CorridorMode::kTimeLayeredDynamic), scratch),
                     StatusCode::kInvalidInput);

  const StaticRoadObstacle2D degenerate = makeBoxObstacle(13, V2(2.0, 0.0), 0.0, 0.0, 0.4);
  SANDO_CHECK(!degenerate.isValid());
  SANDO_CHECK_STATUS(builder.buildCorridor(ref, branch, {degenerate}, {}, ego, grid, cfg, scratch),
                     StatusCode::kInvalidInput);
}

SANDO_TEST_MAIN()
