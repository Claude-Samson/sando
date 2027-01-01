#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/prediction_reachability.hpp"
#include "sando_core/prediction_types.hpp"
#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ActorClass;
using sando_core::ActorLayerDecision;
using sando_core::ActorPrediction2D;
using sando_core::ActorPredictionSet;
using sando_core::ConvexPolygon2D;
using sando_core::CorridorMode;
using sando_core::FallbackReason;
using sando_core::HalfspacePolytope2D;
using sando_core::ModeConditionedCorridor2D;
using sando_core::PredictedMode2D;
using sando_core::PredictedWaypoint2D;
using sando_core::PredictionCorridorBuilder;
using sando_core::PredictionErrorBudget2D;
using sando_core::PredictionReachabilityConfig;
using sando_core::PredictionReachabilityEngine;
using sando_core::ReferenceLine2D;
using sando_core::RoadCorridorBuildConfig2D;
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
using sando_core::TruckValidationReport;

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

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

RoadTopologyBranch makeBranch(const std::vector<Eigen::Vector2d>& waypoints,
                              const std::string& label = "keep_lane") {
  RoadTopologyBranch branch;
  branch.branch_id = 0;
  branch.label = label;
  branch.waypoints = waypoints;
  return branch;
}

TimeLayerGrid makeGrid(double t_ref_sec,
                       double t_start_sec,
                       std::vector<double> layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = t_ref_sec;
  grid.t_start_sec = t_start_sec;
  grid.layer_end_sec = std::move(layer_end_sec);
  SANDO_CHECK(grid.isValid());
  return grid;
}

PredictionReachabilityConfig basePredConfig() {
  PredictionReachabilityConfig cfg;
  cfg.max_state_stale_sec = 0.5;
  cfg.max_prediction_stale_sec = 0.3;
  cfg.min_prediction_confidence = 0.3;
  cfg.min_track_age_sec = 0.2;
  cfg.min_mode_probability_for_hard_safety = 0.01;
  cfg.require_calibrated_covariance = true;
  cfg.max_cov_error_radius_m = 5.0;
  return cfg;
}

RoadCorridorBuildConfig2D baseCorridorConfig() {
  RoadCorridorBuildConfig2D cfg;
  cfg.mode = CorridorMode::kTimeLayeredDynamic;
  cfg.local_lon_margin_m = 6.0;
  cfg.local_lat_margin_m = 6.0;
  cfg.map_min_m = V2(-500.0, -500.0);
  cfg.map_max_m = V2(500.0, 500.0);
  cfg.safety_margin_m = 0.0;
  cfg.default_heading_tol_rad = 0.15;
  return cfg;
}

ConvexPolygon2D smallEgo() { return ConvexPolygon2D::fromAsymmetricBox(2.0, 2.0, 1.0); }

PredictedWaypoint2D makeWaypoint(double t_sec, const Eigen::Vector2d& pos) {
  PredictedWaypoint2D wp;
  wp.t_sec = t_sec;
  wp.pos = pos;
  wp.heading_rad = 0.0;
  wp.cov_2x2 = Eigen::Matrix2d::Zero();
  wp.explicit_error_lon_m = 0.0;
  wp.explicit_error_lat_m = 0.0;
  return wp;
}

PredictedMode2D makeMode(int mode_id,
                         const std::string& label,
                         double probability,
                         const std::vector<PredictedWaypoint2D>& waypoints) {
  PredictedMode2D mode;
  mode.mode_id = mode_id;
  mode.label = label;
  mode.probability = probability;
  mode.covariance_calibrated = true;
  mode.chi2_scale_sigma = 3.408;
  mode.waypoints = waypoints;
  SANDO_CHECK(mode.isValid());
  return mode;
}

ActorPrediction2D makeActor(int track_id,
                            const Eigen::Vector2d& center,
                            const Eigen::Vector2d& vel,
                            const std::vector<PredictedMode2D>& modes) {
  ActorPrediction2D actor;
  actor.track_id = track_id;
  actor.actor_class = ActorClass::kVehicle;
  actor.state_stamp_sec = 0.0;
  actor.prediction_stamp_sec = 0.0;
  actor.center_m = center;
  actor.heading_rad = 0.0;
  actor.vel_mps = vel;
  actor.half_length_m = 2.4;
  actor.half_width_m = 1.0;
  actor.source = "test_predictor";
  actor.confidence = 1.0;
  actor.track_age_sec = 1.0;
  actor.is_occluded = false;
  actor.is_track_lost = false;
  actor.fallback_v_lon_max_mps = 5.0;
  actor.fallback_v_lat_max_mps = 0.5;
  actor.fallback_a_lon_max_mps2 = 2.0;
  actor.fallback_a_lat_max_mps2 = 0.5;
  actor.error_budget = PredictionErrorBudget2D{};
  actor.modes = modes;
  SANDO_CHECK(actor.isValid());
  return actor;
}

std::vector<PredictedWaypoint2D> straightWaypoints(double x0,
                                                   double y,
                                                   double speed_mps,
                                                   const std::vector<double>& times) {
  std::vector<PredictedWaypoint2D> waypoints;
  waypoints.reserve(times.size());
  for (double t : times) {
    waypoints.push_back(makeWaypoint(t, V2(x0 + speed_mps * t, y)));
  }
  return waypoints;
}

void expectPolygonVerticesExcluded(const HalfspacePolytope2D& poly,
                                   const ConvexPolygon2D& polygon) {
  SANDO_CHECK(poly.isValid());
  for (const auto& vertex : polygon.vertices) {
    SANDO_CHECK(!poly.contains(vertex, -1e-9));
  }
}

void expectCorridorExcludesObstacles(const TimeLayeredRoadCorridor2D& corridor,
                                     const std::vector<RoadReachabilitySet2D>& dynamic_sets) {
  SANDO_CHECK_EQ(corridor.numTimeLayers(), static_cast<int>(dynamic_sets.size()));
  for (int n = 0; n < corridor.numTimeLayers(); ++n) {
    for (int p = 0; p < corridor.numSpatialSegments(n); ++p) {
      const auto& raw = corridor.raw_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
      if (!raw.isValid()) {
        continue;
      }
      for (const auto& obs : dynamic_sets[static_cast<size_t>(n)].obstacles) {
        expectPolygonVerticesExcluded(raw, obs.polygon);
      }
    }
  }
}

bool hasObstacleId(const RoadReachabilitySet2D& layer, int id) {
  for (const auto& obs : layer.obstacles) {
    if (obs.id == id) {
      return true;
    }
  }
  return false;
}

}  // namespace

// 1. 核心交互场景：双车道直道旁车 2 模式（保持左车道 0.75 / 切入右车道 0.25）。
//    鲁棒并集合并两模式使右车道直行拓扑被切入模式阻断；模式分解按概率降序给出 2 条条件走廊，
//    高概率模式保持可行，低概率切入模式仍受硬安全约束阻断（绝不因概率低而放宽）。
SANDO_TEST(prediction_corridor, robust_union_vs_mode_wise_on_highway_cut_in_scenario) {
  const std::vector<Eigen::Vector2d> ref_waypoints{
      V2(-10.0, 0.0), V2(0.0, 0.0), V2(10.0, 0.0), V2(20.0, 0.0),
      V2(30.0, 0.0),  V2(40.0, 0.0), V2(50.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);

  // 自车右车道直行拓扑分支（车道中心 y = -1.75 m），只覆盖切入发生的空间区间。
  const std::vector<Eigen::Vector2d> branch_waypoints{
      V2(28.0, -1.75), V2(32.0, -1.75), V2(36.0, -1.75), V2(40.0, -1.75), V2(42.0, -1.75)};
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {1.0, 2.0, 3.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  const RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  const ConvexPolygon2D ego = smallEgo();

  const PredictedMode2D mode_stay = makeMode(
      0, "stay_left_lane", 0.75,
      straightWaypoints(20.0, 1.75, 10.0, {0.0, 1.0, 2.0, 3.0}));
  const PredictedMode2D mode_cut = makeMode(
      1, "cut_in_right_lane", 0.25,
      {makeWaypoint(0.0, V2(20.0, 1.75)), makeWaypoint(1.0, V2(30.0, -1.75)),
       makeWaypoint(2.0, V2(40.0, -1.75)), makeWaypoint(3.0, V2(50.0, -1.75))});
  const ActorPrediction2D actor = makeActor(7, V2(20.0, 1.75), V2(10.0, 0.0),
                                            {mode_stay, mode_cut});

  ActorPredictionSet prediction_set;
  prediction_set.t_ref_sec = 0.0;
  prediction_set.actors = {actor};
  SANDO_CHECK(prediction_set.isValid());

  // --- 鲁棒并集走廊：合并全部两个可信模式 ---
  TimeLayeredRoadCorridor2D robust_corridor;
  std::vector<RoadReachabilitySet2D> robust_dynamic_sets;
  std::vector<ActorLayerDecision> robust_decisions;
  const StatusCode robust_status = PredictionCorridorBuilder{}.buildRobustUnionCorridor(
      ref, branch, {}, prediction_set, ego, grid, pred_cfg, corr_cfg, robust_corridor,
      robust_dynamic_sets, robust_decisions);
  SANDO_CHECK_STATUS(robust_status, StatusCode::kEmptyCorridor);
  SANDO_CHECK_EQ(robust_dynamic_sets.size(), static_cast<size_t>(3));
  for (const auto& layer : robust_dynamic_sets) {
    SANDO_CHECK(hasObstacleId(layer, 7 * 1000 + 0));
    SANDO_CHECK(hasObstacleId(layer, 7 * 1000 + 1));
    SANDO_CHECK_EQ(layer.obstacles.size(), static_cast<size_t>(2));
  }
  // 切入时间层 [1,2]：Mode 1 占据自车右车道整段路径，raw_layers 全部严格排除切入管。
  bool layer1_all_empty = true;
  for (int p = 0; p < robust_corridor.numSpatialSegments(1); ++p) {
    if (robust_corridor.raw_layers[1][static_cast<size_t>(p)].isValid()) {
      layer1_all_empty = false;
    }
  }
  SANDO_CHECK(layer1_all_empty);
  for (const auto& decision : robust_decisions) {
    if (decision.layer_index == 1) {
      SANDO_CHECK(!decision.used_fallback);
      SANDO_CHECK_EQ(decision.active_mode_ids.size(), static_cast<size_t>(2));
    }
  }

  // --- 模式分解走廊：按概率降序输出 2 条条件走廊 ---
  std::vector<ModeConditionedCorridor2D> mode_corridors;
  std::vector<ActorLayerDecision> mode_decisions;
  const StatusCode mode_status = PredictionCorridorBuilder{}.buildModeWiseCorridors(
      ref, branch, {}, prediction_set, 7, ego, grid, pred_cfg, corr_cfg, mode_corridors,
      mode_decisions);
  SANDO_CHECK_STATUS(mode_status, StatusCode::kOk);
  SANDO_CHECK_EQ(mode_corridors.size(), static_cast<size_t>(2));
  SANDO_CHECK_EQ(mode_corridors[0].mode_id, 0);
  SANDO_CHECK_EQ(mode_corridors[1].mode_id, 1);
  SANDO_CHECK_NEAR(mode_corridors[0].raw_probability, 0.75, 1e-12);
  SANDO_CHECK_NEAR(mode_corridors[1].raw_probability, 0.25, 1e-12);
  SANDO_CHECK(!mode_corridors[0].used_fallback);
  SANDO_CHECK(!mode_corridors[1].used_fallback);

  // Mode 0 条件走廊：仅左车道保持模式，右车道直行完全可行。
  SANDO_CHECK_STATUS(mode_corridors[0].status, StatusCode::kOk);
  SANDO_CHECK_EQ(mode_corridors[0].dynamic_sets.size(), static_cast<size_t>(3));
  for (const auto& layer : mode_corridors[0].dynamic_sets) {
    SANDO_CHECK(hasObstacleId(layer, 7 * 1000 + 0));
    SANDO_CHECK(!hasObstacleId(layer, 7 * 1000 + 1));
  }
  SANDO_CHECK_EQ(mode_corridors[0].corridor.numTimeLayers(), 3);
  for (int n = 0; n < 3; ++n) {
    SANDO_CHECK_EQ(mode_corridors[0].corridor.numSpatialSegments(n), 4);
    for (int p = 0; p < 4; ++p) {
      SANDO_CHECK(mode_corridors[0].corridor.raw_layers[n][static_cast<size_t>(p)].isValid());
      SANDO_CHECK(mode_corridors[0].corridor.ego_ref_layers[n][static_cast<size_t>(p)].isValid());
    }
  }

  // Mode 1 条件走廊：低概率切入模式仍为硬阻挡，切入时间层无可行多面体。
  SANDO_CHECK_STATUS(mode_corridors[1].status, StatusCode::kEmptyCorridor);
  SANDO_CHECK_EQ(mode_corridors[1].dynamic_sets.size(), static_cast<size_t>(3));
  for (const auto& layer : mode_corridors[1].dynamic_sets) {
    SANDO_CHECK(!hasObstacleId(layer, 7 * 1000 + 0));
    SANDO_CHECK(hasObstacleId(layer, 7 * 1000 + 1));
  }
  for (int p = 0; p < mode_corridors[1].corridor.numSpatialSegments(1); ++p) {
    SANDO_CHECK(!mode_corridors[1].corridor.raw_layers[1][static_cast<size_t>(p)].isValid());
  }
  // 鲁棒并集走廊在切入层同样严格不可行，证明低概率模式未被忽略。
  SANDO_CHECK_STATUS(mode_corridors[1].status, robust_status);
}

// 2. 主导交互障碍物遮挡/低置信度时，模式分解退化为 1 条动力学兜底走廊，
//    且走廊严格排除动力学可达多边形。
SANDO_TEST(prediction_corridor, mode_wise_falls_back_to_single_kinematic_corridor_on_prediction_failure) {
  const std::vector<Eigen::Vector2d> ref_waypoints{
      V2(-10.0, 0.0), V2(0.0, 0.0), V2(10.0, 0.0), V2(20.0, 0.0),
      V2(30.0, 0.0),  V2(40.0, 0.0), V2(50.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);
  std::vector<Eigen::Vector2d> branch_waypoints;
  for (int x = -10; x <= 50; x += 10) {
    branch_waypoints.push_back(V2(static_cast<double>(x), -1.75));
  }
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {1.0, 2.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  const RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  const ConvexPolygon2D ego = smallEgo();

  // 遮挡主导障碍物：应触发 kOccludedOrTrackLost 自动退化。
  ActorPrediction2D occluded_actor =
      makeActor(3, V2(20.0, 1.75), V2(5.0, 0.0),
                {makeMode(0, "left_lane", 1.0, straightWaypoints(20.0, 1.75, 5.0, {0.0, 1.0, 2.0}))});
  occluded_actor.is_occluded = true;
  occluded_actor.fallback_v_lon_max_mps = 5.0;
  occluded_actor.fallback_v_lat_max_mps = 0.5;
  occluded_actor.fallback_a_lon_max_mps2 = 2.0;
  occluded_actor.fallback_a_lat_max_mps2 = 0.5;
  SANDO_CHECK(occluded_actor.isValid());

  ActorPredictionSet prediction_set;
  prediction_set.t_ref_sec = 0.0;
  prediction_set.actors = {occluded_actor};
  SANDO_CHECK(prediction_set.isValid());

  std::vector<ModeConditionedCorridor2D> mode_corridors;
  std::vector<ActorLayerDecision> decisions;
  const StatusCode st = PredictionCorridorBuilder{}.buildModeWiseCorridors(
      ref, branch, {}, prediction_set, 3, ego, grid, pred_cfg, corr_cfg, mode_corridors,
      decisions);
  SANDO_CHECK_STATUS(st, StatusCode::kOk);
  SANDO_CHECK_EQ(mode_corridors.size(), static_cast<size_t>(1));
  const ModeConditionedCorridor2D& fb = mode_corridors[0];
  SANDO_CHECK(fb.used_fallback);
  SANDO_CHECK_EQ(fb.mode_label, std::string("kinematic_fallback"));
  SANDO_CHECK_EQ(fb.mode_id, -1);
  SANDO_CHECK_NEAR(fb.raw_probability, 1.0, 1e-12);
  SANDO_CHECK(fb.fallback_reason != FallbackReason::kNone);
  SANDO_CHECK(fb.fallback_reason == FallbackReason::kOccludedOrTrackLost);
  SANDO_CHECK_STATUS(fb.status, StatusCode::kOk);
  SANDO_CHECK_EQ(fb.dynamic_sets.size(), static_cast<size_t>(2));

  // 每个时间层的动态可达集应精确等于遮挡模式下的双向动力学可达多边形。
  for (int n = 0; n < 2; ++n) {
    const ConvexPolygon2D expected = PredictionReachabilityEngine::computeKinematicFallbackPolygon(
        occluded_actor, grid.layerStartSec(n), grid.layerEndSec(n), true);
    SANDO_CHECK(expected.isValid());
    SANDO_CHECK_EQ(fb.dynamic_sets[static_cast<size_t>(n)].obstacles.size(),
                   static_cast<size_t>(1));
    const auto& obstacle = fb.dynamic_sets[static_cast<size_t>(n)].obstacles[0];
    SANDO_CHECK_EQ(obstacle.id, 3 * 1000);
    SANDO_CHECK_EQ(obstacle.polygon.vertices.size(), expected.vertices.size());
    for (size_t k = 0; k < expected.vertices.size(); ++k) {
      SANDO_CHECK_NEAR((obstacle.polygon.vertices[k] - expected.vertices[k]).norm(), 0.0, 1e-12);
    }
  }
  // 兜底走廊严格排除动力学可达多边形（任何有效 raw 多面体均不包含其顶点）。
  expectCorridorExcludesObstacles(fb.corridor, fb.dynamic_sets);

  // 低置信度同样触发退化兜底（kLowConfidence）。
  ActorPrediction2D low_conf_actor =
      makeActor(4, V2(20.0, 1.75), V2(5.0, 0.0),
                {makeMode(0, "left_lane", 1.0, straightWaypoints(20.0, 1.75, 5.0, {0.0, 1.0, 2.0}))});
  low_conf_actor.confidence = 0.1;
  SANDO_CHECK(low_conf_actor.isValid());
  ActorPredictionSet low_conf_set;
  low_conf_set.t_ref_sec = 0.0;
  low_conf_set.actors = {low_conf_actor};
  std::vector<ModeConditionedCorridor2D> low_conf_corridors;
  std::vector<ActorLayerDecision> low_conf_decisions;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildModeWiseCorridors(
                         ref, branch, {}, low_conf_set, 4, ego, grid, pred_cfg, corr_cfg,
                         low_conf_corridors, low_conf_decisions),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(low_conf_corridors.size(), static_cast<size_t>(1));
  SANDO_CHECK(low_conf_corridors[0].used_fallback);
  SANDO_CHECK_EQ(low_conf_corridors[0].mode_label, std::string("kinematic_fallback"));
  SANDO_CHECK(low_conf_corridors[0].fallback_reason == FallbackReason::kLowConfidence);
}

// 3. 端到端 Phase 3 + Phase 4 闭环：49 t 牵引半挂 15 m/s 沿右车道行驶，
//    鲁棒并集走廊 + 动态可达集 + TruckSafetyValidator 校验 RK4 轨迹；旁车切入时精准拦截。
SANDO_TEST(prediction_corridor, robust_union_corridor_integrates_with_49t_truck_validator_closed_loop) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();

  std::vector<Eigen::Vector2d> ref_waypoints;
  for (int x = -20; x <= 50; x += 10) {
    ref_waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);
  std::vector<Eigen::Vector2d> branch_waypoints;
  for (int x = -20; x <= 50; x += 10) {
    branch_waypoints.push_back(V2(static_cast<double>(x), -1.75));
  }
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {0.5, 1.0, 1.5, 2.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  // 半挂车全长 13 m，需保证单个空间段的局部纵向前后窗足以覆盖整车包络。
  corr_cfg.local_lon_margin_m = 12.0;
  const ConvexPolygon2D ego = smallEgo();

  // 49 t 牵引半挂 RK4 直行轨迹：15 m/s，t = 0..2.0 s，右车道中心 y = -1.75 m。
  TruckState2D initial;
  initial.x = 0.0;
  initial.y = -1.75;
  initial.psi = 0.0;
  initial.v = 15.0;
  initial.delta = 0.0;
  initial.psi_t = 0.0;
  const std::vector<TruckControl2D> controls(40, TruckControl2D{0.0, 0.0});
  TruckTrajectory2D traj;
  SANDO_CHECK_STATUS(
      TruckKinematicModel::rollout(initial, controls, 0.05, 0.0, params, traj), StatusCode::kOk);
  SANDO_CHECK(traj.isValid());
  SANDO_CHECK_NEAR(traj.totalDurationSec(), 2.0, 1e-12);

  const std::vector<double> times{0.0, 0.5, 1.0, 1.5, 2.0};

  // --- 安全场景：左车道旁车双模式均保持左车道，不侵占右车道 ---
  const PredictedMode2D safe_mode0 = makeMode(
      0, "keep_left", 0.6,
      straightWaypoints(0.0, 1.75, 15.0, times));
  const PredictedMode2D safe_mode1 = makeMode(
      1, "keep_left_slight", 0.4,
      straightWaypoints(0.0, 1.9, 15.0, times));
  ActorPrediction2D safe_actor =
      makeActor(2, V2(0.0, 1.75), V2(15.0, 0.0), {safe_mode0, safe_mode1});
  ActorPredictionSet safe_set;
  safe_set.t_ref_sec = 0.0;
  safe_set.actors = {safe_actor};
  SANDO_CHECK(safe_set.isValid());

  TimeLayeredRoadCorridor2D safe_corridor;
  std::vector<RoadReachabilitySet2D> safe_dynamic_sets;
  std::vector<ActorLayerDecision> safe_decisions;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildRobustUnionCorridor(
                         ref, branch, {}, safe_set, ego, grid, pred_cfg, corr_cfg, safe_corridor,
                         safe_dynamic_sets, safe_decisions),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(safe_dynamic_sets.size(), static_cast<size_t>(4));
  for (const auto& layer : safe_dynamic_sets) {
    SANDO_CHECK_EQ(layer.obstacles.size(), static_cast<size_t>(2));
  }

  const TruckValidationReport safe_report = TruckSafetyValidator{}.validateAgainstRoadCorridor(
      traj, params, limits, safe_corridor, ref, {}, safe_dynamic_sets, true);
  SANDO_CHECK_STATUS(safe_report.status, StatusCode::kOk);
  SANDO_CHECK(safe_report.max_tractor_corridor_violation_m <= 1e-6);
  SANDO_CHECK(safe_report.max_trailer_corridor_violation_m <= 1e-6);
  SANDO_CHECK(!safe_report.tractor_curb_collision);
  SANDO_CHECK(!safe_report.trailer_curb_collision);
  SANDO_CHECK(!safe_report.tractor_obstacle_collision);
  SANDO_CHECK(!safe_report.trailer_obstacle_collision);
  SANDO_CHECK(safe_report.max_kinematic_residual <= 1e-6);

  // --- 切入场景：旁车切入右车道并占据半挂车路径 ---
  const PredictedMode2D cut_in_mode = makeMode(
      0, "cut_in_right_lane", 1.0,
      {makeWaypoint(0.0, V2(0.0, 1.75)), makeWaypoint(0.5, V2(7.5, -1.75)),
       makeWaypoint(1.0, V2(15.0, -1.75)), makeWaypoint(1.5, V2(22.5, -1.75)),
       makeWaypoint(2.0, V2(30.0, -1.75))});
  ActorPrediction2D cut_actor =
      makeActor(2, V2(0.0, 1.75), V2(15.0, 0.0), {cut_in_mode});
  ActorPredictionSet cut_set;
  cut_set.t_ref_sec = 0.0;
  cut_set.actors = {cut_actor};
  SANDO_CHECK(cut_set.isValid());

  TimeLayeredRoadCorridor2D cut_corridor;
  std::vector<RoadReachabilitySet2D> cut_dynamic_sets;
  std::vector<ActorLayerDecision> cut_decisions;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildRobustUnionCorridor(
                         ref, branch, {}, cut_set, ego, grid, pred_cfg, corr_cfg, cut_corridor,
                         cut_dynamic_sets, cut_decisions),
                     StatusCode::kOk);

  const TruckValidationReport cut_report = TruckSafetyValidator{}.validateAgainstRoadCorridor(
      traj, params, limits, cut_corridor, ref, {}, cut_dynamic_sets, true);
  SANDO_CHECK_STATUS(cut_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(cut_report.tractor_obstacle_collision || cut_report.trailer_obstacle_collision);
}

// 4. 确定性：打乱 actors 与 modes 输入顺序后，鲁棒并集走廊 raw_layers 矩阵逐元素完全一致（tol = 0），
//    模式分解输出模式顺序与条件走廊矩阵也完全一致。
SANDO_TEST(prediction_corridor, deterministic_corridor_under_shuffled_actors_and_modes) {
  std::vector<Eigen::Vector2d> ref_waypoints;
  for (int x = -10; x <= 50; x += 10) {
    ref_waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);
  std::vector<Eigen::Vector2d> branch_waypoints;
  for (int x = -10; x <= 50; x += 10) {
    branch_waypoints.push_back(V2(static_cast<double>(x), -1.75));
  }
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {1.0, 2.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  const RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  const ConvexPolygon2D ego = smallEgo();
  const std::vector<double> times{0.0, 1.0, 2.0};

  const PredictedMode2D focus_mode_a =
      makeMode(1, "focus_fast", 0.8, straightWaypoints(5.0, 1.75, 10.0, times));
  const PredictedMode2D focus_mode_b =
      makeMode(2, "focus_slow", 0.2, straightWaypoints(5.0, 1.9, 9.0, times));
  const PredictedMode2D bg_mode_a =
      makeMode(4, "bg_high", 0.7, straightWaypoints(20.0, 2.2, 10.0, times));
  const PredictedMode2D bg_mode_b =
      makeMode(3, "bg_low", 0.3, straightWaypoints(20.0, 2.35, 9.5, times));

  ActorPrediction2D focus_actor =
      makeActor(5, V2(5.0, 1.75), V2(10.0, 0.0), {focus_mode_a, focus_mode_b});
  ActorPrediction2D bg_actor =
      makeActor(2, V2(20.0, 2.2), V2(10.0, 0.0), {bg_mode_a, bg_mode_b});

  ActorPredictionSet original_set;
  original_set.t_ref_sec = 0.0;
  original_set.actors = {focus_actor, bg_actor};
  SANDO_CHECK(original_set.isValid());

  ActorPrediction2D focus_shuffled = focus_actor;
  focus_shuffled.modes = {focus_mode_b, focus_mode_a};
  ActorPrediction2D bg_shuffled = bg_actor;
  bg_shuffled.modes = {bg_mode_b, bg_mode_a};
  ActorPredictionSet shuffled_set;
  shuffled_set.t_ref_sec = 0.0;
  shuffled_set.actors = {bg_shuffled, focus_shuffled};
  SANDO_CHECK(shuffled_set.isValid());

  TimeLayeredRoadCorridor2D corr_a;
  std::vector<RoadReachabilitySet2D> dyn_a;
  std::vector<ActorLayerDecision> dec_a;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildRobustUnionCorridor(
                         ref, branch, {}, original_set, ego, grid, pred_cfg, corr_cfg, corr_a,
                         dyn_a, dec_a),
                     StatusCode::kOk);
  TimeLayeredRoadCorridor2D corr_b;
  std::vector<RoadReachabilitySet2D> dyn_b;
  std::vector<ActorLayerDecision> dec_b;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildRobustUnionCorridor(
                         ref, branch, {}, shuffled_set, ego, grid, pred_cfg, corr_cfg, corr_b,
                         dyn_b, dec_b),
                     StatusCode::kOk);

  SANDO_CHECK_EQ(corr_a.numTimeLayers(), corr_b.numTimeLayers());
  for (int n = 0; n < corr_a.numTimeLayers(); ++n) {
    SANDO_CHECK_EQ(corr_a.numSpatialSegments(n), corr_b.numSpatialSegments(n));
    for (int p = 0; p < corr_a.numSpatialSegments(n); ++p) {
      const auto& poly_a = corr_a.raw_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
      const auto& poly_b = corr_b.raw_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
      SANDO_CHECK_EQ(poly_a.isValid(), poly_b.isValid());
      SANDO_CHECK_MATRIX_NEAR(poly_a.A, poly_b.A, 0.0);
      SANDO_CHECK_MATRIX_NEAR(poly_a.b, poly_b.b, 0.0);
      SANDO_CHECK_NEAR((poly_a.interior_seed - poly_b.interior_seed).norm(), 0.0, 0.0);
      const auto& ego_a = corr_a.ego_ref_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
      const auto& ego_b = corr_b.ego_ref_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
      SANDO_CHECK_EQ(ego_a.isValid(), ego_b.isValid());
      SANDO_CHECK_MATRIX_NEAR(ego_a.A, ego_b.A, 0.0);
      SANDO_CHECK_MATRIX_NEAR(ego_a.b, ego_b.b, 0.0);
    }
  }

  std::vector<ModeConditionedCorridor2D> modes_a;
  std::vector<ActorLayerDecision> mdec_a;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildModeWiseCorridors(
                         ref, branch, {}, original_set, 5, ego, grid, pred_cfg, corr_cfg, modes_a,
                         mdec_a),
                     StatusCode::kOk);
  std::vector<ModeConditionedCorridor2D> modes_b;
  std::vector<ActorLayerDecision> mdec_b;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildModeWiseCorridors(
                         ref, branch, {}, shuffled_set, 5, ego, grid, pred_cfg, corr_cfg, modes_b,
                         mdec_b),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(modes_a.size(), static_cast<size_t>(2));
  SANDO_CHECK_EQ(modes_b.size(), modes_a.size());
  SANDO_CHECK_EQ(modes_a[0].mode_id, 1);
  SANDO_CHECK_EQ(modes_a[1].mode_id, 2);
  for (size_t i = 0; i < modes_a.size(); ++i) {
    SANDO_CHECK_EQ(modes_a[i].mode_id, modes_b[i].mode_id);
    SANDO_CHECK_EQ(modes_a[i].mode_label, modes_b[i].mode_label);
    SANDO_CHECK_NEAR(modes_a[i].raw_probability, modes_b[i].raw_probability, 0.0);
    SANDO_CHECK_STATUS(modes_a[i].status, modes_b[i].status);
    SANDO_CHECK_EQ(modes_a[i].corridor.numTimeLayers(),
                   modes_b[i].corridor.numTimeLayers());
    for (int n = 0; n < modes_a[i].corridor.numTimeLayers(); ++n) {
      SANDO_CHECK_EQ(modes_a[i].corridor.numSpatialSegments(n),
                     modes_b[i].corridor.numSpatialSegments(n));
      for (int p = 0; p < modes_a[i].corridor.numSpatialSegments(n); ++p) {
        const auto& pa =
            modes_a[i].corridor.raw_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
        const auto& pb =
            modes_b[i].corridor.raw_layers[static_cast<size_t>(n)][static_cast<size_t>(p)];
        SANDO_CHECK_EQ(pa.isValid(), pb.isValid());
        SANDO_CHECK_MATRIX_NEAR(pa.A, pb.A, 0.0);
        SANDO_CHECK_MATRIX_NEAR(pa.b, pb.b, 0.0);
      }
    }
  }
}

// 5. 模式分解仅条件化 focus 障碍物；背景障碍物的全部 2 个模式在每个条件走廊中保持鲁棒并集硬排除。
SANDO_TEST(prediction_corridor, mode_wise_keeps_non_focus_actors_in_robust_union) {
  std::vector<Eigen::Vector2d> ref_waypoints;
  for (int x = -10; x <= 50; x += 10) {
    ref_waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);
  std::vector<Eigen::Vector2d> branch_waypoints;
  for (int x = -10; x <= 50; x += 10) {
    branch_waypoints.push_back(V2(static_cast<double>(x), -1.75));
  }
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {1.0, 2.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  const RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  const ConvexPolygon2D ego = smallEgo();
  const std::vector<double> times{0.0, 1.0, 2.0};

  const PredictedMode2D focus_mode0 =
      makeMode(0, "focus_keep", 0.7, straightWaypoints(0.0, 1.75, 10.0, times));
  const PredictedMode2D focus_mode1 =
      makeMode(1, "focus_inward", 0.3, straightWaypoints(0.0, 1.55, 10.0, times));
  const PredictedMode2D bg_mode0 =
      makeMode(0, "bg_keep", 0.6, straightWaypoints(15.0, 1.75, 10.0, times));
  const PredictedMode2D bg_mode1 =
      makeMode(1, "bg_shift", 0.4, straightWaypoints(15.0, 1.85, 10.0, times));

  ActorPrediction2D focus_actor =
      makeActor(10, V2(0.0, 1.75), V2(10.0, 0.0), {focus_mode0, focus_mode1});
  ActorPrediction2D bg_actor =
      makeActor(20, V2(15.0, 1.75), V2(10.0, 0.0), {bg_mode0, bg_mode1});

  ActorPredictionSet prediction_set;
  prediction_set.t_ref_sec = 0.0;
  prediction_set.actors = {focus_actor, bg_actor};
  SANDO_CHECK(prediction_set.isValid());

  std::vector<ModeConditionedCorridor2D> mode_corridors;
  std::vector<ActorLayerDecision> decisions;
  SANDO_CHECK_STATUS(PredictionCorridorBuilder{}.buildModeWiseCorridors(
                         ref, branch, {}, prediction_set, 10, ego, grid, pred_cfg, corr_cfg,
                         mode_corridors, decisions),
                     StatusCode::kOk);
  SANDO_CHECK_EQ(mode_corridors.size(), static_cast<size_t>(2));
  SANDO_CHECK_EQ(mode_corridors[0].mode_id, 0);
  SANDO_CHECK_EQ(mode_corridors[1].mode_id, 1);

  for (size_t i = 0; i < mode_corridors.size(); ++i) {
    const ModeConditionedCorridor2D& mc = mode_corridors[i];
    SANDO_CHECK_STATUS(mc.status, StatusCode::kOk);
    SANDO_CHECK_EQ(mc.dynamic_sets.size(), static_cast<size_t>(2));
    for (int n = 0; n < 2; ++n) {
      const auto& layer = mc.dynamic_sets[static_cast<size_t>(n)];
      // focus 仅保留当前条件模式，背景车 2 个模式必须全部保留。
      SANDO_CHECK(hasObstacleId(layer, 10 * 1000 + mc.mode_id));
      SANDO_CHECK(!hasObstacleId(layer, 10 * 1000 + (1 - mc.mode_id)));
      SANDO_CHECK(hasObstacleId(layer, 20 * 1000 + 0));
      SANDO_CHECK(hasObstacleId(layer, 20 * 1000 + 1));
      SANDO_CHECK_EQ(layer.obstacles.size(), static_cast<size_t>(3));
    }
    // 每个条件走廊均严格排除背景车全部 2 个模式的占据多边形。
    expectCorridorExcludesObstacles(mc.corridor, mc.dynamic_sets);
  }
}

// 6. 非法输入/配置：不存在的 focus_actor_track_id、时间参考不对齐、非法 pred_cfg/corr_cfg。
SANDO_TEST(prediction_corridor, invalid_focus_actor_and_configs_rejected) {
  std::vector<Eigen::Vector2d> ref_waypoints;
  for (int x = -10; x <= 30; x += 10) {
    ref_waypoints.push_back(V2(static_cast<double>(x), 0.0));
  }
  const ReferenceLine2D ref = makeRef(ref_waypoints, 3.5, 3.5);
  std::vector<Eigen::Vector2d> branch_waypoints;
  for (int x = -10; x <= 30; x += 10) {
    branch_waypoints.push_back(V2(static_cast<double>(x), -1.75));
  }
  const RoadTopologyBranch branch = makeBranch(branch_waypoints, "ego_right_lane");
  const TimeLayerGrid grid = makeGrid(0.0, 0.0, {1.0, 2.0});
  const PredictionReachabilityConfig pred_cfg = basePredConfig();
  const RoadCorridorBuildConfig2D corr_cfg = baseCorridorConfig();
  const ConvexPolygon2D ego = smallEgo();

  const ActorPrediction2D actor =
      makeActor(1, V2(0.0, 1.75), V2(10.0, 0.0),
                {makeMode(0, "keep_left", 1.0, straightWaypoints(0.0, 1.75, 10.0, {0.0, 1.0, 2.0}))});
  ActorPredictionSet prediction_set;
  prediction_set.t_ref_sec = 0.0;
  prediction_set.actors = {actor};

  const PredictionCorridorBuilder builder;

  // 不存在的 focus_actor_track_id。
  {
    std::vector<ModeConditionedCorridor2D> corridors;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(builder.buildModeWiseCorridors(ref, branch, {}, prediction_set, 999, ego,
                                                      grid, pred_cfg, corr_cfg, corridors, decisions),
                       StatusCode::kInvalidInput);
  }

  // 预测参考时刻与 TimeLayerGrid 不对齐。
  {
    ActorPredictionSet misaligned = prediction_set;
    misaligned.t_ref_sec = 0.25;
    TimeLayeredRoadCorridor2D corridor;
    std::vector<RoadReachabilitySet2D> dynamic_sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(builder.buildRobustUnionCorridor(ref, branch, {}, misaligned, ego, grid,
                                                        pred_cfg, corr_cfg, corridor,
                                                        dynamic_sets, decisions),
                       StatusCode::kInvalidInput);
    std::vector<ModeConditionedCorridor2D> corridors;
    SANDO_CHECK_STATUS(builder.buildModeWiseCorridors(ref, branch, {}, misaligned, 1, ego, grid,
                                                      pred_cfg, corr_cfg, corridors, decisions),
                       StatusCode::kInvalidInput);
  }

  // 非法 PredictionReachabilityConfig（置信度阈值 > 1）。
  {
    PredictionReachabilityConfig bad_pred_cfg = pred_cfg;
    bad_pred_cfg.min_prediction_confidence = 1.5;
    SANDO_CHECK(!bad_pred_cfg.isValid());
    TimeLayeredRoadCorridor2D corridor;
    std::vector<RoadReachabilitySet2D> dynamic_sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(builder.buildRobustUnionCorridor(ref, branch, {}, prediction_set, ego, grid,
                                                        bad_pred_cfg, corr_cfg, corridor,
                                                        dynamic_sets, decisions),
                       StatusCode::kInvalidConfig);
    std::vector<ModeConditionedCorridor2D> corridors;
    SANDO_CHECK_STATUS(builder.buildModeWiseCorridors(ref, branch, {}, prediction_set, 1, ego,
                                                      grid, bad_pred_cfg, corr_cfg, corridors,
                                                      decisions),
                       StatusCode::kInvalidConfig);
  }

  // 非法 RoadCorridorBuildConfig2D（局部横向 margin 为负）。
  {
    RoadCorridorBuildConfig2D bad_corr_cfg = corr_cfg;
    bad_corr_cfg.local_lat_margin_m = -1.0;
    SANDO_CHECK(!bad_corr_cfg.isValid());
    TimeLayeredRoadCorridor2D corridor;
    std::vector<RoadReachabilitySet2D> dynamic_sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(builder.buildRobustUnionCorridor(ref, branch, {}, prediction_set, ego, grid,
                                                        pred_cfg, bad_corr_cfg, corridor,
                                                        dynamic_sets, decisions),
                       StatusCode::kInvalidConfig);
    std::vector<ModeConditionedCorridor2D> corridors;
    SANDO_CHECK_STATUS(builder.buildModeWiseCorridors(ref, branch, {}, prediction_set, 1, ego,
                                                      grid, pred_cfg, bad_corr_cfg, corridors,
                                                      decisions),
                       StatusCode::kInvalidConfig);
  }
}

SANDO_TEST_MAIN()
