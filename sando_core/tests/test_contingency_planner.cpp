#include <Eigen/Core>

#include <cmath>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/contingency_types.hpp"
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
using sando_core::CandidateEvaluation;
using sando_core::ContingencyCandidateSpec;
using sando_core::ContingencyPlanRequest;
using sando_core::ContingencyPlanResult;
using sando_core::ContingencyPlanner;
using sando_core::ContingencyPlannerConfig;
using sando_core::ContingencyStrategy;
using sando_core::ConvexPolygon2D;
using sando_core::KinematicTruckReferenceBackend;
using sando_core::ModeConditionedCorridor2D;
using sando_core::PredictedMode2D;
using sando_core::PredictedWaypoint2D;
using sando_core::PredictionCorridorBuilder;
using sando_core::PredictionErrorBudget2D;
using sando_core::PredictionReachabilityConfig;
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
                              int branch_id,
                              const std::string& label) {
  RoadTopologyBranch branch;
  branch.branch_id = branch_id;
  branch.label = label;
  branch.waypoints = waypoints;
  return branch;
}

TimeLayerGrid makeGrid(const std::vector<double>& layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = layer_end_sec;
  SANDO_CHECK(grid.isValid());
  return grid;
}

TruckState2D straightState(double speed_mps) {
  TruckState2D s;
  s.x = 0.0;
  s.y = 0.0;
  s.psi = 0.0;
  s.v = speed_mps;
  s.delta = 0.0;
  s.psi_t = 0.0;
  return s;
}

StaticRoadObstacle2D makeStaticBox(int id, double cx, double cy, double half_length_m,
                                   double half_width_m) {
  StaticRoadObstacle2D obs;
  obs.id = id;
  obs.polygon = ConvexPolygon2D::fromOrientedBox(V2(cx, cy), 0.0, half_length_m, half_width_m);
  SANDO_CHECK(obs.isValid());
  return obs;
}

PredictedWaypoint2D makeWaypoint(double t_sec, double x, double y) {
  PredictedWaypoint2D wp;
  wp.t_sec = t_sec;
  wp.pos = V2(x, y);
  wp.heading_rad = 0.0;
  wp.cov_2x2 = Eigen::Matrix2d::Zero();
  wp.explicit_error_lon_m = 0.0;
  wp.explicit_error_lat_m = 0.0;
  return wp;
}

PredictedMode2D makeMode(int mode_id, const std::string& label, double probability,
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

ActorPrediction2D makeActor(int track_id, double x0, double y0, double vx,
                            const std::vector<PredictedMode2D>& modes,
                            double state_stamp_sec = 0.0) {
  ActorPrediction2D actor;
  actor.track_id = track_id;
  actor.actor_class = ActorClass::kVehicle;
  actor.state_stamp_sec = state_stamp_sec;
  actor.prediction_stamp_sec = 0.0;
  actor.center_m = V2(x0, y0);
  actor.heading_rad = 0.0;
  actor.vel_mps = V2(vx, 0.0);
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

std::vector<PredictedWaypoint2D> straightWaypoints(double x0, double y, double vx,
                                                   const std::vector<double>& times) {
  std::vector<PredictedWaypoint2D> wps;
  wps.reserve(times.size());
  for (double t : times) {
    wps.push_back(makeWaypoint(t, x0 + vx * t, y));
  }
  return wps;
}

ContingencyPlannerConfig basePlannerConfig(double cruise_speed_mps) {
  ContingencyPlannerConfig cfg;
  cfg.dt_sec = 0.1;
  cfg.cruise_speed_mps = cruise_speed_mps;
  cfg.respect_brake_lag = true;
  cfg.mrm_decel_mps2 = 3.0;
  cfg.primary_branch_index = 0;
  cfg.focus_actor_track_id = -1;
  cfg.backend_timeout_ms = 20.0;
  cfg.check_kinematic_consistency = true;
  cfg.prediction_cfg.max_state_stale_sec = 0.5;
  cfg.prediction_cfg.max_prediction_stale_sec = 0.3;
  cfg.prediction_cfg.min_prediction_confidence = 0.3;
  cfg.prediction_cfg.min_track_age_sec = 0.2;
  cfg.prediction_cfg.min_mode_probability_for_hard_safety = 0.01;
  cfg.prediction_cfg.require_calibrated_covariance = true;
  cfg.prediction_cfg.max_cov_error_radius_m = 5.0;
  cfg.corridor_cfg.mode = sando_core::CorridorMode::kTimeLayeredDynamic;
  cfg.corridor_cfg.local_lon_margin_m = 15.0;
  cfg.corridor_cfg.local_lat_margin_m = 6.0;
  cfg.corridor_cfg.map_min_m = V2(-500.0, -500.0);
  cfg.corridor_cfg.map_max_m = V2(500.0, 500.0);
  cfg.corridor_cfg.safety_margin_m = 0.0;
  cfg.corridor_cfg.default_heading_tol_rad = 0.15;
  SANDO_CHECK(cfg.isValid());
  return cfg;
}

ContingencyPlanRequest baseRequest(double speed_mps,
                                   const ReferenceLine2D& ref_line,
                                   const std::vector<RoadTopologyBranch>& branches,
                                   const TimeLayerGrid& grid) {
  ContingencyPlanRequest req;
  req.initial_state = straightState(speed_mps);
  req.initial_control = TruckControl2D{};
  req.truck_params = TruckParameters::default49tSemiTrailer();
  req.dynamic_limits = TruckDynamicLimits::default49tHighwayUrban();
  req.ref_line = ref_line;
  req.branches = branches;
  req.time_grid = grid;
  return req;
}

const CandidateEvaluation* findEval(const ContingencyPlanResult& result,
                                    ContingencyStrategy strategy) {
  for (const auto& eval : result.evaluations) {
    if (eval.spec.strategy == strategy) {
      return &eval;
    }
  }
  return nullptr;
}

const CandidateEvaluation& selectedEval(const ContingencyPlanResult& result) {
  SANDO_CHECK(result.selected_candidate_index >= 0);
  SANDO_CHECK(result.selected_candidate_index < static_cast<int>(result.evaluations.size()));
  return result.evaluations[static_cast<size_t>(result.selected_candidate_index)];
}

void validateAgainstBranchCorridor(const TruckTrajectory2D& traj,
                                   const ContingencyPlanRequest& req,
                                   const ContingencyPlannerConfig& cfg,
                                   int branch_index) {
  TimeLayeredRoadCorridor2D corridor;
  std::vector<RoadReachabilitySet2D> dynamic_sets;
  std::vector<ActorLayerDecision> decisions;
  const StatusCode st = PredictionCorridorBuilder{}.buildRobustUnionCorridor(
      req.ref_line, req.branches[static_cast<size_t>(branch_index)], req.static_obstacles,
      req.prediction_set, req.truck_params.tractorLocalFootprint(), req.time_grid,
      cfg.prediction_cfg, cfg.corridor_cfg, corridor, dynamic_sets, decisions);
  SANDO_CHECK_STATUS(st, StatusCode::kOk);
  TruckSafetyValidator validator;
  const TruckValidationReport report = validator.validateAgainstRoadCorridor(
      traj, req.truck_params, req.dynamic_limits, corridor, req.ref_line, req.static_obstacles,
      dynamic_sets, cfg.check_kinematic_consistency, cfg.validator_tol);
  SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  SANDO_CHECK(!report.tractor_curb_collision);
  SANDO_CHECK(!report.trailer_curb_collision);
  SANDO_CHECK(!report.tractor_obstacle_collision);
  SANDO_CHECK(!report.trailer_obstacle_collision);
}

// 1. 畅通高速双车道：默认候选有限完整，kKeepCruise 以最低软代价胜出并通过独立安全门禁。
SANDO_TEST(contingency_planner, clear_highway_default_candidates_select_keep_cruise) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 6.0, 2.5);
  const std::vector<RoadTopologyBranch> branches{
      makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main"),
      makeBranch({V2(-30.0, 4.0), V2(140.0, 4.0)}, 1, "left")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();

  const std::vector<ContingencyCandidateSpec> candidates =
      ContingencyPlanner::buildDefaultCandidates(branches, 16.0, limits, 0);
  SANDO_CHECK_EQ(candidates.size(), static_cast<size_t>(5));
  bool has_keep = false, has_yield = false, has_stop = false, has_proceed = false, has_bypass = false;
  for (const auto& c : candidates) {
    SANDO_CHECK(c.isValid());
    has_keep = has_keep || c.strategy == ContingencyStrategy::kKeepCruise;
    has_yield = has_yield || c.strategy == ContingencyStrategy::kYieldDecelerate;
    has_stop = has_stop || c.strategy == ContingencyStrategy::kStopAndWait;
    has_proceed = has_proceed || c.strategy == ContingencyStrategy::kProceed;
    has_bypass = has_bypass || c.strategy == ContingencyStrategy::kLaneChangeBypass;
  }
  SANDO_CHECK(has_keep);
  SANDO_CHECK(has_yield);
  SANDO_CHECK(has_stop);
  SANDO_CHECK(has_proceed);
  SANDO_CHECK(has_bypass);

  ContingencyPlanRequest req = baseRequest(16.0, ref, branches, grid);
  ContingencyPlannerConfig cfg = basePlannerConfig(16.0);
  KinematicTruckReferenceBackend backend;

  const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
  SANDO_CHECK_STATUS(result.status, StatusCode::kOk);
  SANDO_CHECK(!result.used_mrm_fallback);
  SANDO_CHECK(result.mrm_fully_certified == false);
  SANDO_CHECK(result.selected_candidate_index >= 0);
  SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kKeepCruise);
  SANDO_CHECK_STATUS(result.selected_validation_report.status, StatusCode::kOk);
  SANDO_CHECK_EQ(result.evaluations.size(), candidates.size());
  for (const auto& eval : result.evaluations) {
    SANDO_CHECK(eval.hard_safe);
  }
  const auto& win = selectedEval(result);
  SANDO_CHECK(win.cost.preference_cost == 0.0);
  SANDO_CHECK_NEAR(win.cost.mode_risk_cost, 0.0, 1e-12);
  SANDO_CHECK_NEAR(win.cost.lane_cost, 0.0, 1e-12);
  for (const auto& eval : result.evaluations) {
    if (eval.spec.strategy != ContingencyStrategy::kKeepCruise) {
      SANDO_CHECK(eval.cost.total_cost >= win.cost.total_cost - 1e-12);
    }
  }

  validateAgainstBranchCorridor(result.selected_trajectory, req, cfg, 0);
}

// 2. 单车道前车多模态慢行/急刹：kKeepCruise/kProceed 被硬门禁拒绝，自动切换为减速或停车。
SANDO_TEST(contingency_planner, lead_vehicle_braking_switches_to_yield_or_stop) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 2.5, 2.5);
  const std::vector<RoadTopologyBranch> branches{
      makeBranch({V2(-30.0, 0.0), V2(60.0, 0.0)}, 0, "main")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});

  const std::vector<double> times{0.0, 1.0, 2.0, 3.0, 4.0};
  const PredictedMode2D slow_mode =
      makeMode(0, "slow_keep", 0.7, straightWaypoints(48.0, 0.0, 2.0, times));
  const PredictedMode2D brake_mode =
      makeMode(1, "hard_brake", 0.3,
               {makeWaypoint(0.0, 48.0, 0.0), makeWaypoint(1.0, 46.5, 0.0),
                makeWaypoint(2.0, 45.5, 0.0), makeWaypoint(3.0, 45.0, 0.0),
                makeWaypoint(4.0, 45.0, 0.0)});
  const ActorPrediction2D actor =
      makeActor(7, 48.0, 0.0, 2.0, {slow_mode, brake_mode});

  ContingencyPlanRequest req = baseRequest(12.0, ref, branches, grid);
  req.prediction_set.t_ref_sec = 0.0;
  req.prediction_set.actors = {actor};
  SANDO_CHECK(req.prediction_set.isValid());

  ContingencyPlannerConfig cfg = basePlannerConfig(12.0);
  KinematicTruckReferenceBackend backend;

  const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
  SANDO_CHECK_STATUS(result.status, StatusCode::kOk);
  SANDO_CHECK(!result.used_mrm_fallback);
  SANDO_CHECK(result.mrm_fully_certified == false);
  SANDO_CHECK(result.selected_candidate_index >= 0);
  SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kYieldDecelerate ||
              result.selected_strategy == ContingencyStrategy::kStopAndWait);

  const CandidateEvaluation* keep = findEval(result, ContingencyStrategy::kKeepCruise);
  const CandidateEvaluation* proceed = findEval(result, ContingencyStrategy::kProceed);
  SANDO_CHECK(keep != nullptr);
  SANDO_CHECK(proceed != nullptr);
  SANDO_CHECK(!keep->hard_safe);
  SANDO_CHECK(!proceed->hard_safe);
  SANDO_CHECK(keep->validation_report.status != StatusCode::kOk);

  const auto& win = selectedEval(result);
  SANDO_CHECK(win.hard_safe);
  SANDO_CHECK_STATUS(win.validation_report.status, StatusCode::kOk);
  SANDO_CHECK_STATUS(result.selected_validation_report.status, StatusCode::kOk);

  validateAgainstBranchCorridor(result.selected_trajectory, req, cfg, 0);
}

// 3. 主车道前方阻塞、左车道畅通：自动选择左车道 kLaneChangeBypass 并完成双刚体全量校验。
SANDO_TEST(contingency_planner, blocked_main_lane_selects_lane_change_bypass) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 6.0, 2.5);
  const std::vector<RoadTopologyBranch> branches{
      makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main"),
      makeBranch({V2(-30.0, 0.0), V2(0.0, 0.0), V2(10.0, 0.0), V2(30.0, 4.0), V2(42.0, 4.0),
                  V2(55.0, 4.0), V2(70.0, 4.0), V2(90.0, 4.0), V2(110.0, 4.0), V2(140.0, 4.0)},
                 1, "left")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});

  ContingencyPlanRequest req = baseRequest(16.0, ref, branches, grid);
  req.static_obstacles = {makeStaticBox(11, 50.0, 0.0, 2.5, 1.2)};
  SANDO_CHECK(req.static_obstacles[0].isValid());

  ContingencyPlannerConfig cfg = basePlannerConfig(16.0);
  KinematicTruckReferenceBackend backend;

  const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
  SANDO_CHECK_STATUS(result.status, StatusCode::kOk);
  SANDO_CHECK(!result.used_mrm_fallback);
  SANDO_CHECK(result.mrm_fully_certified == false);
  SANDO_CHECK(result.selected_candidate_index >= 0);
  SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kLaneChangeBypass);
  SANDO_CHECK_STATUS(result.selected_validation_report.status, StatusCode::kOk);

  const CandidateEvaluation* keep = findEval(result, ContingencyStrategy::kKeepCruise);
  SANDO_CHECK(keep != nullptr);
  SANDO_CHECK(!keep->hard_safe);

  const auto& win = selectedEval(result);
  SANDO_CHECK(win.hard_safe);
  SANDO_CHECK_EQ(win.spec.branch_index, 1);
  SANDO_CHECK(!result.selected_trajectory.points.empty());
  const auto& end_state = result.selected_trajectory.points.back().state;
  SANDO_CHECK(end_state.y > 3.0);
  SANDO_CHECK(std::abs(end_state.y - 4.0) < 1.5);

  validateAgainstBranchCorridor(result.selected_trajectory, req, cfg, 1);
}

// 4. 软风险/效率权重只改变安全候选之间的排序；极低软代价的不安全候选仍被硬门禁拒绝。
SANDO_TEST(contingency_planner, soft_weights_reorder_safe_candidates_only) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 6.0, 2.5);
  std::vector<Eigen::Vector2d> main_wps;
  std::vector<Eigen::Vector2d> left_wps;
  for (int x = -30; x <= 140; x += 10) {
    main_wps.push_back(V2(static_cast<double>(x), 0.0));
    left_wps.push_back(V2(static_cast<double>(x), 4.0));
  }
  const std::vector<RoadTopologyBranch> branches{
      makeBranch(main_wps, 0, "main"), makeBranch(left_wps, 1, "left")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});

  const std::vector<double> times{0.0, 1.0, 2.0, 3.0, 4.0};
  const PredictedMode2D near_mode =
      makeMode(0, "near_main_keep", 0.85, straightWaypoints(25.0, 0.0, 16.0, times));
  const PredictedMode2D far_mode =
      makeMode(1, "far_main_keep", 0.15, straightWaypoints(25.0, 0.0, 18.0, times));
  const ActorPrediction2D actor =
      makeActor(9, 25.0, 0.0, 16.0, {near_mode, far_mode});

  ContingencyPlanRequest req = baseRequest(16.0, ref, branches, grid);
  req.prediction_set.t_ref_sec = 0.0;
  req.prediction_set.actors = {actor};
  SANDO_CHECK(req.prediction_set.isValid());

  KinematicTruckReferenceBackend backend;

  // (a1) 关闭模式风险权重：安全候选内 kKeepCruise 因零车道偏移/零偏好惩罚胜出。
  ContingencyPlannerConfig cfg_low = basePlannerConfig(16.0);
  cfg_low.focus_actor_track_id = 9;
  cfg_low.cost_weights.mode_risk_weight = 0.0;
  const ContingencyPlanResult low_res = ContingencyPlanner{}.plan(req, backend, cfg_low);
  SANDO_CHECK_STATUS(low_res.status, StatusCode::kOk);
  SANDO_CHECK(!low_res.used_mrm_fallback);
  SANDO_CHECK(low_res.selected_strategy == ContingencyStrategy::kKeepCruise);
  const CandidateEvaluation* low_keep = findEval(low_res, ContingencyStrategy::kKeepCruise);
  const CandidateEvaluation* low_left = findEval(low_res, ContingencyStrategy::kLaneChangeBypass);
  SANDO_CHECK(low_keep != nullptr);
  SANDO_CHECK(low_left != nullptr);
  SANDO_CHECK(low_keep->hard_safe);
  SANDO_CHECK(low_left->hard_safe);
  SANDO_CHECK_NEAR(low_keep->cost.mode_risk_cost, 0.0, 1e-12);

  // (a2) 大幅提高模式风险权重：高概率近距模式使保持主车道风险显著高于换道，胜出者切换为左车道。
  ContingencyPlannerConfig cfg_high = basePlannerConfig(16.0);
  cfg_high.focus_actor_track_id = 9;
  cfg_high.cost_weights.mode_risk_weight = 300.0;
  const ContingencyPlanResult high_res = ContingencyPlanner{}.plan(req, backend, cfg_high);
  SANDO_CHECK_STATUS(high_res.status, StatusCode::kOk);
  SANDO_CHECK(!high_res.used_mrm_fallback);
  const CandidateEvaluation* high_keep = findEval(high_res, ContingencyStrategy::kKeepCruise);
  const CandidateEvaluation* high_left = findEval(high_res, ContingencyStrategy::kLaneChangeBypass);
  SANDO_CHECK(high_keep != nullptr);
  SANDO_CHECK(high_left != nullptr);
  SANDO_CHECK(high_keep->hard_safe);
  SANDO_CHECK(high_left->hard_safe);
  SANDO_CHECK(high_keep->cost.mode_risk_cost > 0.0);
  SANDO_CHECK(high_keep->cost.mode_risk_cost > high_left->cost.mode_risk_cost);
  SANDO_CHECK(high_res.selected_strategy == ContingencyStrategy::kLaneChangeBypass);

  // (b) 单车道阻塞场景：不安全候选 preference_penalty=0，安全候选 preference_penalty=1e6。
  const std::vector<Eigen::Vector2d> ref_single{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                                V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref1 = makeRef(ref_single, 2.5, 2.5);
  const std::vector<RoadTopologyBranch> single_branch{
      makeBranch({V2(-30.0, 0.0), V2(60.0, 0.0)}, 0, "main")};
  ContingencyPlanRequest req_b = baseRequest(12.0, ref1, single_branch, grid);
  req_b.prediction_set.t_ref_sec = 0.0;
  const PredictedMode2D slow_mode =
      makeMode(0, "slow_keep", 0.7, straightWaypoints(48.0, 0.0, 2.0, times));
  const PredictedMode2D brake_mode =
      makeMode(1, "hard_brake", 0.3,
               {makeWaypoint(0.0, 48.0, 0.0), makeWaypoint(1.0, 46.5, 0.0),
                makeWaypoint(2.0, 45.5, 0.0), makeWaypoint(3.0, 45.0, 0.0),
                makeWaypoint(4.0, 45.0, 0.0)});
  req_b.prediction_set.actors = {makeActor(7, 48.0, 0.0, 2.0, {slow_mode, brake_mode})};

  ContingencyCandidateSpec unsafe;
  unsafe.candidate_id = 0;
  unsafe.label = "unsafe_keep_cruise_free";
  unsafe.branch_index = 0;
  unsafe.strategy = ContingencyStrategy::kKeepCruise;
  unsafe.target_speed_mps = 12.0;
  unsafe.target_lateral_offset_m = 0.0;
  unsafe.preference_penalty = 0.0;
  SANDO_CHECK(unsafe.isValid());

  ContingencyCandidateSpec safe_stop;
  safe_stop.candidate_id = 1;
  safe_stop.label = "safe_stop_expensive";
  safe_stop.branch_index = 0;
  safe_stop.strategy = ContingencyStrategy::kStopAndWait;
  safe_stop.target_speed_mps = 0.0;
  safe_stop.target_lateral_offset_m = 0.0;
  safe_stop.preference_penalty = 1e6;
  SANDO_CHECK(safe_stop.isValid());

  req_b.candidates = {unsafe, safe_stop};
  ContingencyPlannerConfig cfg_b = basePlannerConfig(12.0);
  const ContingencyPlanResult res_b = ContingencyPlanner{}.plan(req_b, backend, cfg_b);
  SANDO_CHECK_STATUS(res_b.status, StatusCode::kOk);
  SANDO_CHECK(!res_b.used_mrm_fallback);
  SANDO_CHECK_EQ(res_b.evaluations.size(), static_cast<size_t>(2));
  SANDO_CHECK(!res_b.evaluations[0].hard_safe);
  SANDO_CHECK(res_b.evaluations[1].hard_safe);
  SANDO_CHECK_EQ(res_b.selected_candidate_index, 1);
  SANDO_CHECK(res_b.selected_strategy == ContingencyStrategy::kStopAndWait);
  SANDO_CHECK_NEAR(res_b.evaluations[1].cost.preference_cost, 1e6, 1e-9);
}

// 5. 全候选不可行触发确定性 MRM：可认证停车与瞬时不可避上报两种子场景。
SANDO_TEST(contingency_planner, all_candidates_infeasible_triggers_mrm_stop) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 2.5, 2.5);
  const std::vector<RoadTopologyBranch> branches{
      makeBranch({V2(0.0, 0.0), V2(120.0, 0.0)}, 0, "main")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});
  KinematicTruckReferenceBackend backend;

  // (a) 障碍在 x = 60 m，主分支单段中点落在障碍内 -> 全长走廊 kEmptyCorridor；
  //     初速 10 m/s 且障碍远于停车距离 -> MRM 在 6 s 内完全停稳（v <= 1e-3）并可完整认证。
  {
    const TimeLayerGrid long_grid = makeGrid({1.0, 2.0, 3.0, 4.0, 5.0, 6.0});
    ContingencyPlanRequest req = baseRequest(10.0, ref, branches, long_grid);
    req.static_obstacles = {makeStaticBox(21, 60.0, 0.0, 2.5, 1.2)};
    ContingencyPlannerConfig cfg = basePlannerConfig(10.0);
    cfg.corridor_cfg.local_lon_margin_m = 15.0;

    const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
    SANDO_CHECK_STATUS(result.status, StatusCode::kOk);
    SANDO_CHECK(result.used_mrm_fallback);
    SANDO_CHECK(result.mrm_fully_certified);
    SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK_EQ(result.selected_candidate_index, -1);
    SANDO_CHECK_STATUS(result.selected_validation_report.status, StatusCode::kOk);
    SANDO_CHECK(!result.selected_trajectory.points.empty());
    const auto& end_state = result.selected_trajectory.points.back().state;
    SANDO_CHECK(end_state.v <= 1e-3);
    SANDO_CHECK(end_state.x < 60.0);
    SANDO_CHECK(!result.evaluations.empty());
    for (const auto& eval : result.evaluations) {
      SANDO_CHECK(!eval.hard_safe);
    }
  }

  // (b) 障碍紧贴车头（x = 12 m），初速 18 m/s 远超含 0.4 s 制动滞后的最小停车距离：
  //     触发 MRM 但不可完全认证，返回动力学可行最小风险制动轨迹并上报 kSolverInfeasible。
  {
    const std::vector<RoadTopologyBranch> short_branch{
        makeBranch({V2(-30.0, 0.0), V2(40.0, 0.0)}, 0, "main")};
    ContingencyPlanRequest req = baseRequest(18.0, ref, short_branch, grid);
    req.static_obstacles = {makeStaticBox(22, 12.0, 0.0, 2.4, 1.2)};
    const TruckDynamicLimits limits = req.dynamic_limits;
    SANDO_CHECK(limits.minStoppingDistanceM(18.0) > 12.0);
    ContingencyPlannerConfig cfg = basePlannerConfig(18.0);

    const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
    SANDO_CHECK_STATUS(result.status, StatusCode::kSolverInfeasible);
    SANDO_CHECK(result.used_mrm_fallback);
    SANDO_CHECK(!result.mrm_fully_certified);
    SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(!result.selected_trajectory.points.empty());
    TruckSafetyValidator validator;
    const TruckValidationReport kin = validator.validateKinematicsAndDynamics(
        result.selected_trajectory, req.truck_params, req.dynamic_limits,
        cfg.check_kinematic_consistency, cfg.validator_tol);
    SANDO_CHECK_STATUS(kin.status, StatusCode::kOk);
    const double v_end = result.selected_trajectory.points.back().state.v;
    SANDO_CHECK(v_end < 0.7 * req.initial_state.v);
    SANDO_CHECK(req.initial_state.v - v_end > 5.0);
  }
}

// 6. 过期预测、位级确定性与非法输入防御。
SANDO_TEST(contingency_planner, stale_prediction_determinism_and_invalid_inputs) {
  const std::vector<Eigen::Vector2d> ref_wps{V2(-40.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0),
                                             V2(80.0, 0.0), V2(120.0, 0.0), V2(160.0, 0.0)};
  const ReferenceLine2D ref = makeRef(ref_wps, 2.5, 2.5);
  const std::vector<RoadTopologyBranch> branches{
      makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main")};
  const TimeLayerGrid grid = makeGrid({1.0, 2.0, 3.0, 4.0});
  const std::vector<double> times{0.0, 1.0, 2.0, 3.0, 4.0};
  KinematicTruckReferenceBackend backend;

  // (a) state_stamp 过期 -> kStalePrediction 并输出动力学可行 MRM 停车轨迹。
  {
    const PredictedMode2D mode =
        makeMode(0, "cruise", 1.0, straightWaypoints(40.0, 0.0, 10.0, times));
    const ActorPrediction2D stale_actor = makeActor(5, 40.0, 0.0, 10.0, {mode}, -1.0);
    ContingencyPlanRequest req = baseRequest(10.0, ref, branches, grid);
    req.prediction_set.t_ref_sec = 0.0;
    req.prediction_set.actors = {stale_actor};
    ContingencyPlannerConfig cfg = basePlannerConfig(10.0);

    const ContingencyPlanResult result = ContingencyPlanner{}.plan(req, backend, cfg);
    SANDO_CHECK_STATUS(result.status, StatusCode::kStalePrediction);
    SANDO_CHECK(result.used_mrm_fallback);
    SANDO_CHECK(!result.mrm_fully_certified);
    SANDO_CHECK(result.selected_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(!result.selected_trajectory.points.empty());
    SANDO_CHECK_STATUS(result.selected_validation_report.status, StatusCode::kOk);
    const double v_end = result.selected_trajectory.points.back().state.v;
    SANDO_CHECK(v_end < 0.5 * req.initial_state.v);
  }

  // (b) 同一输入连续两次 plan()：选中索引、策略、软代价与轨迹逐点完全一致（位级确定性）。
  {
    const PredictedMode2D slow_mode =
        makeMode(0, "slow_keep", 0.7, straightWaypoints(48.0, 0.0, 2.0, times));
    const PredictedMode2D brake_mode =
        makeMode(1, "hard_brake", 0.3,
                 {makeWaypoint(0.0, 48.0, 0.0), makeWaypoint(1.0, 46.5, 0.0),
                  makeWaypoint(2.0, 45.5, 0.0), makeWaypoint(3.0, 45.0, 0.0),
                  makeWaypoint(4.0, 45.0, 0.0)});
    const std::vector<RoadTopologyBranch> single_branch{
        makeBranch({V2(-30.0, 0.0), V2(60.0, 0.0)}, 0, "main")};
    const ReferenceLine2D ref1 = makeRef(ref_wps, 2.5, 2.5);
    ContingencyPlanRequest req = baseRequest(12.0, ref1, single_branch, grid);
    req.prediction_set.t_ref_sec = 0.0;
    req.prediction_set.actors = {makeActor(7, 48.0, 0.0, 2.0, {slow_mode, brake_mode})};
    ContingencyPlannerConfig cfg = basePlannerConfig(12.0);

    const ContingencyPlanResult r1 = ContingencyPlanner{}.plan(req, backend, cfg);
    const ContingencyPlanResult r2 = ContingencyPlanner{}.plan(req, backend, cfg);
    SANDO_CHECK_STATUS(r1.status, StatusCode::kOk);
    SANDO_CHECK_STATUS(r2.status, StatusCode::kOk);
    SANDO_CHECK_EQ(r1.selected_candidate_index, r2.selected_candidate_index);
    SANDO_CHECK(r1.selected_strategy == r2.selected_strategy);
    SANDO_CHECK(r1.used_mrm_fallback == r2.used_mrm_fallback);
    SANDO_CHECK_EQ(r1.evaluations.size(), r2.evaluations.size());
    const auto& e1 = selectedEval(r1);
    const auto& e2 = selectedEval(r2);
    SANDO_CHECK(e1.cost.progress_cost == e2.cost.progress_cost);
    SANDO_CHECK(e1.cost.speed_cost == e2.cost.speed_cost);
    SANDO_CHECK(e1.cost.comfort_cost == e2.cost.comfort_cost);
    SANDO_CHECK(e1.cost.lane_cost == e2.cost.lane_cost);
    SANDO_CHECK(e1.cost.mode_risk_cost == e2.cost.mode_risk_cost);
    SANDO_CHECK(e1.cost.preference_cost == e2.cost.preference_cost);
    SANDO_CHECK(e1.cost.total_cost == e2.cost.total_cost);
    const auto& t1 = r1.selected_trajectory.points;
    const auto& t2 = r2.selected_trajectory.points;
    SANDO_CHECK(!t1.empty());
    SANDO_CHECK_EQ(t1.size(), t2.size());
    for (size_t k = 0; k < t1.size(); ++k) {
      SANDO_CHECK(t1[k].t_sec == t2[k].t_sec);
      SANDO_CHECK(t1[k].state.x == t2[k].state.x);
      SANDO_CHECK(t1[k].state.y == t2[k].state.y);
      SANDO_CHECK(t1[k].state.psi == t2[k].state.psi);
      SANDO_CHECK(t1[k].state.v == t2[k].state.v);
      SANDO_CHECK(t1[k].state.delta == t2[k].state.delta);
      SANDO_CHECK(t1[k].state.psi_t == t2[k].state.psi_t);
      SANDO_CHECK(t1[k].control.accel_mps2 == t2[k].control.accel_mps2);
      SANDO_CHECK(t1[k].control.steer_rate_radps == t2[k].control.steer_rate_radps);
    }
  }

  // (c) 非法输入防御。
  {
    ContingencyPlanRequest base = baseRequest(10.0, ref, branches, grid);
    ContingencyPlannerConfig cfg = basePlannerConfig(10.0);

    // 空 branches -> kInvalidInput
    ContingencyPlanRequest empty_branches = base;
    empty_branches.branches.clear();
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(empty_branches, backend, cfg).status,
                       StatusCode::kInvalidInput);

    // dt_sec <= 0 -> kInvalidConfig
    ContingencyPlannerConfig bad_cfg = cfg;
    bad_cfg.dt_sec = 0.0;
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(base, backend, bad_cfg).status,
                       StatusCode::kInvalidConfig);
    bad_cfg.dt_sec = -0.1;
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(base, backend, bad_cfg).status,
                       StatusCode::kInvalidConfig);

    // NaN initial_state -> kInvalidInput
    ContingencyPlanRequest nan_req = base;
    nan_req.initial_state.x = std::numeric_limits<double>::quiet_NaN();
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(nan_req, backend, cfg).status,
                       StatusCode::kInvalidInput);

    // 越界 primary_branch_index -> kInvalidConfig
    ContingencyPlannerConfig bad_primary = cfg;
    bad_primary.primary_branch_index = 5;
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(base, backend, bad_primary).status,
                       StatusCode::kInvalidConfig);

    // 越界候选 branch_index -> kInvalidInput
    ContingencyCandidateSpec bad_candidate;
    bad_candidate.candidate_id = 0;
    bad_candidate.label = "bad_branch";
    bad_candidate.branch_index = 3;
    bad_candidate.strategy = ContingencyStrategy::kKeepCruise;
    bad_candidate.target_speed_mps = 10.0;
    bad_candidate.target_lateral_offset_m = 0.0;
    bad_candidate.preference_penalty = 0.0;
    ContingencyPlanRequest bad_branch_req = base;
    bad_branch_req.candidates = {bad_candidate};
    SANDO_CHECK_STATUS(ContingencyPlanner{}.plan(bad_branch_req, backend, cfg).status,
                       StatusCode::kInvalidInput);
  }
}

}  // namespace

SANDO_TEST_MAIN()
