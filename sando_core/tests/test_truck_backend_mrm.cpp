#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ConvexPolygon2D;
using sando_core::CorridorMode;
using sando_core::ContingencyCandidateSpec;
using sando_core::ContingencyPlanRequest;
using sando_core::ContingencyPlanResult;
using sando_core::ContingencyPlanner;
using sando_core::ContingencyPlannerConfig;
using sando_core::ContingencyStrategy;
using sando_core::ITruckTrajectoryBackend;
using sando_core::KinematicBackendConfig;
using sando_core::KinematicTruckReferenceBackend;
using sando_core::ReferenceLine2D;
using sando_core::RoadCorridorBuilder2D;
using sando_core::RoadCorridorBuildConfig2D;
using sando_core::RoadTopologyBranch;
using sando_core::StatusCode;
using sando_core::TimeLayeredRoadCorridor2D;
using sando_core::TimeLayerGrid;
using sando_core::TruckControl2D;
using sando_core::TruckDynamicLimits;
using sando_core::TruckKinematicModel;
using sando_core::TruckParameters;
using sando_core::TruckPlanRequest;
using sando_core::TruckPlanResult;
using sando_core::TruckSafetyValidator;
using sando_core::TruckState2D;
using sando_core::TruckTrajectory2D;
using sando_core::TruckTrajectoryPoint2D;
using sando_core::TruckValidationReport;

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

TruckControl2D control(double accel, double steer_rate) {
  TruckControl2D c;
  c.accel_mps2 = accel;
  c.steer_rate_radps = steer_rate;
  return c;
}

TruckState2D makeInitialState(double x, double y, double v) {
  TruckState2D s;
  s.x = x;
  s.y = y;
  s.psi = 0.0;
  s.v = v;
  s.delta = 0.0;
  s.psi_t = 0.0;
  return s;
}

std::vector<Eigen::Vector2d> makeStraightWaypoints(double x_start,
                                                   double x_end,
                                                   double step,
                                                   double y) {
  std::vector<Eigen::Vector2d> waypoints;
  for (double x = x_start; x <= x_end + 1e-9; x += step) {
    waypoints.push_back(V2(x, y));
  }
  if (waypoints.empty() || waypoints.back().x() < x_end - 1e-9) {
    waypoints.push_back(V2(x_end, y));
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

RoadTopologyBranch makeBranch(const std::vector<Eigen::Vector2d>& waypoints,
                              int branch_id,
                              const std::string& label) {
  RoadTopologyBranch branch;
  branch.branch_id = branch_id;
  branch.label = label;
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

RoadCorridorBuildConfig2D corridorConfig() {
  RoadCorridorBuildConfig2D cfg;
  cfg.mode = CorridorMode::kStaticOnly;
  cfg.local_lon_margin_m = 12.0;
  cfg.local_lat_margin_m = 10.0;
  cfg.map_min_m = V2(-500.0, -500.0);
  cfg.map_max_m = V2(500.0, 500.0);
  cfg.safety_margin_m = 0.0;
  cfg.default_heading_tol_rad = 0.15;
  return cfg;
}

TimeLayeredRoadCorridor2D buildCorridor(const ReferenceLine2D& ref,
                                        const RoadTopologyBranch& branch,
                                        const TruckParameters& params,
                                        double horizon_sec) {
  TimeLayeredRoadCorridor2D corridor;
  SANDO_CHECK_STATUS(
      RoadCorridorBuilder2D{}.buildCorridor(
          ref, branch, {}, {}, params.tractorLocalFootprint(), singleLayerGrid(horizon_sec),
          corridorConfig(), corridor),
      StatusCode::kOk);
  return corridor;
}

TruckPlanRequest makePlanRequest(const TruckState2D& initial_state,
                                 const TruckParameters& params,
                                 const TruckDynamicLimits& limits,
                                 const ReferenceLine2D& ref,
                                 const RoadTopologyBranch& branch,
                                 const TimeLayeredRoadCorridor2D& corridor,
                                 ContingencyStrategy strategy,
                                 double target_speed_mps,
                                 double dt_sec = 0.1) {
  TruckPlanRequest req;
  req.initial_state = initial_state;
  req.initial_control = control(0.0, 0.0);
  req.truck_params = params;
  req.dynamic_limits = limits;
  req.ref_line = ref;
  req.branch = branch;
  req.corridor = corridor;
  req.strategy = strategy;
  req.target_speed_mps = target_speed_mps;
  req.target_lateral_offset_m = 0.0;
  req.dt_sec = dt_sec;
  req.respect_brake_lag = true;
  req.max_solve_time_ms = 20.0;
  SANDO_CHECK(req.isValid());
  return req;
}

// 自定义外部后端 (a)：起点瞬移 5 m 作弊，自称成功。
class TeleportBackend final : public ITruckTrajectoryBackend {
 public:
  std::string name() const override { return "mock_teleport"; }

  StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) override {
    out_result = TruckPlanResult{};
    out_result.backend_name = name();
    TruckState2D shifted = request.initial_state;
    shifted.x += 5.0;
    const std::vector<TruckControl2D> controls(20, control(0.0, 0.0));
    const StatusCode st = TruckKinematicModel::rollout(
        shifted, controls, request.dt_sec, request.corridor.time_grid.t_start_sec,
        request.truck_params, out_result.trajectory);
    out_result.status = st;
    out_result.diagnostic = "teleport cheating backend";
    return st;
  }

  void requestAbort() override {}
  void resetAbort() override {}
  bool isAbortRequested() const override { return false; }
};

// 自定义外部后端 (b)：起点与运动学一致但持续加速超速，自称成功。
class SpeedingBackend final : public ITruckTrajectoryBackend {
 public:
  std::string name() const override { return "mock_speeding"; }

  StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) override {
    out_result = TruckPlanResult{};
    out_result.backend_name = name();
    std::vector<TruckControl2D> controls;
    controls.reserve(40);
    for (int k = 0; k < 40; ++k) {
      const double accel = std::min(1.2, 0.2 * static_cast<double>(k + 1));
      controls.push_back(control(accel, 0.0));
    }
    const StatusCode st = TruckKinematicModel::rollout(
        request.initial_state, controls, request.dt_sec,
        request.corridor.time_grid.t_start_sec, request.truck_params, out_result.trajectory);
    out_result.status = st;
    out_result.diagnostic = "speeding backend";
    return st;
  }

  void requestAbort() override {}
  void resetAbort() override {}
  bool isAbortRequested() const override { return false; }
};

// 自定义外部后端 (c)：直接返回求解超时。
class TimeoutBackend final : public ITruckTrajectoryBackend {
 public:
  std::string name() const override { return "mock_timeout"; }

  StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) override {
    (void)request;
    out_result = TruckPlanResult{};
    out_result.backend_name = name();
    out_result.status = StatusCode::kSolverTimeout;
    out_result.diagnostic = "mock solver timeout";
    return StatusCode::kSolverTimeout;
  }

  void requestAbort() override {}
  void resetAbort() override {}
  bool isAbortRequested() const override { return false; }
};

}  // namespace

// 1. 直道高速巡航与加速先行：两条轨迹均全量通过 49 t 走廊安全校验，kProceed 末速与进度严格更大。
SANDO_TEST(truck_backend_mrm, straight_highway_cruise_and_proceed) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double horizon = 5.0;

  const std::vector<Eigen::Vector2d> waypoints = makeStraightWaypoints(-20.0, 140.0, 10.0, 0.0);
  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch branch = makeBranch(waypoints, 0, "main_lane");
  const TimeLayeredRoadCorridor2D corridor = buildCorridor(ref, branch, params, horizon);
  const TruckState2D initial = makeInitialState(0.0, 0.0, 16.0);

  KinematicTruckReferenceBackend backend;
  const TruckSafetyValidator validator;

  TruckPlanRequest keep_req =
      makePlanRequest(initial, params, limits, ref, branch, corridor,
                      ContingencyStrategy::kKeepCruise, 16.0);
  TruckPlanResult keep_res;
  SANDO_CHECK_STATUS(backend.plan(keep_req, keep_res), StatusCode::kOk);
  SANDO_CHECK_STATUS(keep_res.status, StatusCode::kOk);
  SANDO_CHECK(keep_res.trajectory.isValid());
  const TruckValidationReport keep_report = validator.validateAgainstRoadCorridor(
      keep_res.trajectory, params, limits, corridor, ref, {}, {}, true);
  SANDO_CHECK_STATUS(keep_report.status, StatusCode::kOk);
  SANDO_CHECK(keep_report.max_kinematic_residual < 1e-6);

  TruckPlanRequest proceed_req =
      makePlanRequest(initial, params, limits, ref, branch, corridor,
                      ContingencyStrategy::kProceed, 19.0);
  TruckPlanResult proceed_res;
  SANDO_CHECK_STATUS(backend.plan(proceed_req, proceed_res), StatusCode::kOk);
  SANDO_CHECK_STATUS(proceed_res.status, StatusCode::kOk);
  SANDO_CHECK(proceed_res.trajectory.isValid());
  const TruckValidationReport proceed_report = validator.validateAgainstRoadCorridor(
      proceed_res.trajectory, params, limits, corridor, ref, {}, {}, true);
  SANDO_CHECK_STATUS(proceed_report.status, StatusCode::kOk);
  SANDO_CHECK(proceed_report.max_kinematic_residual < 1e-6);

  const double keep_end_v = keep_res.trajectory.points.back().state.v;
  const double proceed_end_v = proceed_res.trajectory.points.back().state.v;
  const double keep_progress =
      keep_res.trajectory.points.back().state.x - initial.x;
  const double proceed_progress =
      proceed_res.trajectory.points.back().state.x - initial.x;

  SANDO_CHECK_NEAR(keep_end_v, 16.0, 0.2);
  SANDO_CHECK_NEAR(proceed_end_v, 19.0, 0.2);
  SANDO_CHECK(proceed_end_v > keep_end_v + 1.0);
  SANDO_CHECK(proceed_progress > keep_progress + 1.0);
}

// 2. 左并线绕行（kLaneChangeBypass）：49 t 轨迹完成 +3.5 m 明显横向并线且全量走廊校验通过；
//    同一轨迹在窄路参考线下触发路沿碰撞反例。
SANDO_TEST(truck_backend_mrm, lane_change_bypass_and_kamm_tire_ellipse) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double horizon = 8.0;
  const double target_offset = 3.5;

  std::vector<Eigen::Vector2d> waypoints;
  for (double x = -20.0; x <= 200.0 + 1e-9; x += 10.0) {
    double y = 0.0;
    if (x > 20.0 && x < 80.0) {
      const double s = (x - 20.0) / 60.0;
      y = target_offset * (3.0 * s * s - 2.0 * s * s * s);
    } else if (x >= 80.0) {
      y = target_offset;
    }
    waypoints.push_back(V2(x, y));
  }

  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch lane_change_branch = makeBranch(waypoints, 1, "left_merge");
  const TimeLayeredRoadCorridor2D corridor =
      buildCorridor(ref, lane_change_branch, params, horizon);
  const TruckState2D initial = makeInitialState(0.0, 0.0, 12.0);

  KinematicTruckReferenceBackend backend;
  const TruckPlanRequest req =
      makePlanRequest(initial, params, limits, ref, lane_change_branch, corridor,
                      ContingencyStrategy::kLaneChangeBypass, 12.0);
  TruckPlanResult res;
  SANDO_CHECK_STATUS(backend.plan(req, res), StatusCode::kOk);
  SANDO_CHECK_STATUS(res.status, StatusCode::kOk);
  SANDO_CHECK(res.trajectory.isValid());

  const TruckSafetyValidator validator;
  const TruckValidationReport report = validator.validateAgainstRoadCorridor(
      res.trajectory, params, limits, corridor, ref, {}, {}, true);
  SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  SANDO_CHECK(report.max_curvature_violation_inv_m <= 1e-6);
  SANDO_CHECK(report.max_lateral_accel_violation_mps2 <= 1e-6);
  SANDO_CHECK(report.max_tire_friction_violation <= 1e-6);
  SANDO_CHECK(report.max_articulation_violation_rad <= 1e-6);
  SANDO_CHECK(report.max_articulation_rate_violation_radps <= 1e-6);
  SANDO_CHECK(report.max_tractor_corridor_violation_m <= 1e-6);
  SANDO_CHECK(report.max_trailer_corridor_violation_m <= 1e-6);
  SANDO_CHECK(!report.tractor_curb_collision);
  SANDO_CHECK(!report.trailer_curb_collision);

  const TruckState2D& final_state = res.trajectory.points.back().state;
  SANDO_CHECK(final_state.x > 60.0);
  SANDO_CHECK(final_state.y > 3.0);
  SANDO_CHECK(final_state.y < 4.0);
  SANDO_CHECK_NEAR(final_state.y, target_offset, 0.4);

  // 反例：同一轨迹放在仅左右 2 m 宽的窄直路参考线下，必然触发路沿碰撞。
  const ReferenceLine2D narrow_ref =
      makeRef(makeStraightWaypoints(-20.0, 200.0, 10.0, 0.0), 2.0, 2.0);
  const TruckValidationReport narrow_report = validator.validateAgainstRoadCorridor(
      res.trajectory, params, limits, corridor, narrow_ref, {}, {}, true);
  SANDO_CHECK_STATUS(narrow_report.status, StatusCode::kTrajectoryViolation);
  SANDO_CHECK(narrow_report.tractor_curb_collision || narrow_report.trailer_curb_collision);
}

// 3. 49 t 气压制动滞后（0.4 s）与停车距离物理下界：
//    滞后窗内不得输出负制动，两条轨迹均平滑停稳且通过动力学校验，滞后轨迹停车距离严格更大。
SANDO_TEST(truck_backend_mrm, brake_lag_and_stopping_distance_lower_bound) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double speed = 18.0;
  const double horizon = 10.0;
  const double dt = 0.1;
  const double mrm_decel = 3.2;

  const std::vector<Eigen::Vector2d> waypoints = makeStraightWaypoints(-20.0, 120.0, 10.0, 0.0);
  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch branch = makeBranch(waypoints, 0, "main_lane");
  const TimeLayerGrid grid = singleLayerGrid(horizon);
  const TruckState2D initial = makeInitialState(0.0, 0.0, speed);
  const TruckControl2D initial_control = control(0.0, 0.0);

  TruckTrajectory2D lag_traj;
  SANDO_CHECK_STATUS(KinematicTruckReferenceBackend::generateMrmStopTrajectory(
                         initial, initial_control, params, limits, ref, &branch, grid, dt,
                         mrm_decel, true, lag_traj),
                     StatusCode::kOk);
  TruckTrajectory2D no_lag_traj;
  SANDO_CHECK_STATUS(KinematicTruckReferenceBackend::generateMrmStopTrajectory(
                         initial, initial_control, params, limits, ref, &branch, grid, dt,
                         mrm_decel, false, no_lag_traj),
                     StatusCode::kOk);
  SANDO_CHECK(lag_traj.isValid());
  SANDO_CHECK(no_lag_traj.isValid());

  // 滞后窗 [0, 0.4) 内不得施加负制动。
  for (const auto& pt : lag_traj.points) {
    if (pt.t_sec - grid.t_start_sec < limits.brake_actuation_lag_sec - 1e-6) {
      SANDO_CHECK(pt.control.accel_mps2 >= -1e-9);
    }
  }

  const TruckSafetyValidator validator;
  const TruckValidationReport lag_report =
      validator.validateKinematicsAndDynamics(lag_traj, params, limits, true);
  const TruckValidationReport no_lag_report =
      validator.validateKinematicsAndDynamics(no_lag_traj, params, limits, true);
  SANDO_CHECK_STATUS(lag_report.status, StatusCode::kOk);
  SANDO_CHECK_STATUS(no_lag_report.status, StatusCode::kOk);
  SANDO_CHECK(lag_report.max_jerk_violation_mps3 <= 1e-6);
  SANDO_CHECK(no_lag_report.max_jerk_violation_mps3 <= 1e-6);

  double min_v_lag = std::numeric_limits<double>::infinity();
  bool has_braking_lag = false;
  for (const auto& pt : lag_traj.points) {
    min_v_lag = std::min(min_v_lag, pt.state.v);
    if (pt.control.accel_mps2 < -0.5) {
      has_braking_lag = true;
    }
  }
  double min_v_no_lag = std::numeric_limits<double>::infinity();
  for (const auto& pt : no_lag_traj.points) {
    min_v_no_lag = std::min(min_v_no_lag, pt.state.v);
  }
  SANDO_CHECK(min_v_lag >= -1e-9);
  SANDO_CHECK(min_v_no_lag >= -1e-9);
  SANDO_CHECK(has_braking_lag);
  SANDO_CHECK(lag_traj.points.back().state.v <= 1e-3);
  SANDO_CHECK(no_lag_traj.points.back().state.v <= 1e-3);

  const double lag_disp = lag_traj.points.back().state.x - initial.x;
  const double no_lag_disp = no_lag_traj.points.back().state.x - initial.x;
  SANDO_CHECK(lag_disp > no_lag_disp + 0.5);
  SANDO_CHECK(lag_disp >= limits.minStoppingDistanceM(speed));
}

// 4. 初始已处于制动建压状态（accel = -1.5）：免额外 0.4 s 建压死区，首步即保持负向制动。
SANDO_TEST(truck_backend_mrm, already_braking_skips_extra_lag_deadtime) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double horizon = 10.0;
  const double dt = 0.1;

  const std::vector<Eigen::Vector2d> waypoints = makeStraightWaypoints(-20.0, 120.0, 10.0, 0.0);
  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch branch = makeBranch(waypoints, 0, "main_lane");
  const TimeLayerGrid grid = singleLayerGrid(horizon);
  const TruckState2D initial = makeInitialState(0.0, 0.0, 15.0);
  const TruckControl2D braking_control = control(-1.5, 0.0);

  TruckTrajectory2D traj;
  SANDO_CHECK_STATUS(KinematicTruckReferenceBackend::generateMrmStopTrajectory(
                         initial, braking_control, params, limits, ref, &branch, grid, dt, 3.2,
                         true, traj),
                     StatusCode::kOk);
  SANDO_CHECK(traj.isValid());
  SANDO_CHECK(traj.points.front().control.accel_mps2 <= -1.0);
  SANDO_CHECK(traj.points.front().control.accel_mps2 >= -limits.max_brake_mps2 - 1e-9);

  const TruckValidationReport report =
      TruckSafetyValidator{}.validateKinematicsAndDynamics(traj, params, limits, true);
  SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  SANDO_CHECK(report.max_jerk_violation_mps3 <= 1e-6);
  SANDO_CHECK(traj.points.back().state.v <= 1e-3);
  for (const auto& pt : traj.points) {
    SANDO_CHECK(pt.state.v >= -1e-9);
  }
}

// 5. 外部 ITruckTrajectoryBackend 注入：瞬移、超速、求解超时三类缺陷后端均被硬安全门禁 100% 拦截，
//    所有候选 hard_safe == false 并确定性触发 MRM 兜底。
SANDO_TEST(truck_backend_mrm, injected_unsafe_backends_blocked_and_mrm_fallback) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double horizon = 10.0;

  const std::vector<Eigen::Vector2d> waypoints = makeStraightWaypoints(-20.0, 180.0, 10.0, 0.0);
  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch branch = makeBranch(waypoints, 0, "main_lane");

  ContingencyPlanRequest plan_req;
  plan_req.initial_state = makeInitialState(0.0, 0.0, 20.0);
  plan_req.initial_control = control(0.0, 0.0);
  plan_req.truck_params = params;
  plan_req.dynamic_limits = limits;
  plan_req.ref_line = ref;
  plan_req.branches = {branch};
  plan_req.time_grid = singleLayerGrid(horizon);

  ContingencyPlannerConfig cfg;
  cfg.dt_sec = 0.1;
  cfg.cruise_speed_mps = 16.67;
  cfg.respect_brake_lag = true;
  cfg.mrm_decel_mps2 = 3.2;
  cfg.primary_branch_index = 0;
  cfg.check_kinematic_consistency = true;
  cfg.corridor_cfg.mode = CorridorMode::kStaticOnly;
  cfg.corridor_cfg.local_lon_margin_m = 10.0;
  cfg.corridor_cfg.local_lat_margin_m = 10.0;
  cfg.corridor_cfg.map_min_m = V2(-500.0, -500.0);
  cfg.corridor_cfg.map_max_m = V2(500.0, 500.0);
  cfg.corridor_cfg.safety_margin_m = 0.0;
  cfg.corridor_cfg.default_heading_tol_rad = 0.15;
  SANDO_CHECK(cfg.isValid());

  const ContingencyPlanner planner;
  const TruckSafetyValidator validator;

  auto evalHasSpeedViolation = [](const ContingencyPlanResult& r) {
    for (const auto& eval : r.evaluations) {
      if (eval.validation_report.max_speed_violation_mps > 0.0) {
        return true;
      }
    }
    return false;
  };

  auto check_case = [&](ITruckTrajectoryBackend& backend, bool expect_speed_violation) {
    const ContingencyPlanResult res = planner.plan(plan_req, backend, cfg);
    SANDO_CHECK(!res.evaluations.empty());
    for (const auto& eval : res.evaluations) {
      SANDO_CHECK(!eval.hard_safe);
      SANDO_CHECK(!eval.rejection_reason.empty());
    }
    if (expect_speed_violation) {
      SANDO_CHECK(evalHasSpeedViolation(res));
    }
    SANDO_CHECK(res.used_mrm_fallback);
    SANDO_CHECK(res.selected_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(res.selected_trajectory.isValid());
    const TruckValidationReport dyn_report =
        validator.validateKinematicsAndDynamics(res.selected_trajectory, params, limits, true);
    SANDO_CHECK_STATUS(dyn_report.status, StatusCode::kOk);
    SANDO_CHECK(res.selected_trajectory.points.back().state.v <= 1e-3);
    SANDO_CHECK_STATUS(res.selected_validation_report.status, StatusCode::kOk);
    SANDO_CHECK(res.mrm_fully_certified);
  };

  TeleportBackend teleport;
  check_case(teleport, false);

  SpeedingBackend speeding;
  check_case(speeding, true);

  TimeoutBackend timeout;
  check_case(timeout, false);
}

// 6. requestAbort / resetAbort 与非法输入、非法配置防御。
SANDO_TEST(truck_backend_mrm, abort_control_and_invalid_input_defense) {
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();
  const double horizon = 2.0;

  const std::vector<Eigen::Vector2d> waypoints = makeStraightWaypoints(-20.0, 60.0, 10.0, 0.0);
  const ReferenceLine2D ref = makeRef(waypoints, 8.0, 8.0);
  const RoadTopologyBranch branch = makeBranch(waypoints, 0, "main_lane");
  const TimeLayeredRoadCorridor2D corridor = buildCorridor(ref, branch, params, horizon);
  const TruckState2D initial = makeInitialState(0.0, 0.0, 10.0);

  const TruckPlanRequest valid_req =
      makePlanRequest(initial, params, limits, ref, branch, corridor,
                      ContingencyStrategy::kKeepCruise, 10.0);

  KinematicTruckReferenceBackend backend;
  TruckPlanResult res;

  SANDO_CHECK_STATUS(backend.plan(valid_req, res), StatusCode::kOk);
  SANDO_CHECK_STATUS(res.status, StatusCode::kOk);

  backend.requestAbort();
  SANDO_CHECK(backend.isAbortRequested());
  res = TruckPlanResult{};
  SANDO_CHECK_STATUS(backend.plan(valid_req, res), StatusCode::kSolverTimeout);
  SANDO_CHECK_STATUS(res.status, StatusCode::kSolverTimeout);

  backend.resetAbort();
  SANDO_CHECK(!backend.isAbortRequested());
  res = TruckPlanResult{};
  SANDO_CHECK_STATUS(backend.plan(valid_req, res), StatusCode::kOk);
  SANDO_CHECK_STATUS(res.status, StatusCode::kOk);

  // NaN 初始状态。
  {
    TruckPlanRequest bad_req = valid_req;
    bad_req.initial_state.x = std::numeric_limits<double>::quiet_NaN();
    SANDO_CHECK(!bad_req.isValid());
    res = TruckPlanResult{};
    SANDO_CHECK_STATUS(backend.plan(bad_req, res), StatusCode::kInvalidInput);
    SANDO_CHECK_STATUS(res.status, StatusCode::kInvalidInput);
  }

  // 负 dt_sec。
  {
    TruckPlanRequest bad_req = valid_req;
    bad_req.dt_sec = -0.1;
    SANDO_CHECK(!bad_req.isValid());
    res = TruckPlanResult{};
    SANDO_CHECK_STATUS(backend.plan(bad_req, res), StatusCode::kInvalidInput);
  }

  // 越界目标速度（上限之外与负值）。
  {
    TruckPlanRequest bad_req = valid_req;
    bad_req.target_speed_mps = limits.max_speed_mps + 1.0;
    SANDO_CHECK(!bad_req.isValid());
    res = TruckPlanResult{};
    SANDO_CHECK_STATUS(backend.plan(bad_req, res), StatusCode::kInvalidInput);

    bad_req = valid_req;
    bad_req.target_speed_mps = -1.0;
    SANDO_CHECK(!bad_req.isValid());
    res = TruckPlanResult{};
    SANDO_CHECK_STATUS(backend.plan(bad_req, res), StatusCode::kInvalidInput);
  }

  // 非法 KinematicBackendConfig。
  {
    KinematicBackendConfig bad_cfg;
    bad_cfg.lookahead_base_m = 0.0;
    SANDO_CHECK(!bad_cfg.isValid());
    KinematicTruckReferenceBackend bad_backend(bad_cfg);
    res = TruckPlanResult{};
    SANDO_CHECK_STATUS(bad_backend.plan(valid_req, res), StatusCode::kInvalidConfig);
    SANDO_CHECK_STATUS(res.status, StatusCode::kInvalidConfig);
  }
}

SANDO_TEST_MAIN()
