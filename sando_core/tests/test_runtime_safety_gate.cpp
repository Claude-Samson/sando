#include <Eigen/Core>

#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/contingency_types.hpp"
#include "sando_core/prediction_types.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/runtime_gate_types.hpp"
#include "sando_core/runtime_safety_gate.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ActorClass;
using sando_core::ActorPrediction2D;
using sando_core::ActorPredictionSet;
using sando_core::ContingencyPlanRequest;
using sando_core::ContingencyPlanResult;
using sando_core::ContingencyPlanner;
using sando_core::ContingencyPlannerConfig;
using sando_core::ContingencyStrategy;
using sando_core::ConvexPolygon2D;
using sando_core::GateAction;
using sando_core::GateFaultCode;
using sando_core::ITruckTrajectoryBackend;
using sando_core::KinematicTruckReferenceBackend;
using sando_core::PredictedMode2D;
using sando_core::PredictedWaypoint2D;
using sando_core::ReferenceLine2D;
using sando_core::RoadTopologyBranch;
using sando_core::RuntimeAuditRecord;
using sando_core::RuntimeCycleInput;
using sando_core::RuntimeCycleOutput;
using sando_core::RuntimeSafetyGate;
using sando_core::RuntimeSafetyGateConfig;
using sando_core::SafetyGateMode;
using sando_core::StaticRoadObstacle2D;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;
using sando_core::TruckControl2D;
using sando_core::TruckDynamicLimits;
using sando_core::TruckParameters;
using sando_core::TruckPlanRequest;
using sando_core::TruckPlanResult;
using sando_core::TruckState2D;
using sando_core::TruckTrajectory2D;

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

TimeLayerGrid gridFromTo(double t_start, double t_end) {
  TimeLayerGrid grid;
  grid.t_ref_sec = t_start;
  grid.t_start_sec = t_start;
  for (double t = t_start + 1.0; t < t_end - 1e-9; t += 1.0) {
    grid.layer_end_sec.push_back(t);
  }
  grid.layer_end_sec.push_back(t_end);
  SANDO_CHECK(grid.isValid());
  return grid;
}

TruckState2D straightState(double x, double v) {
  TruckState2D s;
  s.x = x;
  s.y = 0.0;
  s.psi = 0.0;
  s.v = v;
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
                            double state_stamp_sec) {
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
  actor.modes = modes;
  SANDO_CHECK(actor.isValid());
  return actor;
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

RuntimeSafetyGateConfig baseGateConfig(double cruise_speed_mps) {
  RuntimeSafetyGateConfig cfg;
  cfg.planner_cfg = basePlannerConfig(cruise_speed_mps);
  SANDO_CHECK(cfg.isValid());
  return cfg;
}

ContingencyPlanRequest makeRequest(const TruckState2D& initial_state,
                                   const ReferenceLine2D& ref_line,
                                   const std::vector<RoadTopologyBranch>& branches,
                                   const TimeLayerGrid& grid) {
  ContingencyPlanRequest req;
  req.initial_state = initial_state;
  req.initial_control = TruckControl2D{};
  req.truck_params = TruckParameters::default49tSemiTrailer();
  req.dynamic_limits = TruckDynamicLimits::default49tHighwayUrban();
  req.ref_line = ref_line;
  req.branches = branches;
  req.prediction_set.t_ref_sec = grid.t_ref_sec;
  req.time_grid = grid;
  SANDO_CHECK(req.initial_state.isValid());
  SANDO_CHECK(req.prediction_set.isValid());
  return req;
}

TruckState2D stateAtTime(const TruckTrajectory2D& traj, double t_sec) {
  SANDO_CHECK(!traj.points.empty());
  size_t best = 0;
  double best_dt = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i < traj.points.size(); ++i) {
    const double dt = std::abs(traj.points[i].t_sec - t_sec);
    if (dt < best_dt) {
      best_dt = dt;
      best = i;
    }
  }
  SANDO_CHECK(best_dt < 1e-6);
  return traj.points[best].state;
}

void checkTrajectoryMatches(const TruckTrajectory2D& actual, const TruckTrajectory2D& expected) {
  SANDO_CHECK_EQ(actual.points.size(), expected.points.size());
  for (size_t i = 0; i < actual.points.size() && i < expected.points.size(); ++i) {
    SANDO_CHECK_NEAR(actual.points[i].t_sec, expected.points[i].t_sec, 0.0);
    SANDO_CHECK_NEAR(actual.points[i].state.x, expected.points[i].state.x, 0.0);
    SANDO_CHECK_NEAR(actual.points[i].state.y, expected.points[i].state.y, 0.0);
    SANDO_CHECK_NEAR(actual.points[i].state.v, expected.points[i].state.v, 0.0);
    SANDO_CHECK_NEAR(actual.points[i].control.accel_mps2,
                     expected.points[i].control.accel_mps2, 0.0);
  }
}

// 自定义外部后端：直接返回求解超时，用于验证故障周期旧轨迹复验/保持与 MRM 锁存。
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

const std::vector<Eigen::Vector2d>& straightRefWaypoints() {
  static const std::vector<Eigen::Vector2d> wps{
      V2(-40.0, 0.0), V2(0.0, 0.0),  V2(40.0, 0.0),
      V2(80.0, 0.0),  V2(120.0, 0.0), V2(160.0, 0.0)};
  return wps;
}

std::vector<RoadTopologyBranch> singleMainBranch() {
  return {makeBranch({V2(-30.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0), V2(80.0, 0.0),
                      V2(120.0, 0.0), V2(140.0, 0.0)},
                     0, "main")};
}

std::vector<RoadTopologyBranch> twoLaneBranches() {
  return {
      makeBranch({V2(-30.0, 0.0), V2(0.0, 0.0), V2(40.0, 0.0), V2(80.0, 0.0),
                  V2(120.0, 0.0), V2(140.0, 0.0)},
                 0, "main"),
      makeBranch({V2(-30.0, 4.0), V2(0.0, 4.0), V2(40.0, 4.0), V2(80.0, 4.0),
                  V2(120.0, 4.0), V2(140.0, 4.0)},
                 1, "left")};
}

}  // namespace

// 1. 主动模式畅通双车道 49 t 场景：正常周期提交、状态清零与单行 JSONL 审计字段。
SANDO_TEST(runtime_safety_gate, active_mode_accepts_planned_trajectory_and_audits) {
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = twoLaneBranches();
  const TimeLayerGrid grid = gridFromTo(0.0, 5.0);
  ContingencyPlanRequest req =
      makeRequest(straightState(0.0, 12.0), ref, branches, grid);

  RuntimeSafetyGateConfig cfg = baseGateConfig(12.0);
  RuntimeSafetyGate gate(cfg);
  KinematicTruckReferenceBackend backend;

  RuntimeCycleInput input;
  input.cycle_seq = 1;
  input.plan_request = req;
  const RuntimeCycleOutput out = gate.step(input, backend);

  SANDO_CHECK(out.action == GateAction::kAcceptPlannedTrajectory);
  SANDO_CHECK(out.fault_code == GateFaultCode::kNone);
  SANDO_CHECK_STATUS(out.status, StatusCode::kOk);
  SANDO_CHECK(gate.hasCommittedTrajectory());
  SANDO_CHECK_EQ(gate.consecutiveFaultCycles(), 0);
  SANDO_CHECK_EQ(gate.consecutiveHoldCycles(), 0);
  SANDO_CHECK(!gate.isMrmLatched());
  SANDO_CHECK(out.audit_record.action == GateAction::kAcceptPlannedTrajectory);
  SANDO_CHECK(out.audit_record.fault_code == GateFaultCode::kNone);
  SANDO_CHECK(out.audit_record.num_hard_safe_candidates >= 1);
  SANDO_CHECK(out.output_trajectory.isValid());

  SANDO_CHECK(out.audit_jsonl.find('\n') == std::string::npos);
  SANDO_CHECK(out.audit_jsonl.find('\r') == std::string::npos);
  SANDO_CHECK(out.audit_jsonl.find("sando_core.runtime_gate.v1") != std::string::npos);
  SANDO_CHECK(out.audit_jsonl.find("kAcceptPlannedTrajectory") != std::string::npos);
  SANDO_CHECK(out.audit_jsonl.find("kNone") != std::string::npos);
}

// 2. 故障周期旧轨迹复验保持（正例）vs 新障碍物出现导致旧轨迹复验失败并立即切 MRM（反例）。
SANDO_TEST(runtime_safety_gate, fault_cycle_revalidates_previous_trajectory_then_rejects_on_new_obstacle) {
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = twoLaneBranches();
  RuntimeSafetyGateConfig cfg = baseGateConfig(12.0);
  RuntimeSafetyGate gate(cfg);

  KinematicTruckReferenceBackend normal_backend;
  TimeoutBackend timeout_backend;

  // 拍 0：正常规划并提交 t in [0, 5.0]、v = 12 m/s 的直线巡航轨迹。
  RuntimeCycleInput in0;
  in0.cycle_seq = 0;
  in0.plan_request = makeRequest(straightState(0.0, 12.0), ref, branches, gridFromTo(0.0, 5.0));
  const RuntimeCycleOutput out0 = gate.step(in0, normal_backend);
  SANDO_CHECK(out0.action == GateAction::kAcceptPlannedTrajectory);
  SANDO_CHECK_STATUS(out0.status, StatusCode::kOk);
  SANDO_CHECK(gate.hasCommittedTrajectory());
  const TruckTrajectory2D committed = out0.output_trajectory;
  SANDO_CHECK(committed.isValid());
  SANDO_CHECK_NEAR(committed.points.front().t_sec, 0.0, 1e-9);
  SANDO_CHECK_NEAR(committed.points.back().t_sec, 5.0, 1e-9);
  SANDO_CHECK_NEAR(committed.points.front().state.v, 12.0, 0.5);

  // 拍 1（正例）：t_start = 0.5 s，故障后端且前方无障碍，允许复验通过的旧轨迹短暂保持。
  RuntimeCycleInput in1;
  in1.cycle_seq = 1;
  in1.plan_request = makeRequest(stateAtTime(committed, 0.5), ref, branches, gridFromTo(0.5, 5.0));
  const RuntimeCycleOutput out1 = gate.step(in1, timeout_backend);
  SANDO_CHECK(out1.action == GateAction::kHoldValidatedPreviousTrajectory);
  SANDO_CHECK(out1.fault_code == GateFaultCode::kBackendFailure);
  SANDO_CHECK(out1.audit_record.reused_previous_trajectory);
  SANDO_CHECK_EQ(gate.consecutiveHoldCycles(), 1);
  SANDO_CHECK_STATUS(out1.status, StatusCode::kOk);
  SANDO_CHECK(out1.output_trajectory.isValid());
  SANDO_CHECK_NEAR(out1.output_trajectory.points.front().t_sec, 0.5, 1e-6);
  SANDO_CHECK_NEAR(out1.output_trajectory.totalDurationSec(), 4.5, 1e-6);

  // 拍 2（反例）：t_start = 1.0 s，同样故障后端，但在旧轨迹前方路径上新出现静态障碍物。
  RuntimeCycleInput in2;
  in2.cycle_seq = 2;
  in2.plan_request = makeRequest(stateAtTime(committed, 1.0), ref, branches, gridFromTo(1.0, 5.0));
  in2.plan_request.static_obstacles = {makeStaticBox(91, 67.0, 1.5, 2.5, 0.5)};
  const RuntimeCycleOutput out2 = gate.step(in2, timeout_backend);
  SANDO_CHECK(out2.fault_code == GateFaultCode::kBackendFailure);
  SANDO_CHECK(out2.action == GateAction::kTriggerCertifiedMrmStop ||
              out2.action == GateAction::kTriggerEmergencyBrake);
  SANDO_CHECK(!out2.audit_record.reused_previous_trajectory);
  SANDO_CHECK(out2.audit_record.used_mrm_fallback);
  SANDO_CHECK(out2.output_strategy == ContingencyStrategy::kMrmControlledStop);
  SANDO_CHECK(out2.output_trajectory.isValid());
  SANDO_CHECK(out2.output_trajectory.points.back().state.x <
              committed.points.back().state.x - 1.0);
  SANDO_CHECK(out2.output_trajectory.points.back().state.v <
              out2.output_trajectory.points.front().state.v - 1.0);
  SANDO_CHECK(out2.audit_jsonl.find("\"reused_previous_trajectory\":false") !=
              std::string::npos);
}

// 3. 最大连续保持上限、连续故障 MRM 锁存不自动恢复与显式 resetMrmLatch 复位。
SANDO_TEST(runtime_safety_gate, hold_limit_consecutive_fault_mrm_latch_and_explicit_reset) {
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = singleMainBranch();
  RuntimeSafetyGateConfig cfg = baseGateConfig(12.0);
  cfg.max_consecutive_hold_cycles = 1;
  cfg.max_consecutive_faults_before_mrm_latch = 2;
  SANDO_CHECK(cfg.isValid());
  RuntimeSafetyGate gate(cfg);

  KinematicTruckReferenceBackend normal_backend;
  TimeoutBackend timeout_backend;

  RuntimeCycleInput in0;
  in0.cycle_seq = 0;
  in0.plan_request = makeRequest(straightState(0.0, 12.0), ref, branches, gridFromTo(0.0, 5.0));
  const RuntimeCycleOutput out0 = gate.step(in0, normal_backend);
  SANDO_CHECK(out0.action == GateAction::kAcceptPlannedTrajectory);
  const TruckTrajectory2D committed = out0.output_trajectory;

  // 拍 1：后端故障，仍可保持 1 拍旧轨迹。
  RuntimeCycleInput in1;
  in1.cycle_seq = 1;
  in1.plan_request = makeRequest(stateAtTime(committed, 0.5), ref, branches, gridFromTo(0.5, 5.0));
  const RuntimeCycleOutput out1 = gate.step(in1, timeout_backend);
  SANDO_CHECK(out1.action == GateAction::kHoldValidatedPreviousTrajectory);
  SANDO_CHECK_EQ(gate.consecutiveFaultCycles(), 1);
  SANDO_CHECK_EQ(gate.consecutiveHoldCycles(), 1);
  SANDO_CHECK(!gate.isMrmLatched());

  // 拍 2：再次后端故障，达到 2 拍上限 -> 锁存 MRM 并升级故障码。
  RuntimeCycleInput in2;
  in2.cycle_seq = 2;
  in2.plan_request = makeRequest(stateAtTime(committed, 1.0), ref, branches, gridFromTo(1.0, 5.0));
  const RuntimeCycleOutput out2 = gate.step(in2, timeout_backend);
  SANDO_CHECK(gate.isMrmLatched());
  SANDO_CHECK_EQ(gate.consecutiveFaultCycles(), 2);
  SANDO_CHECK(out2.fault_code == GateFaultCode::kConsecutiveFailuresEscalated);
  SANDO_CHECK(out2.output_strategy == ContingencyStrategy::kMrmControlledStop);
  SANDO_CHECK(out2.audit_record.mrm_latched);
  SANDO_CHECK(out2.audit_record.used_mrm_fallback);
  SANDO_CHECK(out2.output_trajectory.isValid());

  // 拍 3：即使后端与道路恢复正常，锁存态仍持续输出 MRM 不自动恢复巡航。
  RuntimeCycleInput in3;
  in3.cycle_seq = 3;
  in3.plan_request = makeRequest(stateAtTime(committed, 1.5), ref, branches, gridFromTo(1.5, 5.0));
  const RuntimeCycleOutput out3 = gate.step(in3, normal_backend);
  SANDO_CHECK(gate.isMrmLatched());
  SANDO_CHECK(out3.output_strategy == ContingencyStrategy::kMrmControlledStop);
  SANDO_CHECK(out3.fault_code == GateFaultCode::kConsecutiveFailuresEscalated);
  SANDO_CHECK(out3.action == GateAction::kTriggerCertifiedMrmStop ||
              out3.action == GateAction::kTriggerEmergencyBrake);
  SANDO_CHECK(out3.output_trajectory.isValid());

  // 显式复位后拍 4：恢复正常规划接受路径。
  gate.resetMrmLatch();
  SANDO_CHECK(!gate.isMrmLatched());
  SANDO_CHECK_EQ(gate.consecutiveFaultCycles(), 0);
  SANDO_CHECK_EQ(gate.consecutiveHoldCycles(), 0);

  RuntimeCycleInput in4;
  in4.cycle_seq = 4;
  in4.plan_request = makeRequest(stateAtTime(committed, 2.0), ref, branches, gridFromTo(2.0, 5.0));
  const RuntimeCycleOutput out4 = gate.step(in4, normal_backend);
  SANDO_CHECK(out4.action == GateAction::kAcceptPlannedTrajectory);
  SANDO_CHECK(out4.fault_code == GateFaultCode::kNone);
  SANDO_CHECK_STATUS(out4.status, StatusCode::kOk);
  SANDO_CHECK(!gate.isMrmLatched());
  SANDO_CHECK(out4.output_trajectory.isValid());
}

// 4. 影子模式无侵入透传 + 安全/不安全外部实时轨迹独立复验对比。
SANDO_TEST(runtime_safety_gate, shadow_mode_passthrough_and_external_validation) {
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = twoLaneBranches();
  const TimeLayerGrid grid = gridFromTo(0.0, 5.0);
  ContingencyPlanRequest req = makeRequest(straightState(0.0, 12.0), ref, branches, grid);

  RuntimeSafetyGateConfig cfg = baseGateConfig(12.0);
  cfg.mode = SafetyGateMode::kShadowMonitor;
  SANDO_CHECK(cfg.isValid());
  RuntimeSafetyGate gate(cfg);
  KinematicTruckReferenceBackend backend;

  // 先由规划器生成一条合法的 49 t 直线巡航外部轨迹作为基准输入。
  const ContingencyPlanResult plan = ContingencyPlanner{}.plan(req, backend, cfg.planner_cfg);
  SANDO_CHECK_STATUS(plan.status, StatusCode::kOk);
  const TruckTrajectory2D safe_external = plan.selected_trajectory;
  SANDO_CHECK(safe_external.isValid());

  // (a) 安全外部轨迹：原样透传且影子复验通过、不干预。
  RuntimeCycleInput in_safe;
  in_safe.cycle_seq = 10;
  in_safe.plan_request = req;
  in_safe.has_external_live_trajectory = true;
  in_safe.external_live_trajectory = safe_external;
  const RuntimeCycleOutput out_safe = gate.step(in_safe, backend);
  SANDO_CHECK(out_safe.action == GateAction::kShadowPassThrough);
  SANDO_CHECK(out_safe.audit_record.shadow.has_external_trajectory);
  SANDO_CHECK(out_safe.audit_record.shadow.external_valid);
  SANDO_CHECK(!out_safe.audit_record.shadow.would_intervene);
  checkTrajectoryMatches(out_safe.output_trajectory, safe_external);
  SANDO_CHECK(out_safe.audit_jsonl.find("\"external_valid\":true") != std::string::npos);
  SANDO_CHECK(out_safe.audit_jsonl.find("\"would_intervene\":false") != std::string::npos);

  // (b) 不安全外部轨迹：路径上出现静态障碍物，影子模式仍原样透传，但标记应干预。
  RuntimeCycleInput in_unsafe;
  in_unsafe.cycle_seq = 11;
  in_unsafe.plan_request = req;
  in_unsafe.plan_request.static_obstacles = {makeStaticBox(93, 30.0, 0.0, 2.5, 1.2)};
  in_unsafe.has_external_live_trajectory = true;
  in_unsafe.external_live_trajectory = safe_external;
  const RuntimeCycleOutput out_unsafe = gate.step(in_unsafe, backend);
  SANDO_CHECK(out_unsafe.action == GateAction::kShadowPassThrough);
  SANDO_CHECK(out_unsafe.audit_record.shadow.has_external_trajectory);
  SANDO_CHECK(!out_unsafe.audit_record.shadow.external_valid);
  SANDO_CHECK(out_unsafe.audit_record.shadow.would_intervene);
  SANDO_CHECK(out_unsafe.audit_record.shadow.external_validation_report.status !=
              StatusCode::kOk);
  checkTrajectoryMatches(out_unsafe.output_trajectory, safe_external);
  SANDO_CHECK(out_unsafe.audit_jsonl.find("\"external_valid\":false") != std::string::npos);
  SANDO_CHECK(out_unsafe.audit_jsonl.find("\"would_intervene\":true") != std::string::npos);
}

// 5. 影子模式外部轨迹起点不连续与预测基础状态过期均触发 would_intervene = true。
SANDO_TEST(runtime_safety_gate, shadow_mode_flags_discontinuity_and_stale_prediction) {
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = twoLaneBranches();
  const TimeLayerGrid grid = gridFromTo(0.0, 5.0);
  ContingencyPlanRequest req = makeRequest(straightState(0.0, 12.0), ref, branches, grid);

  RuntimeSafetyGateConfig cfg = baseGateConfig(12.0);
  cfg.mode = SafetyGateMode::kShadowMonitor;
  RuntimeSafetyGate gate(cfg);
  KinematicTruckReferenceBackend backend;

  const ContingencyPlanResult plan = ContingencyPlanner{}.plan(req, backend, cfg.planner_cfg);
  SANDO_CHECK_STATUS(plan.status, StatusCode::kOk);
  const TruckTrajectory2D safe_external = plan.selected_trajectory;

  // (a) 外部轨迹起点偏离 initial_state 2.0 m（超过 previous_state_pos_tol_m = 0.25）。
  TruckTrajectory2D shifted = safe_external;
  for (auto& pt : shifted.points) {
    pt.state.x += 2.0;
  }
  RuntimeCycleInput in_shift;
  in_shift.cycle_seq = 20;
  in_shift.plan_request = req;
  in_shift.has_external_live_trajectory = true;
  in_shift.external_live_trajectory = shifted;
  const RuntimeCycleOutput out_shift = gate.step(in_shift, backend);
  SANDO_CHECK(out_shift.action == GateAction::kShadowPassThrough);
  SANDO_CHECK(out_shift.audit_record.shadow.has_external_trajectory);
  SANDO_CHECK(!out_shift.audit_record.shadow.external_valid);
  SANDO_CHECK(out_shift.audit_record.shadow.would_intervene);
  checkTrajectoryMatches(out_shift.output_trajectory, shifted);

  // (b) 障碍物基础状态过期（state_age = 1.0 s > max_state_stale_sec = 0.5 s）。
  const std::vector<double> times{0.0, 1.0, 2.0, 3.0, 4.0};
  std::vector<PredictedWaypoint2D> wps;
  for (double t : times) {
    wps.push_back(makeWaypoint(t, 40.0 + 2.0 * t, 0.0));
  }
  const PredictedMode2D mode = makeMode(0, "slow_keep", 1.0, wps);
  const ActorPrediction2D stale_actor = makeActor(17, 40.0, 0.0, 2.0, {mode}, -1.0);

  RuntimeCycleInput in_stale;
  in_stale.cycle_seq = 21;
  in_stale.plan_request = req;
  in_stale.plan_request.prediction_set.t_ref_sec = 0.0;
  in_stale.plan_request.prediction_set.actors = {stale_actor};
  SANDO_CHECK(in_stale.plan_request.prediction_set.isValid());
  in_stale.has_external_live_trajectory = true;
  in_stale.external_live_trajectory = safe_external;
  const RuntimeCycleOutput out_stale = gate.step(in_stale, backend);
  SANDO_CHECK(out_stale.action == GateAction::kShadowPassThrough);
  SANDO_CHECK(out_stale.fault_code == GateFaultCode::kStalePrediction);
  SANDO_CHECK(out_stale.audit_record.shadow.has_external_trajectory);
  SANDO_CHECK(!out_stale.audit_record.shadow.external_valid);
  SANDO_CHECK(out_stale.audit_record.shadow.would_intervene);
  SANDO_CHECK(out_stale.audit_record.shadow.external_validation_report.status ==
              StatusCode::kStalePrediction);
  checkTrajectoryMatches(out_stale.output_trajectory, safe_external);
}

// 6. JSONL 转义/非有限数边界、updateConfig 非法配置保护、非法配置 step 与 resetState 防御。
SANDO_TEST(runtime_safety_gate, jsonl_serialization_edges_and_config_state_guards) {
  // (a) 审计序列化边界：特殊字符正确转义、单行、NaN/Inf 输出为 null。
  RuntimeAuditRecord record;
  record.cycle_seq = 42;
  record.t_ref_sec = std::numeric_limits<double>::quiet_NaN();
  record.timing.plan_ms = std::numeric_limits<double>::infinity();
  record.timing.gate_check_ms = -std::numeric_limits<double>::infinity();
  record.timing.total_ms = std::numeric_limits<double>::quiet_NaN();
  record.output_validation_report.max_kinematic_residual =
      std::numeric_limits<double>::quiet_NaN();
  record.diagnostic = "diag \"quoted\" \\ slash\nnewline";

  const std::string line = sando_core::toAuditJsonLine(record);
  SANDO_CHECK(line.front() == '{');
  SANDO_CHECK(line.back() == '}');
  SANDO_CHECK(line.find('\n') == std::string::npos);
  SANDO_CHECK(line.find('\r') == std::string::npos);
  SANDO_CHECK(line.find("\"t_ref_sec\":null") != std::string::npos);
  SANDO_CHECK(line.find("\"plan_ms\":null") != std::string::npos);
  SANDO_CHECK(line.find("\"gate_check_ms\":null") != std::string::npos);
  SANDO_CHECK(line.find("\"total_ms\":null") != std::string::npos);
  SANDO_CHECK(line.find("\"max_kinematic_residual\":null") != std::string::npos);
  SANDO_CHECK(line.find("\"diagnostic\":\"diag \\\"quoted\\\" \\\\ slash\\nnewline\"") !=
              std::string::npos);

  // (b) updateConfig 拒绝非法配置且不破坏原有合法配置。
  RuntimeSafetyGate gate(baseGateConfig(12.0));
  const RuntimeSafetyGateConfig original = gate.config();
  SANDO_CHECK(original.isValid());

  RuntimeSafetyGateConfig bad_budget = original;
  bad_budget.hard_cycle_budget_ms = 0.0;
  SANDO_CHECK(!bad_budget.isValid());
  SANDO_CHECK_STATUS(gate.updateConfig(bad_budget), StatusCode::kInvalidConfig);
  SANDO_CHECK_NEAR(gate.config().hard_cycle_budget_ms, original.hard_cycle_budget_ms, 0.0);

  RuntimeSafetyGateConfig bad_latch = original;
  bad_latch.max_consecutive_faults_before_mrm_latch = 0;
  SANDO_CHECK(!bad_latch.isValid());
  SANDO_CHECK_STATUS(gate.updateConfig(bad_latch), StatusCode::kInvalidConfig);
  SANDO_CHECK_EQ(gate.config().max_consecutive_faults_before_mrm_latch,
                 original.max_consecutive_faults_before_mrm_latch);

  // (c) 非法配置构造的 gate 调用 step：返回 kInvalidConfig + kTriggerEmergencyBrake。
  const ReferenceLine2D ref = makeRef(straightRefWaypoints(), 6.0, 4.0);
  const std::vector<RoadTopologyBranch> branches = singleMainBranch();
  RuntimeSafetyGate bad_gate(bad_budget);
  KinematicTruckReferenceBackend backend;
  RuntimeCycleInput input;
  input.cycle_seq = 7;
  input.plan_request =
      makeRequest(straightState(0.0, 12.0), ref, branches, gridFromTo(0.0, 5.0));
  const RuntimeCycleOutput bad_out = bad_gate.step(input, backend);
  SANDO_CHECK_STATUS(bad_out.status, StatusCode::kInvalidConfig);
  SANDO_CHECK(bad_out.action == GateAction::kTriggerEmergencyBrake);
  SANDO_CHECK(bad_out.fault_code == GateFaultCode::kInvalidInput);
  SANDO_CHECK(bad_out.audit_jsonl.find("kInvalidConfig") != std::string::npos);

  // (d) resetState 清空已提交轨迹、连续计数、MRM 锁存与延迟样本。
  RuntimeCycleInput ok_input;
  ok_input.cycle_seq = 8;
  ok_input.plan_request =
      makeRequest(straightState(0.0, 12.0), ref, branches, gridFromTo(0.0, 5.0));
  const RuntimeCycleOutput ok_out = gate.step(ok_input, backend);
  SANDO_CHECK(ok_out.action == GateAction::kAcceptPlannedTrajectory);
  SANDO_CHECK(gate.hasCommittedTrajectory());
  SANDO_CHECK(gate.latencySummary().sample_count == 1);
  gate.resetState();
  SANDO_CHECK(!gate.hasCommittedTrajectory());
  SANDO_CHECK_EQ(gate.consecutiveFaultCycles(), 0);
  SANDO_CHECK_EQ(gate.consecutiveHoldCycles(), 0);
  SANDO_CHECK(!gate.isMrmLatched());
  SANDO_CHECK_EQ(gate.latencySummary().sample_count, static_cast<size_t>(0));
}

SANDO_TEST_MAIN()
