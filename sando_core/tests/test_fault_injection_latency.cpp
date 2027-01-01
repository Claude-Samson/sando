#include <Eigen/Core>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/runtime_safety_gate.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/truck_validator.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ActorPrediction2D;
using sando_core::ConvexPolygon2D;
using sando_core::ContingencyPlanRequest;
using sando_core::ContingencyStrategy;
using sando_core::GateAction;
using sando_core::GateFaultCode;
using sando_core::ITruckTrajectoryBackend;
using sando_core::KinematicTruckReferenceBackend;
using sando_core::LatencyStatsTracker;
using sando_core::LatencySummary;
using sando_core::PredictedMode2D;
using sando_core::PredictedWaypoint2D;
using sando_core::ReferenceLine2D;
using sando_core::RoadTopologyBranch;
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
using sando_core::TruckSafetyValidator;
using sando_core::TruckState2D;
using sando_core::TruckTrajectory2D;

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

TruckControl2D control(double accel, double steer_rate) {
  TruckControl2D c;
  c.accel_mps2 = accel;
  c.steer_rate_radps = steer_rate;
  return c;
}

TruckState2D straightState(double v) {
  TruckState2D s;
  s.x = 0.0;
  s.y = 0.0;
  s.psi = 0.0;
  s.v = v;
  s.delta = 0.0;
  s.psi_t = 0.0;
  return s;
}

ReferenceLine2D makeStraightRef(double left_w, double right_w) {
  ReferenceLine2D ref;
  const std::vector<Eigen::Vector2d> wps{V2(-40.0, 0.0), V2(0.0, 0.0),   V2(40.0, 0.0),
                                         V2(80.0, 0.0),  V2(120.0, 0.0), V2(160.0, 0.0)};
  const std::vector<double> lw(wps.size(), left_w);
  const std::vector<double> rw(wps.size(), right_w);
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(wps, lw, rw, ref), StatusCode::kOk);
  SANDO_CHECK(ref.isValid());
  return ref;
}

RoadTopologyBranch makeBranch(const std::vector<Eigen::Vector2d>& wps, int id,
                              const std::string& label) {
  RoadTopologyBranch b;
  b.branch_id = id;
  b.label = label;
  b.waypoints = wps;
  return b;
}

TimeLayerGrid makeGrid(const std::vector<double>& ends) {
  TimeLayerGrid g;
  g.t_ref_sec = 0.0;
  g.t_start_sec = 0.0;
  g.layer_end_sec = ends;
  return g;
}

PredictedMode2D makeLinearMode(int id, const std::string& label, double prob, double x0, double y0,
                               double vx) {
  PredictedMode2D m;
  m.mode_id = id;
  m.label = label;
  m.probability = prob;
  m.covariance_calibrated = true;
  m.chi2_scale_sigma = 3.408;
  for (int k = 0; k <= 4; ++k) {
    PredictedWaypoint2D wp;
    wp.t_sec = static_cast<double>(k);
    wp.pos = V2(x0 + vx * static_cast<double>(k), y0);
    wp.heading_rad = 0.0;
    wp.cov_2x2 = Eigen::Matrix2d::Identity() * 0.04;
    m.waypoints.push_back(wp);
  }
  return m;
}

ActorPrediction2D makeActor(int track_id, double x0, double y0, double vx,
                            const std::vector<PredictedMode2D>& modes, double state_stamp = 0.0,
                            bool occluded = false) {
  ActorPrediction2D a;
  a.track_id = track_id;
  a.actor_class = sando_core::ActorClass::kVehicle;
  a.state_stamp_sec = state_stamp;
  a.prediction_stamp_sec = 0.0;
  a.center_m = V2(x0, y0);
  a.heading_rad = 0.0;
  a.vel_mps = V2(vx, 0.0);
  a.half_length_m = 2.4;
  a.half_width_m = 1.0;
  a.confidence = occluded ? 0.1 : 0.95;
  a.track_age_sec = 1.5;
  a.is_occluded = occluded;
  a.fallback_v_lon_max_mps = 6.0;
  a.fallback_v_lat_max_mps = 0.5;
  a.fallback_a_lon_max_mps2 = 2.0;
  a.fallback_a_lat_max_mps2 = 0.5;
  a.modes = modes;
  return a;
}

RuntimeSafetyGateConfig baseGateConfig(double cruise_mps, double budget_ms) {
  RuntimeSafetyGateConfig cfg;
  cfg.mode = SafetyGateMode::kActiveEnforcement;
  cfg.hard_cycle_budget_ms = budget_ms;
  cfg.allow_validated_previous_hold = false;
  cfg.max_consecutive_faults_before_mrm_latch = 1000000;
  cfg.planner_cfg.dt_sec = 0.1;
  cfg.planner_cfg.cruise_speed_mps = cruise_mps;
  cfg.planner_cfg.corridor_cfg.local_lon_margin_m = 15.0;
  cfg.planner_cfg.corridor_cfg.local_lat_margin_m = 6.0;
  return cfg;
}

RuntimeCycleInput makeCycleInput(double v, double left_w, double right_w,
                                 const std::vector<double>& grid_ends,
                                 const std::vector<Eigen::Vector2d>& branch_wps) {
  RuntimeCycleInput in;
  in.plan_request.initial_state = straightState(v);
  in.plan_request.initial_control = control(0.0, 0.0);
  in.plan_request.truck_params = TruckParameters::default49tSemiTrailer();
  in.plan_request.dynamic_limits = TruckDynamicLimits::default49tHighwayUrban();
  in.plan_request.ref_line = makeStraightRef(left_w, right_w);
  in.plan_request.branches = {makeBranch(branch_wps, 0, "main")};
  in.plan_request.time_grid = makeGrid(grid_ends);
  return in;
}

StaticRoadObstacle2D makeBoxObstacle(int id, double x, double y, double half_length_m,
                                     double half_width_m) {
  StaticRoadObstacle2D obs;
  obs.id = id;
  obs.polygon = ConvexPolygon2D::fromOrientedBox(V2(x, y), 0.0, half_length_m, half_width_m);
  return obs;
}

class ThrowingBackend final : public ITruckTrajectoryBackend {
 public:
  enum class Mode { kStdRuntimeError, kThrowInt };

  explicit ThrowingBackend(Mode mode) : mode_(mode) {}

  std::string name() const override { return "mock_throwing"; }

  StatusCode plan(const TruckPlanRequest&, TruckPlanResult& out_result) override {
    out_result = TruckPlanResult{};
    out_result.backend_name = name();
    if (mode_ == Mode::kStdRuntimeError) {
      throw std::runtime_error("solver internal crash");
    }
    throw 42;
  }

  void requestAbort() override {}
  void resetAbort() override {}
  bool isAbortRequested() const override { return false; }

 private:
  Mode mode_;
};

class SlowBackend final : public ITruckTrajectoryBackend {
 public:
  std::string name() const override { return "mock_slow"; }

  StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) override {
    std::this_thread::sleep_for(std::chrono::milliseconds(15));
    return inner_.plan(request, out_result);
  }

  void requestAbort() override { abort_requested_.store(true, std::memory_order_release); }
  void resetAbort() override { abort_requested_.store(false, std::memory_order_release); }
  bool isAbortRequested() const override {
    return abort_requested_.load(std::memory_order_acquire);
  }

 private:
  KinematicTruckReferenceBackend inner_;
  std::atomic<bool> abort_requested_{false};
};

struct EndToEndScenario {
  RuntimeCycleInput input;
  RuntimeSafetyGateConfig gate_cfg;
};

std::vector<EndToEndScenario> buildEndToEndScenarios(double budget_ms) {
  std::vector<EndToEndScenario> list;
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();

  // 1. 高速双车道畅通巡航 (60 km/h)
  {
    EndToEndScenario s;
    s.gate_cfg = baseGateConfig(16.67, budget_ms);
    s.input.plan_request.initial_state = straightState(16.67);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(6.0, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main"),
                                     makeBranch({V2(-30.0, 4.0), V2(140.0, 4.0)}, 1, "left")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    list.push_back(std::move(s));
  }

  // 2. 前车多模态急刹切入 -> 减速让行/停车
  {
    EndToEndScenario s;
    s.gate_cfg = baseGateConfig(12.0, budget_ms);
    s.input.plan_request.initial_state = straightState(12.0);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(2.5, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(60.0, 0.0)}, 0, "main")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    s.input.plan_request.prediction_set.t_ref_sec = 0.0;
    s.input.plan_request.prediction_set.actors = {
        makeActor(7, 48.0, 0.0, 2.0,
                  {makeLinearMode(0, "slow", 0.7, 48.0, 0.0, 2.0),
                   makeLinearMode(1, "brake", 0.3, 45.5, 0.0, 0.0)})};
    list.push_back(std::move(s));
  }

  // 3. 主车道受阻 -> 49 t 牵引半挂左换道绕行
  {
    EndToEndScenario s;
    s.gate_cfg = baseGateConfig(16.0, budget_ms);
    s.input.plan_request.initial_state = straightState(16.0);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(6.0, 2.5);
    s.input.plan_request.branches = {
        makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main"),
        makeBranch({V2(-30.0, 0.0), V2(0.0, 0.0), V2(10.0, 0.0), V2(30.0, 4.0), V2(55.0, 4.0),
                    V2(90.0, 4.0), V2(140.0, 4.0)},
                   1, "left")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    s.input.plan_request.static_obstacles = {makeBoxObstacle(11, 50.0, 0.0, 2.5, 1.2)};
    list.push_back(std::move(s));
  }

  return list;
}

}  // namespace

// 1. LatencyStatsTracker 精确最近秩 P50/P95/P99/Max 与超预算计数、边界输入处理。
SANDO_TEST(fault_injection_latency, latency_stats_exact_nearest_rank_and_budget) {
  LatencyStatsTracker tracker(90.0);
  for (int i = 100; i >= 1; --i) {
    tracker.record(static_cast<double>(i));
  }
  const LatencySummary s = tracker.summarize();
  SANDO_CHECK(s.sample_count == 100u);
  SANDO_CHECK_NEAR(s.min_ms, 1.0, 1e-12);
  SANDO_CHECK_NEAR(s.mean_ms, 50.5, 1e-12);
  SANDO_CHECK_NEAR(s.p50_ms, 50.0, 1e-12);
  SANDO_CHECK_NEAR(s.p95_ms, 95.0, 1e-12);
  SANDO_CHECK_NEAR(s.p99_ms, 99.0, 1e-12);
  SANDO_CHECK_NEAR(s.max_ms, 100.0, 1e-12);
  SANDO_CHECK(s.budget_exceeded_count == 10u);

  // 边界：空统计返回全 0
  LatencyStatsTracker empty_tracker(90.0);
  const LatencySummary empty = empty_tracker.summarize();
  SANDO_CHECK(empty.sample_count == 0u);
  SANDO_CHECK(empty.budget_exceeded_count == 0u);
  SANDO_CHECK_NEAR(empty.min_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(empty.mean_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(empty.p50_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(empty.p95_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(empty.p99_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(empty.max_ms, 0.0, 1e-12);

  // 边界：单样本全分位数为该样本
  LatencyStatsTracker single_tracker(90.0);
  single_tracker.record(7.5);
  const LatencySummary single = single_tracker.summarize();
  SANDO_CHECK(single.sample_count == 1u);
  SANDO_CHECK_NEAR(single.min_ms, 7.5, 1e-12);
  SANDO_CHECK_NEAR(single.mean_ms, 7.5, 1e-12);
  SANDO_CHECK_NEAR(single.p50_ms, 7.5, 1e-12);
  SANDO_CHECK_NEAR(single.p95_ms, 7.5, 1e-12);
  SANDO_CHECK_NEAR(single.p99_ms, 7.5, 1e-12);
  SANDO_CHECK_NEAR(single.max_ms, 7.5, 1e-12);

  // 边界：NaN/Inf 样本被忽略，不污染统计
  LatencyStatsTracker nan_tracker(90.0);
  nan_tracker.record(std::numeric_limits<double>::quiet_NaN());
  nan_tracker.record(std::numeric_limits<double>::infinity());
  nan_tracker.record(-std::numeric_limits<double>::infinity());
  nan_tracker.record(3.0);
  const LatencySummary nan_summary = nan_tracker.summarize();
  SANDO_CHECK(nan_summary.sample_count == 1u);
  SANDO_CHECK_NEAR(nan_summary.min_ms, 3.0, 1e-12);
  SANDO_CHECK_NEAR(nan_summary.p50_ms, 3.0, 1e-12);
  SANDO_CHECK_NEAR(nan_summary.p99_ms, 3.0, 1e-12);
  SANDO_CHECK_NEAR(nan_summary.max_ms, 3.0, 1e-12);

  // 边界：负值截零
  LatencyStatsTracker neg_tracker(90.0);
  neg_tracker.record(-5.0);
  neg_tracker.record(10.0);
  const LatencySummary neg = neg_tracker.summarize();
  SANDO_CHECK(neg.sample_count == 2u);
  SANDO_CHECK_NEAR(neg.min_ms, 0.0, 1e-12);
  SANDO_CHECK_NEAR(neg.mean_ms, 5.0, 1e-12);
  SANDO_CHECK_NEAR(neg.max_ms, 10.0, 1e-12);

  // 重设预算后重算超预算计数；reset 清零
  tracker.setHardBudgetMs(95.0);
  const LatencySummary rebudgeted = tracker.summarize();
  SANDO_CHECK(rebudgeted.sample_count == 100u);
  SANDO_CHECK(rebudgeted.budget_exceeded_count == 5u);
  tracker.reset();
  const LatencySummary reset_summary = tracker.summarize();
  SANDO_CHECK(reset_summary.sample_count == 0u);
  SANDO_CHECK(reset_summary.budget_exceeded_count == 0u);
  SANDO_CHECK_NEAR(reset_summary.max_ms, 0.0, 1e-12);
}

// 2. 故障注入 (a)：外部后端抛出 C++ 异常（标准与非标准），门禁捕获并输出已认证 MRM。
SANDO_TEST(fault_injection_latency, backend_exception_triggers_certified_mrm) {
  const RuntimeCycleInput input = makeCycleInput(
      14.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, {V2(-30.0, 0.0), V2(140.0, 0.0)});

  for (const ThrowingBackend::Mode mode :
       {ThrowingBackend::Mode::kStdRuntimeError, ThrowingBackend::Mode::kThrowInt}) {
    RuntimeSafetyGate gate(baseGateConfig(14.0, 100.0));
    ThrowingBackend backend(mode);
    const RuntimeCycleOutput out = gate.step(input, backend);

    SANDO_CHECK(out.action == GateAction::kTriggerCertifiedMrmStop);
    SANDO_CHECK(out.fault_code == GateFaultCode::kBackendFailure);
    SANDO_CHECK(out.output_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(out.audit_record.used_mrm_fallback);
    SANDO_CHECK(out.audit_record.mrm_fully_certified);
    SANDO_CHECK(out.output_trajectory.isValid());
    SANDO_CHECK(out.audit_record.diagnostic.find(
                    mode == ThrowingBackend::Mode::kStdRuntimeError ? "solver internal crash"
                                                                    : "unknown exception") !=
                std::string::npos);

    TruckSafetyValidator validator;
    const auto report = validator.validateKinematicsAndDynamics(
        out.output_trajectory, input.plan_request.truck_params,
        input.plan_request.dynamic_limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  }
}

// 3. 故障注入 (b)：单周期硬超时预算拦截迟到轨迹并调用 requestAbort()。
SANDO_TEST(fault_injection_latency, cycle_budget_exceeded_aborts_and_switches_to_mrm) {
  RuntimeSafetyGateConfig cfg = baseGateConfig(14.0, 5.0);
  cfg.allow_validated_previous_hold = false;
  RuntimeSafetyGate gate(cfg);
  SlowBackend backend;
  const RuntimeCycleInput input = makeCycleInput(
      14.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, {V2(-30.0, 0.0), V2(140.0, 0.0)});

  const RuntimeCycleOutput out = gate.step(input, backend);

  SANDO_CHECK(out.audit_record.timing.budget_exceeded);
  SANDO_CHECK(out.audit_record.timing.plan_ms > 5.0);
  SANDO_CHECK(out.fault_code == GateFaultCode::kCycleBudgetExceeded);
  SANDO_CHECK(backend.isAbortRequested());
  SANDO_CHECK(out.output_strategy == ContingencyStrategy::kMrmControlledStop);
  SANDO_CHECK(out.audit_record.used_mrm_fallback);
  SANDO_CHECK(gate.latencySummary().budget_exceeded_count >= 1u);

  // 后端声称 kOk 的迟到巡航轨迹被拒绝，输出为已认证 MRM 停车轨迹。
  SANDO_CHECK(out.planner_result.selected_trajectory.isValid());
  SANDO_CHECK(out.planner_result.selected_trajectory.points.back().state.v > 5.0);
  SANDO_CHECK(out.output_trajectory.isValid());
  SANDO_CHECK(out.output_trajectory.points.back().state.v < 1.0);
  SANDO_CHECK(out.output_trajectory.points.back().state.v <
              out.planner_result.selected_trajectory.points.back().state.v - 5.0);
}

// 4. 故障注入 (c)：输入异常（NaN 初始状态 / 空 branches）与感知基础状态过期（kStalePrediction）。
SANDO_TEST(fault_injection_latency, invalid_input_and_stale_prediction_faults) {
  KinematicTruckReferenceBackend backend;

  // (1) initial_state.x = NaN：无合法初始状态可前推，输出轨迹为空。
  {
    RuntimeSafetyGate gate(baseGateConfig(14.0, 100.0));
    RuntimeCycleInput input = makeCycleInput(
        14.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, {V2(-30.0, 0.0), V2(140.0, 0.0)});
    input.plan_request.initial_state.x = std::numeric_limits<double>::quiet_NaN();
    const RuntimeCycleOutput out = gate.step(input, backend);
    SANDO_CHECK(out.fault_code == GateFaultCode::kInvalidInput);
    SANDO_CHECK(out.action == GateAction::kTriggerEmergencyBrake);
    SANDO_CHECK_STATUS(out.status, StatusCode::kInvalidInput);
    SANDO_CHECK(out.output_trajectory.points.empty());
  }

  // (2) initial_state 合法但 branches 为空：仍沿参考线生成动力学可行最小风险制动轨迹。
  {
    RuntimeSafetyGate gate(baseGateConfig(14.0, 100.0));
    RuntimeCycleInput input = makeCycleInput(
        14.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, {V2(-30.0, 0.0), V2(140.0, 0.0)});
    input.plan_request.branches.clear();
    const RuntimeCycleOutput out = gate.step(input, backend);
    SANDO_CHECK(out.fault_code == GateFaultCode::kInvalidInput);
    SANDO_CHECK(out.action == GateAction::kTriggerEmergencyBrake);
    SANDO_CHECK_STATUS(out.status, StatusCode::kInvalidInput);
    SANDO_CHECK(out.output_trajectory.isValid());
    SANDO_CHECK(out.output_trajectory.points.back().state.v < 1.0);
  }

  // (3) state_stamp_sec 过期：禁止沿用此前已提交旧轨迹。
  {
    RuntimeSafetyGateConfig cfg = baseGateConfig(12.0, 100.0);
    cfg.allow_validated_previous_hold = true;
    RuntimeSafetyGate gate(cfg);
    RuntimeCycleInput input = makeCycleInput(
        12.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0}, {V2(-30.0, 0.0), V2(140.0, 0.0)});

    const RuntimeCycleOutput first = gate.step(input, backend);
    SANDO_CHECK(first.action == GateAction::kAcceptPlannedTrajectory);
    SANDO_CHECK(first.fault_code == GateFaultCode::kNone);
    SANDO_CHECK(gate.hasCommittedTrajectory());

    RuntimeCycleInput stale = input;
    stale.cycle_seq = 1;
    stale.plan_request.prediction_set.t_ref_sec = 0.0;
    stale.plan_request.prediction_set.actors = {
        makeActor(21, 50.0, 0.0, 5.0,
                  {makeLinearMode(0, "stale", 1.0, 50.0, 0.0, 5.0)}, -1.5)};
    const RuntimeCycleOutput out = gate.step(stale, backend);
    SANDO_CHECK(out.fault_code == GateFaultCode::kStalePrediction);
    SANDO_CHECK(out.action == GateAction::kTriggerEmergencyBrake);
    SANDO_CHECK_STATUS(out.status, StatusCode::kStalePrediction);
    SANDO_CHECK(out.output_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(!out.audit_record.reused_previous_trajectory);
  }
}

// 5. 故障注入 (d)：走廊不可行但可安全停稳 vs 贴脸不可避障碍。
SANDO_TEST(fault_injection_latency, corridor_infeasible_mrm_vs_unavoidable_collision) {
  KinematicTruckReferenceBackend backend;
  TruckSafetyValidator validator;

  // (1) 主车道 x = 60 m 阻塞障碍、初速 10 m/s、6 s 时域 -> 可安全停稳并认证 MRM。
  {
    RuntimeSafetyGate gate(baseGateConfig(10.0, 100.0));
    RuntimeCycleInput input = makeCycleInput(
        10.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0, 5.0, 6.0}, {V2(0.0, 0.0), V2(120.0, 0.0)});
    input.plan_request.static_obstacles = {makeBoxObstacle(11, 60.0, 0.0, 2.5, 1.2)};
    const RuntimeCycleOutput out = gate.step(input, backend);
    SANDO_CHECK(out.action == GateAction::kTriggerCertifiedMrmStop);
    SANDO_CHECK(out.audit_record.mrm_fully_certified);
    SANDO_CHECK_STATUS(out.status, StatusCode::kOk);
    SANDO_CHECK(out.output_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(out.output_trajectory.isValid());
    SANDO_CHECK(out.output_trajectory.points.back().state.v <= 1e-3);
  }

  // (2) 障碍紧贴 x = 12 m、初速 18 m/s -> 不可避碰撞，输出动力学可行最小风险制动轨迹。
  {
    RuntimeSafetyGate gate(baseGateConfig(18.0, 100.0));
    RuntimeCycleInput input = makeCycleInput(18.0, 6.0, 2.5, {1.0, 2.0, 3.0, 4.0},
                                             {V2(0.0, 0.0), V2(120.0, 0.0)});
    input.plan_request.static_obstacles = {makeBoxObstacle(12, 12.0, 0.0, 2.5, 1.2)};
    const RuntimeCycleOutput out = gate.step(input, backend);
    SANDO_CHECK(out.fault_code == GateFaultCode::kUnavoidableCollisionRisk);
    SANDO_CHECK(out.action == GateAction::kTriggerEmergencyBrake);
    SANDO_CHECK(!out.audit_record.mrm_fully_certified);
    SANDO_CHECK_STATUS(out.status, StatusCode::kSolverInfeasible);
    SANDO_CHECK(out.output_strategy == ContingencyStrategy::kMrmControlledStop);
    SANDO_CHECK(out.output_trajectory.isValid());
    const auto report = validator.validateKinematicsAndDynamics(
        out.output_trajectory, input.plan_request.truck_params,
        input.plan_request.dynamic_limits, true);
    SANDO_CHECK_STATUS(report.status, StatusCode::kOk);
  }
}

// 6. 端到端 20 拍多场景延迟统计与确定性验证。
SANDO_TEST(fault_injection_latency, end_to_end_20_cycles_latency_and_determinism) {
  const std::vector<EndToEndScenario> scenarios = buildEndToEndScenarios(100.0);
  RuntimeSafetyGate gate(scenarios.front().gate_cfg);
  KinematicTruckReferenceBackend backend;

  for (int i = 0; i < 20; ++i) {
    const EndToEndScenario& sc = scenarios[static_cast<size_t>(i % scenarios.size())];
    SANDO_CHECK_STATUS(gate.updateConfig(sc.gate_cfg), StatusCode::kOk);
    RuntimeCycleInput input = sc.input;
    input.cycle_seq = static_cast<uint64_t>(i);
    const RuntimeCycleOutput out = gate.step(input, backend);

    SANDO_CHECK(out.action == GateAction::kAcceptPlannedTrajectory);
    SANDO_CHECK(out.fault_code == GateFaultCode::kNone);
    SANDO_CHECK_STATUS(out.status, StatusCode::kOk);
    SANDO_CHECK(!out.audit_jsonl.empty());
    SANDO_CHECK(out.audit_jsonl.find('\n') == std::string::npos);
    SANDO_CHECK(out.audit_jsonl.find('\r') == std::string::npos);
  }

  const LatencySummary summary = gate.latencySummary();
  SANDO_CHECK(summary.sample_count == 20u);
  SANDO_CHECK(summary.min_ms > 0.0);
  SANDO_CHECK(summary.min_ms <= summary.p50_ms);
  SANDO_CHECK(summary.p50_ms <= summary.p95_ms);
  SANDO_CHECK(summary.p95_ms <= summary.p99_ms);
  SANDO_CHECK(summary.p99_ms <= summary.max_ms);
  SANDO_CHECK(summary.p99_ms < 50.0);
}

SANDO_TEST_MAIN()
