#include <Eigen/Core>

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "sando_core/contingency_planner.hpp"
#include "sando_core/runtime_safety_gate.hpp"

namespace {

using namespace sando_core;

Eigen::Vector2d V2(double x, double y) { return Eigen::Vector2d(x, y); }

ReferenceLine2D makeStraightRef(double left_w, double right_w) {
  ReferenceLine2D ref;
  std::vector<Eigen::Vector2d> wps{V2(-40.0, 0.0), V2(0.0, 0.0),   V2(40.0, 0.0),
                                   V2(80.0, 0.0),  V2(120.0, 0.0), V2(160.0, 0.0)};
  std::vector<double> lw(wps.size(), left_w);
  std::vector<double> rw(wps.size(), right_w);
  ReferenceLine2D::fromWaypoints(wps, lw, rw, ref);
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
  a.actor_class = ActorClass::kVehicle;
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

class FaultyTimeoutBackend final : public ITruckTrajectoryBackend {
 public:
  std::string name() const override { return "fault_injection_timeout"; }
  StatusCode plan(const TruckPlanRequest&, TruckPlanResult& out) override {
    out = TruckPlanResult{};
    out.backend_name = name();
    out.status = StatusCode::kSolverTimeout;
    out.diagnostic = "injected solver timeout";
    return StatusCode::kSolverTimeout;
  }
  void requestAbort() override {}
  void resetAbort() override {}
  bool isAbortRequested() const override { return false; }
};

struct BenchmarkScenario {
  std::string name;
  RuntimeCycleInput input;
  RuntimeSafetyGateConfig gate_cfg;
  bool use_faulty_backend{false};
  GateAction expected_action{GateAction::kAcceptPlannedTrajectory};
};

RuntimeSafetyGateConfig defaultGateCfg(double cruise_mps, double budget_ms) {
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

std::vector<BenchmarkScenario> buildScenarios(double budget_ms) {
  std::vector<BenchmarkScenario> list;
  const TruckParameters params = TruckParameters::default49tSemiTrailer();
  const TruckDynamicLimits limits = TruckDynamicLimits::default49tHighwayUrban();

  // 1. 高速双车道畅通巡航 (60 km/h)
  {
    BenchmarkScenario s;
    s.name = "highway_cruise_60kph";
    s.gate_cfg = defaultGateCfg(16.67, budget_ms);
    s.input.plan_request.initial_state = straightState(16.67);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(6.0, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main"),
                                     makeBranch({V2(-30.0, 4.0), V2(140.0, 4.0)}, 1, "left")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    s.expected_action = GateAction::kAcceptPlannedTrajectory;
    list.push_back(std::move(s));
  }

  // 2. 前车多模态急刹切入 -> 减速让行/停车
  {
    BenchmarkScenario s;
    s.name = "cut_in_multimodal_yield";
    s.gate_cfg = defaultGateCfg(12.0, budget_ms);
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
    s.expected_action = GateAction::kAcceptPlannedTrajectory;
    list.push_back(std::move(s));
  }

  // 3. 主车道受阻 -> 49 t 牵引半挂左换道绕行
  {
    BenchmarkScenario s;
    s.name = "blocked_lane_bypass_49t";
    s.gate_cfg = defaultGateCfg(16.0, budget_ms);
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
    StaticRoadObstacle2D obs;
    obs.id = 11;
    obs.polygon = ConvexPolygon2D::fromOrientedBox(V2(50.0, 0.0), 0.0, 2.5, 1.2);
    s.input.plan_request.static_obstacles = {obs};
    s.expected_action = GateAction::kAcceptPlannedTrajectory;
    list.push_back(std::move(s));
  }

  // 4. 遮挡/低置信度障碍物自动退化至动力学可达集兜底
  {
    BenchmarkScenario s;
    s.name = "occluded_track_fallback";
    s.gate_cfg = defaultGateCfg(12.0, budget_ms);
    s.input.plan_request.initial_state = straightState(12.0);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(2.5, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(60.0, 0.0)}, 0, "main")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    s.input.plan_request.prediction_set.t_ref_sec = 0.0;
    s.input.plan_request.prediction_set.actors = {
        makeActor(15, 75.0, 0.0, 1.0, {makeLinearMode(0, "unreliable", 1.0, 75.0, 0.0, 1.0)}, 0.0,
                  true)};
    s.expected_action = GateAction::kAcceptPlannedTrajectory;
    list.push_back(std::move(s));
  }

  // 5. 故障注入：感知基础状态过期 -> 立即触发紧急 MRM
  {
    BenchmarkScenario s;
    s.name = "stale_perception_fault";
    s.gate_cfg = defaultGateCfg(12.0, budget_ms);
    s.input.plan_request.initial_state = straightState(12.0);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(2.5, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0});
    s.input.plan_request.prediction_set.t_ref_sec = 0.0;
    s.input.plan_request.prediction_set.actors = {
        makeActor(21, 50.0, 0.0, 5.0, {makeLinearMode(0, "stale", 1.0, 50.0, 0.0, 5.0)}, -1.5)};
    s.expected_action = GateAction::kTriggerEmergencyBrake;
    list.push_back(std::move(s));
  }

  // 6. 故障注入：外部轨迹优化后端超时 -> 触发已认证 MRM 受控停车
  {
    BenchmarkScenario s;
    s.name = "backend_timeout_fault";
    s.gate_cfg = defaultGateCfg(14.0, budget_ms);
    s.input.plan_request.initial_state = straightState(14.0);
    s.input.plan_request.truck_params = params;
    s.input.plan_request.dynamic_limits = limits;
    s.input.plan_request.ref_line = makeStraightRef(6.0, 2.5);
    s.input.plan_request.branches = {makeBranch({V2(-30.0, 0.0), V2(140.0, 0.0)}, 0, "main")};
    s.input.plan_request.time_grid = makeGrid({1.0, 2.0, 3.0, 4.0, 5.0, 6.0});
    s.use_faulty_backend = true;
    s.expected_action = GateAction::kTriggerCertifiedMrmStop;
    list.push_back(std::move(s));
  }

  return list;
}

}  // namespace

int main(int argc, char** argv) {
  int iterations = 50;
  double budget_ms = 20.0;
  std::string jsonl_path;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--iterations" && i + 1 < argc) {
      iterations = std::max(1, std::atoi(argv[++i]));
    } else if (arg == "--budget-ms" && i + 1 < argc) {
      budget_ms = std::atof(argv[++i]);
      if (budget_ms <= 0.0) {
        std::cerr << "Invalid --budget-ms\n";
        return 2;
      }
    } else if (arg == "--jsonl" && i + 1 < argc) {
      jsonl_path = argv[++i];
    } else if (arg == "--help" || arg == "-h") {
      std::cout << "Usage: sando_core_benchmark [--iterations N] [--budget-ms MS] [--jsonl PATH]\n";
      return 0;
    }
  }

  std::ofstream jsonl_out;
  if (!jsonl_path.empty()) {
    jsonl_out.open(jsonl_path, std::ios::out | std::ios::trunc);
    if (!jsonl_out.is_open()) {
      std::cerr << "Failed to open JSONL output file: " << jsonl_path << "\n";
      return 2;
    }
  }

  const auto scenarios = buildScenarios(budget_ms);
  KinematicTruckReferenceBackend nominal_backend;
  FaultyTimeoutBackend faulty_backend;

  std::cout << "SANDO-Core Phase 7 Runtime Safety Gate Benchmark\n";
  std::cout << "Iterations/scenario: " << iterations << " | Hard budget: " << std::fixed
            << std::setprecision(2) << budget_ms << " ms\n";
  std::cout << std::left << std::setw(26) << "Scenario" << std::right << std::setw(9) << "P50(ms)"
            << std::setw(9) << "P95(ms)" << std::setw(9) << "P99(ms)" << std::setw(9) << "Max(ms)"
            << std::setw(8) << "Over" << "  " << std::left << std::setw(32) << "GateAction"
            << "Result\n";
  std::cout << std::string(108, '-') << "\n";

  bool all_passed = true;
  uint64_t global_seq = 0;

  for (const auto& sc : scenarios) {
    RuntimeSafetyGate gate(sc.gate_cfg);
    ITruckTrajectoryBackend& backend =
        sc.use_faulty_backend ? static_cast<ITruckTrajectoryBackend&>(faulty_backend)
                              : static_cast<ITruckTrajectoryBackend&>(nominal_backend);

    bool action_ok = true;
    GateAction last_action = GateAction::kAcceptPlannedTrajectory;
    for (int it = 0; it < iterations; ++it) {
      RuntimeCycleInput in = sc.input;
      in.cycle_seq = global_seq++;
      const RuntimeCycleOutput out = gate.step(in, backend);
      last_action = out.action;
      if (out.action != sc.expected_action) {
        action_ok = false;
      }
      if (jsonl_out.is_open() && it == 0) {
        jsonl_out << out.audit_jsonl << "\n";
      }
    }

    const LatencySummary stats = gate.latencySummary();
    const bool budget_ok = (stats.p99_ms <= budget_ms);
    const bool sc_ok = action_ok && budget_ok;
    all_passed = all_passed && sc_ok;

    std::cout << std::left << std::setw(26) << sc.name << std::right << std::fixed
              << std::setprecision(3) << std::setw(9) << stats.p50_ms << std::setw(9)
              << stats.p95_ms << std::setw(9) << stats.p99_ms << std::setw(9) << stats.max_ms
              << std::setw(8) << stats.budget_exceeded_count << "  " << std::left << std::setw(32)
              << gateActionToString(last_action) << (sc_ok ? "PASS" : "FAIL") << "\n";
  }

  std::cout << std::string(108, '-') << "\n";
  std::cout << (all_passed ? "BENCHMARK PASSED" : "BENCHMARK FAILED") << "\n";
  return all_passed ? 0 : 1;
}
