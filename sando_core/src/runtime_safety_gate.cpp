#include "sando_core/runtime_safety_gate.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <iomanip>
#include <limits>
#include <numeric>
#include <sstream>
#include <utility>

namespace sando_core {
namespace {

std::string escapeJson(const std::string& input) {
  std::ostringstream oss;
  for (unsigned char uc : input) {
    const char c = static_cast<char>(uc);
    switch (c) {
      case '"':
        oss << "\\\"";
        break;
      case '\\':
        oss << "\\\\";
        break;
      case '\n':
        oss << "\\n";
        break;
      case '\r':
        oss << "\\r";
        break;
      case '\t':
        oss << "\\t";
        break;
      default:
        if (uc < 0x20) {
          oss << ' ';
        } else {
          oss << c;
        }
        break;
    }
  }
  return oss.str();
}

void writeJsonNum(std::ostringstream& oss, double val) {
  if (!std::isfinite(val)) {
    oss << "null";
    return;
  }
  oss << std::setprecision(9) << val;
}

void writeJsonBool(std::ostringstream& oss, bool val) { oss << (val ? "true" : "false"); }

int findLayerForTime(const TimeLayerGrid& grid, double t_sec, double tol) {
  if (t_sec < grid.t_start_sec - tol || t_sec > grid.layer_end_sec.back() + tol) {
    return -1;
  }
  for (size_t n = 0; n < grid.layer_end_sec.size(); ++n) {
    if (t_sec <= grid.layer_end_sec[n] + tol || n + 1 == grid.layer_end_sec.size()) {
      return static_cast<int>(n);
    }
  }
  return static_cast<int>(grid.layer_end_sec.size()) - 1;
}

// 独立校验一条轨迹相对最新路沿、静/动态可达集及 49 t 动力学的碰撞与约束违约（含步间扫掠凸包）
TruckValidationReport validateTrajectoryFreshEnvironment(
    const TruckTrajectory2D& traj,
    const TruckParameters& params,
    const TruckDynamicLimits& limits,
    const ReferenceLine2D& ref_line,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
    const TimeLayerGrid& time_grid,
    bool check_kinematics,
    const TruckValidatorTolerance& tol) {
  TruckSafetyValidator validator;
  TruckValidationReport report =
      validator.validateKinematicsAndDynamics(traj, params, limits, check_kinematics, tol);
  if (report.status == StatusCode::kInvalidInput) {
    return report;
  }

  TruckSweptEnvelope2D env;
  const StatusCode env_st = TruckKinematicModel::computeSweptEnvelope(traj, params, &ref_line, env);
  if (env_st != StatusCode::kOk) {
    report.status = env_st;
    report.diagnostic = "双刚体扫掠包络计算失败";
    return report;
  }

  const auto left = ref_line.leftBoundaryPolyline();
  const auto right = ref_line.rightBoundaryPolyline();
  auto hitsCurb = [&](const ConvexPolygon2D& body) {
    for (size_t i = 0; i + 1 < left.size(); ++i) {
      if (ConvexPolygon2D::intersectsSegment(body, left[i], left[i + 1], -tol.obstacle_tol)) {
        return true;
      }
    }
    for (size_t i = 0; i + 1 < right.size(); ++i) {
      if (ConvexPolygon2D::intersectsSegment(body, right[i], right[i + 1], -tol.obstacle_tol)) {
        return true;
      }
    }
    return false;
  };
  auto hitsObs = [&](const ConvexPolygon2D& body, const std::vector<StaticRoadObstacle2D>& obs) {
    for (const auto& o : obs) {
      if (ConvexPolygon2D::intersects(body, o.polygon, -tol.obstacle_tol)) {
        return true;
      }
    }
    return false;
  };

  bool violated = (report.status != StatusCode::kOk);
  std::ostringstream diag;
  if (violated) {
    diag << report.diagnostic;
  }
  auto mark = [&](int idx, double t_sec, const std::string& msg) {
    if (!violated) {
      violated = true;
      report.worst_step_index = idx;
      report.worst_time_sec = t_sec;
      diag << msg;
    }
  };

  auto checkBodies = [&](int idx, double t_sec, int layer, const ConvexPolygon2D& tractor,
                         const ConvexPolygon2D& trailer) {
    if (hitsCurb(tractor)) {
      report.tractor_curb_collision = true;
      mark(idx, t_sec, "牵引车包络碰撞路沿");
    }
    if (hitsCurb(trailer)) {
      report.trailer_curb_collision = true;
      mark(idx, t_sec, "半挂车包络碰撞路沿");
    }
    if (hitsObs(tractor, static_obstacles)) {
      report.tractor_obstacle_collision = true;
      mark(idx, t_sec, "牵引车包络碰撞静态障碍物");
    }
    if (hitsObs(trailer, static_obstacles)) {
      report.trailer_obstacle_collision = true;
      mark(idx, t_sec, "半挂车包络碰撞静态障碍物");
    }
    if (layer >= 0 && static_cast<size_t>(layer) < dynamic_sets.size()) {
      const auto& dyn = dynamic_sets[static_cast<size_t>(layer)].obstacles;
      if (hitsObs(tractor, dyn)) {
        report.tractor_obstacle_collision = true;
        mark(idx, t_sec, "牵引车包络碰撞最新动态障碍物可达集");
      }
      if (hitsObs(trailer, dyn)) {
        report.trailer_obstacle_collision = true;
        mark(idx, t_sec, "半挂车包络碰撞最新动态障碍物可达集");
      }
    }
  };

  for (size_t k = 0; k < traj.points.size(); ++k) {
    const double t = traj.points[k].t_sec;
    const int layer = findLayerForTime(time_grid, t, tol.corridor_tol);
    if (layer < 0) {
      report.status = StatusCode::kTrajectoryViolation;
      report.worst_step_index = static_cast<int>(k);
      report.worst_time_sec = t;
      report.diagnostic = "轨迹时间点超出当前 TimeLayerGrid 覆盖范围";
      return report;
    }
    checkBodies(static_cast<int>(k), t, layer, env.footprints[k].tractor,
                env.footprints[k].trailer);
  }
  for (size_t k = 0; k < env.tractor_step_hulls.size(); ++k) {
    const double t_mid = 0.5 * (traj.points[k].t_sec + traj.points[k + 1].t_sec);
    const int layer = findLayerForTime(time_grid, t_mid, tol.corridor_tol);
    if (layer >= 0 && env.tractor_step_hulls[k].isValid() && env.trailer_step_hulls[k].isValid()) {
      checkBodies(static_cast<int>(k), t_mid, layer, env.tractor_step_hulls[k],
                  env.trailer_step_hulls[k]);
    }
  }

  report.status = violated ? StatusCode::kTrajectoryViolation : StatusCode::kOk;
  report.diagnostic = violated ? diag.str() : "fresh environment validation passed";
  return report;
}

// 尝试在当前最新感知障碍物下裁剪并重新全量复验上一周期的已提交轨迹
bool tryRevalidatePreviousTrajectory(const TruckTrajectory2D& prev_traj,
                                     const ContingencyPlanRequest& req,
                                     const RuntimeSafetyGateConfig& cfg,
                                     TruckTrajectory2D& out_cropped,
                                     TruckValidationReport& out_report) {
  out_cropped = TruckTrajectory2D{};
  out_report = TruckValidationReport{};
  if (prev_traj.points.size() < 2 || !req.initial_state.isValid() || !req.truck_params.isValid() ||
      !req.dynamic_limits.isValid() || !req.ref_line.isValid() || !req.time_grid.isValid() ||
      !req.prediction_set.isValid()) {
    return false;
  }

  const double t_start = req.time_grid.t_start_sec;
  const double t_end = req.time_grid.layer_end_sec.back();
  const double tol_t = cfg.planner_cfg.validator_tol.corridor_tol;
  const double start_snap_tol = std::max(cfg.planner_cfg.dt_sec, 0.15);

  // 找到第一个不早于 t_start 的采样点
  size_t i0 = prev_traj.points.size();
  for (size_t i = 0; i < prev_traj.points.size(); ++i) {
    if (prev_traj.points[i].t_sec >= t_start - tol_t) {
      i0 = i;
      break;
    }
  }
  if (i0 >= prev_traj.points.size()) {
    return false;
  }
  if (prev_traj.points[i0].t_sec - t_start > start_snap_tol) {
    return false;
  }

  // 校验起点状态与当前自车状态连续
  const TruckState2D& s0 = prev_traj.points[i0].state;
  const double pos_err = (s0.tractorPos() - req.initial_state.tractorPos()).norm();
  const double psi_err = std::abs(wrapAnglePi(s0.psi - req.initial_state.psi));
  const double psit_err = std::abs(wrapAnglePi(s0.psi_t - req.initial_state.psi_t));
  const double v_err = std::abs(s0.v - req.initial_state.v);
  if (pos_err > cfg.previous_state_pos_tol_m || psi_err > cfg.previous_state_heading_tol_rad ||
      psit_err > cfg.previous_state_heading_tol_rad || v_err > cfg.previous_state_speed_tol_mps) {
    return false;
  }

  // 裁剪落入当前 time_grid 内的剩余段
  for (size_t i = i0; i < prev_traj.points.size(); ++i) {
    if (prev_traj.points[i].t_sec > t_end + tol_t) {
      break;
    }
    out_cropped.points.push_back(prev_traj.points[i]);
  }
  if (out_cropped.points.size() < 2 ||
      out_cropped.totalDurationSec() < cfg.min_previous_remaining_horizon_sec - 1e-6) {
    out_cropped = TruckTrajectory2D{};
    return false;
  }

  // 重新基于当周期最新多模态预测计算鲁棒并集可达集（若状态过期直接拒绝沿用旧轨迹）
  PredictionReachabilityEngine reach_engine;
  std::vector<RoadReachabilitySet2D> fresh_dyn_sets;
  std::vector<ActorLayerDecision> decisions;
  const StatusCode reach_st = reach_engine.computeUnionReachability(
      req.prediction_set, req.time_grid, cfg.planner_cfg.prediction_cfg, fresh_dyn_sets, decisions);
  if (reach_st != StatusCode::kOk) {
    out_cropped = TruckTrajectory2D{};
    return false;
  }

  out_report = validateTrajectoryFreshEnvironment(
      out_cropped, req.truck_params, req.dynamic_limits, req.ref_line, req.static_obstacles,
      fresh_dyn_sets, req.time_grid, cfg.planner_cfg.check_kinematic_consistency,
      cfg.planner_cfg.validator_tol);
  if (out_report.status != StatusCode::kOk) {
    out_cropped = TruckTrajectory2D{};
    return false;
  }
  return true;
}

// 构造并校验 MRM 受控停车轨迹（用于独立兜底、超时接管或锁存态）
bool buildAndVerifyMrm(const ContingencyPlanRequest& req,
                       const RuntimeSafetyGateConfig& cfg,
                       bool skip_env_certification,
                       TruckTrajectory2D& out_traj,
                       TruckValidationReport& out_report,
                       bool& out_certified) {
  out_traj = TruckTrajectory2D{};
  out_report = TruckValidationReport{};
  out_certified = false;

  if (!req.initial_state.isValid() || !req.initial_control.isValid() ||
      !req.truck_params.isValid() || !req.dynamic_limits.isValid() || !req.ref_line.isValid() ||
      !req.time_grid.isValid()) {
    return false;
  }

  const RoadTopologyBranch* primary_ptr = nullptr;
  if (!req.branches.empty() && cfg.planner_cfg.primary_branch_index >= 0 &&
      cfg.planner_cfg.primary_branch_index < static_cast<int>(req.branches.size())) {
    primary_ptr = &req.branches[static_cast<size_t>(cfg.planner_cfg.primary_branch_index)];
  }

  const StatusCode gen_st = KinematicTruckReferenceBackend::generateMrmStopTrajectory(
      req.initial_state, req.initial_control, req.truck_params, req.dynamic_limits, req.ref_line,
      primary_ptr, req.time_grid, cfg.planner_cfg.dt_sec, cfg.planner_cfg.mrm_decel_mps2,
      cfg.planner_cfg.respect_brake_lag, out_traj);
  if (gen_st != StatusCode::kOk) {
    return false;
  }

  TruckSafetyValidator validator;
  if (skip_env_certification || !req.prediction_set.isValid()) {
    out_report = validator.validateKinematicsAndDynamics(
        out_traj, req.truck_params, req.dynamic_limits, cfg.planner_cfg.check_kinematic_consistency,
        cfg.planner_cfg.validator_tol);
    out_certified = false;
    return true;
  }

  PredictionReachabilityEngine reach_engine;
  std::vector<RoadReachabilitySet2D> dyn_sets;
  std::vector<ActorLayerDecision> decisions;
  const StatusCode reach_st = reach_engine.computeUnionReachability(
      req.prediction_set, req.time_grid, cfg.planner_cfg.prediction_cfg, dyn_sets, decisions);
  if (reach_st != StatusCode::kOk) {
    out_report = validator.validateKinematicsAndDynamics(
        out_traj, req.truck_params, req.dynamic_limits, cfg.planner_cfg.check_kinematic_consistency,
        cfg.planner_cfg.validator_tol);
    out_certified = false;
    return true;
  }

  out_report = validateTrajectoryFreshEnvironment(
      out_traj, req.truck_params, req.dynamic_limits, req.ref_line, req.static_obstacles, dyn_sets,
      req.time_grid, cfg.planner_cfg.check_kinematic_consistency, cfg.planner_cfg.validator_tol);
  out_certified = (out_report.status == StatusCode::kOk);
  return true;
}

GateFaultCode classifyPlannerFault(const ContingencyPlanResult& res) {
  if (res.status == StatusCode::kInvalidInput || res.status == StatusCode::kInvalidConfig) {
    return GateFaultCode::kInvalidInput;
  }
  if (res.status == StatusCode::kStalePrediction) {
    return GateFaultCode::kStalePrediction;
  }
  if (!res.used_mrm_fallback && res.status == StatusCode::kOk) {
    return GateFaultCode::kNone;
  }

  bool any_corridor_ok = false;
  bool any_backend_err = false;
  bool any_validator_reject = false;
  for (const auto& ev : res.evaluations) {
    if (ev.corridor_status == StatusCode::kOk) {
      any_corridor_ok = true;
    }
    if (ev.corridor_status == StatusCode::kOk && ev.backend_status != StatusCode::kOk) {
      any_backend_err = true;
    }
    if (ev.corridor_status == StatusCode::kOk && ev.backend_status == StatusCode::kOk &&
        !ev.hard_safe) {
      any_validator_reject = true;
    }
  }

  if (res.status == StatusCode::kSolverInfeasible && !res.mrm_fully_certified) {
    return GateFaultCode::kUnavoidableCollisionRisk;
  }
  if (!any_corridor_ok && !res.evaluations.empty()) {
    return GateFaultCode::kCorridorInfeasible;
  }
  if (any_backend_err && !any_validator_reject) {
    return GateFaultCode::kBackendFailure;
  }
  return GateFaultCode::kAllCandidatesUnsafe;
}

ShadowComparisonReport evaluateShadowExternal(const RuntimeCycleInput& input,
                                              const RuntimeSafetyGateConfig& cfg,
                                              GateFaultCode gate_fault) {
  ShadowComparisonReport rep;
  rep.has_external_trajectory = input.has_external_live_trajectory;
  if (!input.has_external_live_trajectory) {
    rep.summary = "no external trajectory supplied";
    return rep;
  }

  const auto& req = input.plan_request;
  if (!input.external_live_trajectory.isValid() || !req.initial_state.isValid() ||
      !req.truck_params.isValid() || !req.dynamic_limits.isValid() || !req.ref_line.isValid() ||
      !req.time_grid.isValid() || !req.prediction_set.isValid()) {
    rep.external_valid = false;
    rep.would_intervene = true;
    rep.external_validation_report.status = StatusCode::kInvalidInput;
    rep.external_validation_report.diagnostic = "外部轨迹或场景输入非法";
    rep.summary = "would intervene: invalid external trajectory or scene input";
    return rep;
  }

  // 检查起点状态连续性
  const auto& p0 = input.external_live_trajectory.points.front();
  const double pos_err = (p0.state.tractorPos() - req.initial_state.tractorPos()).norm();
  const double psi_err = std::abs(wrapAnglePi(p0.state.psi - req.initial_state.psi));
  if (pos_err > cfg.previous_state_pos_tol_m || psi_err > cfg.previous_state_heading_tol_rad) {
    rep.external_valid = false;
    rep.would_intervene = true;
    rep.external_validation_report.status = StatusCode::kTrajectoryViolation;
    rep.external_validation_report.diagnostic = "外部实时轨迹起点与当前自车状态不连续";
    rep.summary = "would intervene: external trajectory initial state discontinuity";
    return rep;
  }

  PredictionReachabilityEngine reach_engine;
  std::vector<RoadReachabilitySet2D> fresh_dyn;
  std::vector<ActorLayerDecision> decisions;
  const StatusCode reach_st = reach_engine.computeUnionReachability(
      req.prediction_set, req.time_grid, cfg.planner_cfg.prediction_cfg, fresh_dyn, decisions);
  if (reach_st != StatusCode::kOk) {
    rep.external_valid = false;
    rep.would_intervene = true;
    rep.external_validation_report.status = reach_st;
    rep.external_validation_report.diagnostic =
        std::string("影子复验失败：") + statusCodeToString(reach_st);
    rep.summary = "would intervene: stale or invalid prediction set";
    return rep;
  }

  rep.external_validation_report = validateTrajectoryFreshEnvironment(
      input.external_live_trajectory, req.truck_params, req.dynamic_limits, req.ref_line,
      req.static_obstacles, fresh_dyn, req.time_grid, cfg.check_external_kinematics_in_shadow,
      cfg.planner_cfg.validator_tol);
  rep.external_valid = (rep.external_validation_report.status == StatusCode::kOk);
  rep.would_intervene = (!rep.external_valid || gate_fault == GateFaultCode::kStalePrediction ||
                         gate_fault == GateFaultCode::kInvalidInput);
  rep.summary = rep.would_intervene
                    ? (std::string("would intervene: ") + rep.external_validation_report.diagnostic)
                    : "external live trajectory certified safe";
  return rep;
}

}  // namespace

// ======================== LatencyStatsTracker ========================

LatencyStatsTracker::LatencyStatsTracker(double hard_budget_ms)
    : hard_budget_ms_(hard_budget_ms > 0.0 ? hard_budget_ms : 20.0) {}

void LatencyStatsTracker::record(double sample_ms) {
  if (!std::isfinite(sample_ms)) {
    return;
  }
  const double v = std::max(0.0, sample_ms);
  samples_ms_.push_back(v);
  if (v > hard_budget_ms_) {
    ++budget_exceeded_count_;
  }
}

void LatencyStatsTracker::reset() {
  samples_ms_.clear();
  budget_exceeded_count_ = 0;
}

void LatencyStatsTracker::setHardBudgetMs(double hard_budget_ms) {
  if (std::isfinite(hard_budget_ms) && hard_budget_ms > 0.0) {
    hard_budget_ms_ = hard_budget_ms;
    budget_exceeded_count_ = 0;
    for (double v : samples_ms_) {
      if (v > hard_budget_ms_) {
        ++budget_exceeded_count_;
      }
    }
  }
}

double LatencyStatsTracker::exactPercentile(std::vector<double> sorted_samples,
                                            double percentile_0_to_100) {
  if (sorted_samples.empty()) {
    return 0.0;
  }
  if (percentile_0_to_100 <= 0.0) {
    return sorted_samples.front();
  }
  if (percentile_0_to_100 >= 100.0) {
    return sorted_samples.back();
  }
  const size_t n = sorted_samples.size();
  const size_t rank =
      static_cast<size_t>(std::ceil((percentile_0_to_100 / 100.0) * static_cast<double>(n)));
  const size_t idx = (rank == 0) ? 0 : std::min(n - 1, rank - 1);
  return sorted_samples[idx];
}

LatencySummary LatencyStatsTracker::summarize() const {
  LatencySummary s;
  if (samples_ms_.empty()) {
    return s;
  }
  std::vector<double> sorted = samples_ms_;
  std::sort(sorted.begin(), sorted.end());

  const double sum = std::accumulate(sorted.begin(), sorted.end(), 0.0);
  s.sample_count = sorted.size();
  s.budget_exceeded_count = budget_exceeded_count_;
  s.min_ms = sorted.front();
  s.mean_ms = sum / static_cast<double>(sorted.size());
  s.p50_ms = exactPercentile(sorted, 50.0);
  s.p95_ms = exactPercentile(sorted, 95.0);
  s.p99_ms = exactPercentile(sorted, 99.0);
  s.max_ms = sorted.back();
  return s;
}

// ======================== toAuditJsonLine ========================

std::string toAuditJsonLine(const RuntimeAuditRecord& r) {
  std::ostringstream oss;
  oss << "{"
      << "\"schema_version\":\"" << escapeJson(r.schema_version) << "\","
      << "\"param_version\":\"" << escapeJson(r.param_version) << "\","
      << "\"cycle_seq\":" << r.cycle_seq << ","
      << "\"t_ref_sec\":";
  writeJsonNum(oss, r.t_ref_sec);
  oss << ",\"mode\":\"" << safetyGateModeToString(r.mode) << "\""
      << ",\"action\":\"" << gateActionToString(r.action) << "\""
      << ",\"fault_code\":\"" << gateFaultCodeToString(r.fault_code) << "\""
      << ",\"planner_status\":\"" << statusCodeToString(r.planner_status) << "\""
      << ",\"selected_strategy\":\"" << contingencyStrategyToString(r.selected_strategy) << "\""
      << ",\"used_mrm_fallback\":";
  writeJsonBool(oss, r.used_mrm_fallback);
  oss << ",\"mrm_fully_certified\":";
  writeJsonBool(oss, r.mrm_fully_certified);
  oss << ",\"reused_previous_trajectory\":";
  writeJsonBool(oss, r.reused_previous_trajectory);
  oss << ",\"consecutive_fault_cycles\":" << r.consecutive_fault_cycles
      << ",\"mrm_latched\":";
  writeJsonBool(oss, r.mrm_latched);
  oss << ",\"num_candidates\":" << r.num_candidates
      << ",\"num_hard_safe_candidates\":" << r.num_hard_safe_candidates
      << ",\"num_actors\":" << r.num_actors
      << ",\"num_prediction_fallbacks\":" << r.num_prediction_fallbacks
      << ",\"timing\":{"
      << "\"plan_ms\":";
  writeJsonNum(oss, r.timing.plan_ms);
  oss << ",\"gate_check_ms\":";
  writeJsonNum(oss, r.timing.gate_check_ms);
  oss << ",\"mrm_ms\":";
  writeJsonNum(oss, r.timing.mrm_ms);
  oss << ",\"total_ms\":";
  writeJsonNum(oss, r.timing.total_ms);
  oss << ",\"hard_budget_ms\":";
  writeJsonNum(oss, r.timing.hard_budget_ms);
  oss << ",\"budget_exceeded\":";
  writeJsonBool(oss, r.timing.budget_exceeded);
  oss << "},\"validation\":{"
      << "\"status\":\"" << statusCodeToString(r.output_validation_report.status) << "\","
      << "\"max_tractor_corridor_violation_m\":";
  writeJsonNum(oss, r.output_validation_report.max_tractor_corridor_violation_m);
  oss << ",\"max_trailer_corridor_violation_m\":";
  writeJsonNum(oss, r.output_validation_report.max_trailer_corridor_violation_m);
  oss << ",\"tractor_curb_collision\":";
  writeJsonBool(oss, r.output_validation_report.tractor_curb_collision);
  oss << ",\"trailer_curb_collision\":";
  writeJsonBool(oss, r.output_validation_report.trailer_curb_collision);
  oss << ",\"tractor_obstacle_collision\":";
  writeJsonBool(oss, r.output_validation_report.tractor_obstacle_collision);
  oss << ",\"trailer_obstacle_collision\":";
  writeJsonBool(oss, r.output_validation_report.trailer_obstacle_collision);
  oss << ",\"max_kinematic_residual\":";
  writeJsonNum(oss, r.output_validation_report.max_kinematic_residual);
  oss << "},\"shadow\":{"
      << "\"has_external_trajectory\":";
  writeJsonBool(oss, r.shadow.has_external_trajectory);
  oss << ",\"external_valid\":";
  writeJsonBool(oss, r.shadow.external_valid);
  oss << ",\"would_intervene\":";
  writeJsonBool(oss, r.shadow.would_intervene);
  oss << ",\"summary\":\"" << escapeJson(r.shadow.summary) << "\""
      << "},\"diagnostic\":\"" << escapeJson(r.diagnostic) << "\"}";
  return oss.str();
}

// ======================== RuntimeSafetyGate ========================

RuntimeSafetyGate::RuntimeSafetyGate(RuntimeSafetyGateConfig cfg)
    : cfg_(std::move(cfg)), latency_tracker_(cfg_.hard_cycle_budget_ms) {}

StatusCode RuntimeSafetyGate::updateConfig(const RuntimeSafetyGateConfig& cfg) {
  if (!cfg.isValid()) {
    return StatusCode::kInvalidConfig;
  }
  cfg_ = cfg;
  latency_tracker_.setHardBudgetMs(cfg_.hard_cycle_budget_ms);
  return StatusCode::kOk;
}

void RuntimeSafetyGate::resetMrmLatch() {
  mrm_latched_ = false;
  consecutive_fault_cycles_ = 0;
  consecutive_hold_cycles_ = 0;
}

void RuntimeSafetyGate::resetState() {
  resetMrmLatch();
  has_committed_trajectory_ = false;
  last_committed_trajectory_ = TruckTrajectory2D{};
  last_committed_strategy_ = ContingencyStrategy::kKeepCruise;
  latency_tracker_.reset();
}

RuntimeCycleOutput RuntimeSafetyGate::step(const RuntimeCycleInput& input,
                                           ITruckTrajectoryBackend& backend) {
  const auto cycle_t0 = std::chrono::steady_clock::now();
  RuntimeCycleOutput out;
  auto& audit = out.audit_record;
  audit.param_version = cfg_.param_version;
  audit.cycle_seq = input.cycle_seq;
  audit.t_ref_sec = input.plan_request.time_grid.t_ref_sec;
  audit.mode = cfg_.mode;
  audit.timing.hard_budget_ms = cfg_.hard_cycle_budget_ms;
  audit.num_actors = static_cast<int>(input.plan_request.prediction_set.actors.size());

  auto finalize = [&]() -> RuntimeCycleOutput {
    const auto cycle_t1 = std::chrono::steady_clock::now();
    audit.timing.total_ms =
        std::chrono::duration<double, std::milli>(cycle_t1 - cycle_t0).count();
    if (audit.timing.total_ms > cfg_.hard_cycle_budget_ms) {
      audit.timing.budget_exceeded = true;
    }
    latency_tracker_.record(audit.timing.total_ms);

    audit.action = out.action;
    audit.fault_code = out.fault_code;
    audit.selected_strategy = out.output_strategy;
    audit.consecutive_fault_cycles = consecutive_fault_cycles_;
    audit.mrm_latched = mrm_latched_;
    out.audit_jsonl = toAuditJsonLine(audit);
    return out;
  };

  // 0. 校验门禁自身配置
  if (!cfg_.isValid()) {
    out.status = StatusCode::kInvalidConfig;
    out.fault_code = GateFaultCode::kInvalidInput;
    out.action = (cfg_.mode == SafetyGateMode::kShadowMonitor) ? GateAction::kShadowPassThrough
                                                               : GateAction::kTriggerEmergencyBrake;
    audit.planner_status = StatusCode::kInvalidConfig;
    audit.diagnostic = "RuntimeSafetyGateConfig 非法";
    return finalize();
  }

  // 1. MRM 锁存态检查（主动模式下连续故障锁存 MRM，必须经上游安全管理器显式 resetMrmLatch() 方可解除）
  if (cfg_.mode == SafetyGateMode::kActiveEnforcement && mrm_latched_) {
    const auto mrm_t0 = std::chrono::steady_clock::now();
    TruckTrajectory2D mrm_traj;
    TruckValidationReport mrm_rep;
    bool mrm_cert = false;
    const bool built =
        buildAndVerifyMrm(input.plan_request, cfg_, false, mrm_traj, mrm_rep, mrm_cert);
    const auto mrm_t1 = std::chrono::steady_clock::now();
    audit.timing.mrm_ms = std::chrono::duration<double, std::milli>(mrm_t1 - mrm_t0).count();

    out.fault_code = GateFaultCode::kConsecutiveFailuresEscalated;
    out.output_strategy = ContingencyStrategy::kMrmControlledStop;
    audit.used_mrm_fallback = true;
    audit.mrm_fully_certified = mrm_cert;
    audit.output_validation_report = mrm_rep;
    if (built) {
      out.output_trajectory = std::move(mrm_traj);
    }
    if (built && mrm_cert) {
      out.action = GateAction::kTriggerCertifiedMrmStop;
      out.status = StatusCode::kOk;
      audit.diagnostic = "MRM 处于连续故障锁存态，持续输出已认证 MRM 受控停车轨迹直至显式复位";
    } else {
      out.action = GateAction::kTriggerEmergencyBrake;
      out.status = StatusCode::kSolverInfeasible;
      audit.diagnostic = "MRM 处于连续故障锁存态且无可认证停靠空间，保持最小风险紧急制动";
    }
    return finalize();
  }

  // 2. 调用 ContingencyPlanner（包裹异常捕获，防止外部优化器崩溃击穿车端进程）
  ContingencyPlanner planner;
  ContingencyPlanResult plan_res;
  bool backend_threw = false;
  std::string exception_msg;

  const auto plan_t0 = std::chrono::steady_clock::now();
  try {
    plan_res = planner.plan(input.plan_request, backend, cfg_.planner_cfg);
  } catch (const std::exception& e) {
    backend_threw = true;
    exception_msg = e.what();
  } catch (...) {
    backend_threw = true;
    exception_msg = "unknown exception thrown by trajectory backend";
  }
  const auto plan_t1 = std::chrono::steady_clock::now();
  audit.timing.plan_ms = std::chrono::duration<double, std::milli>(plan_t1 - plan_t0).count();

  const bool plan_exceeded_budget = (audit.timing.plan_ms > cfg_.hard_cycle_budget_ms);
  if (plan_exceeded_budget) {
    audit.timing.budget_exceeded = true;
    backend.requestAbort();
  }

  out.planner_result = plan_res;
  audit.planner_status = backend_threw ? StatusCode::kSolverInfeasible : plan_res.status;
  audit.num_candidates = static_cast<int>(plan_res.evaluations.size());
  for (const auto& ev : plan_res.evaluations) {
    if (ev.hard_safe) {
      ++audit.num_hard_safe_candidates;
    }
  }
  for (const auto& dec : plan_res.prediction_decisions) {
    if (dec.used_fallback) {
      ++audit.num_prediction_fallbacks;
    }
  }

  // 3. 判定本周期故障码
  GateFaultCode fault = GateFaultCode::kNone;
  if (backend_threw) {
    fault = GateFaultCode::kBackendFailure;
  } else if (plan_res.status == StatusCode::kInvalidInput ||
             plan_res.status == StatusCode::kInvalidConfig) {
    fault = GateFaultCode::kInvalidInput;
  } else if (plan_res.status == StatusCode::kStalePrediction) {
    fault = GateFaultCode::kStalePrediction;
  } else if (plan_exceeded_budget) {
    fault = GateFaultCode::kCycleBudgetExceeded;
  } else {
    fault = classifyPlannerFault(plan_res);
  }

  // 4. 影子模式：不修改外部实车轨迹，独立复验外部轨迹并输出完整对比审计
  if (cfg_.mode == SafetyGateMode::kShadowMonitor) {
    const auto check_t0 = std::chrono::steady_clock::now();
    audit.shadow = evaluateShadowExternal(input, cfg_, fault);
    const auto check_t1 = std::chrono::steady_clock::now();
    audit.timing.gate_check_ms =
        std::chrono::duration<double, std::milli>(check_t1 - check_t0).count();

    out.action = GateAction::kShadowPassThrough;
    out.fault_code = fault;
    out.status = backend_threw ? StatusCode::kSolverInfeasible : plan_res.status;
    if (input.has_external_live_trajectory) {
      out.output_trajectory = input.external_live_trajectory;
      out.output_strategy = ContingencyStrategy::kKeepCruise;
      audit.output_validation_report = audit.shadow.external_validation_report;
    } else {
      out.output_trajectory = plan_res.selected_trajectory;
      out.output_strategy = plan_res.selected_strategy;
      audit.output_validation_report = plan_res.selected_validation_report;
    }
    audit.used_mrm_fallback = plan_res.used_mrm_fallback;
    audit.mrm_fully_certified = plan_res.mrm_fully_certified;
    audit.diagnostic =
        std::string("影子模式无侵入观测: ") +
        (audit.shadow.has_external_trajectory ? audit.shadow.summary : plan_res.diagnostic);
    return finalize();
  }

  // 5. 主动安全门禁模式：正常通过路径
  if (fault == GateFaultCode::kNone) {
    consecutive_fault_cycles_ = 0;
    consecutive_hold_cycles_ = 0;
    has_committed_trajectory_ = true;
    last_committed_trajectory_ = plan_res.selected_trajectory;
    last_committed_strategy_ = plan_res.selected_strategy;

    out.action = GateAction::kAcceptPlannedTrajectory;
    out.fault_code = GateFaultCode::kNone;
    out.status = StatusCode::kOk;
    out.output_strategy = plan_res.selected_strategy;
    out.output_trajectory = plan_res.selected_trajectory;
    audit.used_mrm_fallback = false;
    audit.mrm_fully_certified = false;
    audit.output_validation_report = plan_res.selected_validation_report;
    audit.diagnostic = plan_res.diagnostic;
    return finalize();
  }

  // 6. 主动安全门禁故障路径：累计连续故障并判断是否触发 MRM 锁存
  ++consecutive_fault_cycles_;
  if (consecutive_fault_cycles_ >= cfg_.max_consecutive_faults_before_mrm_latch) {
    mrm_latched_ = true;
  }

  // 6a. 仅对超时或后端异常（非输入非法、非状态过期、非 MRM 锁存）尝试“最新障碍复验后的旧轨迹短暂保持”
  const bool eligible_for_prev_hold =
      !mrm_latched_ && cfg_.allow_validated_previous_hold && has_committed_trajectory_ &&
      (consecutive_hold_cycles_ < cfg_.max_consecutive_hold_cycles) &&
      (fault == GateFaultCode::kCycleBudgetExceeded || fault == GateFaultCode::kBackendFailure);

  if (eligible_for_prev_hold) {
    const auto check_t0 = std::chrono::steady_clock::now();
    TruckTrajectory2D cropped_prev;
    TruckValidationReport prev_report;
    const bool prev_still_safe = tryRevalidatePreviousTrajectory(
        last_committed_trajectory_, input.plan_request, cfg_, cropped_prev, prev_report);
    const auto check_t1 = std::chrono::steady_clock::now();
    audit.timing.gate_check_ms =
        std::chrono::duration<double, std::milli>(check_t1 - check_t0).count();

    if (prev_still_safe) {
      ++consecutive_hold_cycles_;
      out.action = GateAction::kHoldValidatedPreviousTrajectory;
      out.fault_code = fault;
      out.status = StatusCode::kOk;
      out.output_strategy = last_committed_strategy_;
      out.output_trajectory = std::move(cropped_prev);
      audit.reused_previous_trajectory = true;
      audit.used_mrm_fallback = false;
      audit.output_validation_report = prev_report;
      audit.diagnostic = std::string("当周期规划异常（") + gateFaultCodeToString(fault) +
                         "），上一周期轨迹经最新障碍物与双刚体复验通过，短暂保持";
      return finalize();
    }
  }

  // 6b. 无法安全保持旧轨迹 -> 确定性切换至 MRM 受控停车（绝不静默沿用失效旧轨迹）
  has_committed_trajectory_ = false;
  consecutive_hold_cycles_ = 0;

  if (mrm_latched_ && fault != GateFaultCode::kInvalidInput &&
      fault != GateFaultCode::kStalePrediction &&
      fault != GateFaultCode::kUnavoidableCollisionRisk) {
    fault = GateFaultCode::kConsecutiveFailuresEscalated;
  }

  out.fault_code = fault;
  out.output_strategy = ContingencyStrategy::kMrmControlledStop;
  audit.used_mrm_fallback = true;

  // 若 ContingencyPlanner 自身已生成有效 MRM 轨迹且并非超时/抛异常，则直接复用并检查认证状态
  if (!backend_threw && !plan_exceeded_budget && plan_res.used_mrm_fallback &&
      plan_res.selected_trajectory.isValid()) {
    out.output_trajectory = plan_res.selected_trajectory;
    audit.mrm_fully_certified = plan_res.mrm_fully_certified;
    audit.output_validation_report = plan_res.selected_validation_report;
    if (plan_res.mrm_fully_certified && fault != GateFaultCode::kStalePrediction) {
      out.action = GateAction::kTriggerCertifiedMrmStop;
      out.status = StatusCode::kOk;
      audit.diagnostic = plan_res.diagnostic;
    } else {
      out.action = GateAction::kTriggerEmergencyBrake;
      out.status = (fault == GateFaultCode::kStalePrediction) ? StatusCode::kStalePrediction
                                                              : StatusCode::kSolverInfeasible;
      audit.diagnostic = plan_res.diagnostic;
    }
    return finalize();
  }

  // 否则由门禁内置零依赖生成器直接构造 MRM 受控停车轨迹
  const auto mrm_t0 = std::chrono::steady_clock::now();
  TruckTrajectory2D mrm_traj;
  TruckValidationReport mrm_rep;
  bool mrm_cert = false;
  const bool skip_env =
      (fault == GateFaultCode::kInvalidInput || fault == GateFaultCode::kStalePrediction);
  const bool built =
      buildAndVerifyMrm(input.plan_request, cfg_, skip_env, mrm_traj, mrm_rep, mrm_cert);
  const auto mrm_t1 = std::chrono::steady_clock::now();
  audit.timing.mrm_ms = std::chrono::duration<double, std::milli>(mrm_t1 - mrm_t0).count();

  if (built) {
    out.output_trajectory = std::move(mrm_traj);
    audit.output_validation_report = mrm_rep;
  }
  audit.mrm_fully_certified = mrm_cert;

  if (built && mrm_cert && !skip_env) {
    out.action = GateAction::kTriggerCertifiedMrmStop;
    out.status = StatusCode::kOk;
    audit.diagnostic = std::string("触发门禁兜底（") + gateFaultCodeToString(fault) +
                       (backend_threw ? (": " + exception_msg) : "") +
                       "），已输出全量认证的 MRM 受控停车轨迹";
  } else {
    out.action = GateAction::kTriggerEmergencyBrake;
    if (fault == GateFaultCode::kInvalidInput) {
      out.status = StatusCode::kInvalidInput;
    } else if (fault == GateFaultCode::kStalePrediction) {
      out.status = StatusCode::kStalePrediction;
    } else if (fault == GateFaultCode::kCycleBudgetExceeded) {
      out.status = StatusCode::kSolverTimeout;
    } else {
      out.status = StatusCode::kSolverInfeasible;
    }
    audit.diagnostic = std::string("触发紧急 MRM 介入（") + gateFaultCodeToString(fault) +
                       (backend_threw ? (": " + exception_msg) : "") + "）";
  }
  return finalize();
}

}  // namespace sando_core
