#include "sando_core/prediction_reachability.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "sando_core/truck_model.hpp"

namespace sando_core {
namespace {

constexpr double kStampTolSec = 1e-9;
constexpr double kHorizonTolSec = 1e-6;
constexpr double kCovSymTol = 1e-9;
constexpr double kCovPsdTol = 1e-12;

double maxDisp1D(double t, double v0, double v_hi, double a_max) {
  if (t <= 0.0) {
    return 0.0;
  }
  const double v_cap = std::max(v_hi, v0);
  if (v0 >= v_cap || a_max <= 0.0) {
    return v0 * t;
  }
  const double t_sat = (v_cap - v0) / a_max;
  if (t <= t_sat) {
    return v0 * t + 0.5 * a_max * t * t;
  }
  return v0 * t_sat + 0.5 * a_max * t_sat * t_sat + v_cap * (t - t_sat);
}

double minDisp1D(double t, double v0, double v_lo, double a_max) {
  return -maxDisp1D(t, -v0, -v_lo, a_max);
}

struct SampledPose2D {
  Eigen::Vector2d pos{Eigen::Vector2d::Zero()};
  double heading_rad{0.0};
  double err_lon_m{0.0};
  double err_lat_m{0.0};
};

// 从单个模式点按协方差校准门禁提取纵/横向确定性误差半轴
StatusCode resolveWaypointError(const PredictedWaypoint2D& wp,
                                const PredictedMode2D& mode,
                                const PredictionErrorBudget2D& budget,
                                const PredictionReachabilityConfig& cfg,
                                double& out_err_lon,
                                double& out_err_lat,
                                bool& out_uncalibrated_fallback) {
  out_uncalibrated_fallback = false;
  double cov_radius = 0.0;
  if (mode.covariance_calibrated) {
    if (!PredictionReachabilityEngine::extractCalibratedCovarianceRadius(
            wp.cov_2x2, mode.chi2_scale_sigma, cfg.max_cov_error_radius_m, cov_radius)) {
      return StatusCode::kInvalidInput;
    }
  } else {
    // 严禁消费未校准协方差；若要求校准且未提供显式确定性误差界，触发自动退化兜底
    const bool has_explicit_bound =
        (wp.explicit_error_lon_m > 0.0 || wp.explicit_error_lat_m > 0.0);
    if (cfg.require_calibrated_covariance && !has_explicit_bound) {
      out_uncalibrated_fallback = true;
      return StatusCode::kOk;
    }
  }

  const double base = budget.baseAdditivePositionErrorM();
  out_err_lon = base + std::max({budget.prediction_floor_error_m, wp.explicit_error_lon_m, cov_radius});
  out_err_lat = base + std::max({budget.prediction_floor_error_m, wp.explicit_error_lat_m, cov_radius});
  return StatusCode::kOk;
}

StatusCode interpolateModeAt(const PredictedMode2D& mode,
                             double t_query,
                             const PredictionErrorBudget2D& budget,
                             const PredictionReachabilityConfig& cfg,
                             SampledPose2D& out_pose,
                             bool& out_uncalibrated_fallback) {
  const auto& wps = mode.waypoints;
  if (t_query <= wps.front().t_sec + kHorizonTolSec) {
    out_pose.pos = wps.front().pos;
    out_pose.heading_rad = wps.front().heading_rad;
    return resolveWaypointError(wps.front(), mode, budget, cfg, out_pose.err_lon_m,
                                out_pose.err_lat_m, out_uncalibrated_fallback);
  }
  if (t_query >= wps.back().t_sec - kHorizonTolSec) {
    out_pose.pos = wps.back().pos;
    out_pose.heading_rad = wps.back().heading_rad;
    return resolveWaypointError(wps.back(), mode, budget, cfg, out_pose.err_lon_m,
                                out_pose.err_lat_m, out_uncalibrated_fallback);
  }

  size_t idx = 0;
  for (size_t i = 0; i + 1 < wps.size(); ++i) {
    if (t_query <= wps[i + 1].t_sec || i + 2 == wps.size()) {
      idx = i;
      break;
    }
  }
  const auto& w0 = wps[idx];
  const auto& w1 = wps[idx + 1];
  const double alpha = std::clamp((t_query - w0.t_sec) / (w1.t_sec - w0.t_sec), 0.0, 1.0);

  out_pose.pos = (1.0 - alpha) * w0.pos + alpha * w1.pos;
  out_pose.heading_rad = wrapAnglePi(w0.heading_rad + alpha * wrapAnglePi(w1.heading_rad - w0.heading_rad));

  double e0_lon = 0.0;
  double e0_lat = 0.0;
  double e1_lon = 0.0;
  double e1_lat = 0.0;
  bool fb0 = false;
  bool fb1 = false;
  StatusCode st = resolveWaypointError(w0, mode, budget, cfg, e0_lon, e0_lat, fb0);
  if (st != StatusCode::kOk) return st;
  st = resolveWaypointError(w1, mode, budget, cfg, e1_lon, e1_lat, fb1);
  if (st != StatusCode::kOk) return st;
  if (fb0 || fb1) {
    out_uncalibrated_fallback = true;
    return StatusCode::kOk;
  }

  // 保守取端点误差上界的较大值，避免中间插值收缩不确定性
  out_pose.err_lon_m = std::max(e0_lon, e1_lon);
  out_pose.err_lat_m = std::max(e0_lat, e1_lat);
  return StatusCode::kOk;
}

// 为单个模式在单个时间层构造连续时间覆盖凸包 Occupancy Tube
StatusCode buildModeOccupancyTube(const ActorPrediction2D& actor,
                                  const PredictedMode2D& mode,
                                  double t_layer_start,
                                  double t_layer_end,
                                  const PredictionReachabilityConfig& cfg,
                                  ConvexPolygon2D& out_tube,
                                  FallbackReason& out_fallback_reason) {
  out_tube = ConvexPolygon2D{};
  out_fallback_reason = FallbackReason::kNone;

  const double delay = actor.error_budget.totalDelaySec();
  const double t_win_start = t_layer_start - delay;
  const double t_win_end = t_layer_end + delay;

  const auto& wps = mode.waypoints;
  // 严格时间对齐检查：模式轨迹必须完整覆盖时间层（含延迟扩展窗）
  if (wps.front().t_sec > t_win_start + kHorizonTolSec ||
      wps.back().t_sec < t_win_end - kHorizonTolSec) {
    out_fallback_reason = FallbackReason::kInsufficientHorizon;
    return StatusCode::kOk;
  }

  std::vector<SampledPose2D> samples;
  samples.reserve(wps.size() + 2);

  bool uncal_fb = false;
  SampledPose2D p_start;
  StatusCode st = interpolateModeAt(mode, t_win_start, actor.error_budget, cfg, p_start, uncal_fb);
  if (st != StatusCode::kOk) return st;
  if (uncal_fb) {
    out_fallback_reason = FallbackReason::kUncalibratedCovariance;
    return StatusCode::kOk;
  }
  samples.push_back(p_start);

  for (const auto& wp : wps) {
    if (wp.t_sec > t_win_start + kHorizonTolSec && wp.t_sec < t_win_end - kHorizonTolSec) {
      SampledPose2D sp;
      sp.pos = wp.pos;
      sp.heading_rad = wp.heading_rad;
      st = resolveWaypointError(wp, mode, actor.error_budget, cfg, sp.err_lon_m, sp.err_lat_m,
                                uncal_fb);
      if (st != StatusCode::kOk) return st;
      if (uncal_fb) {
        out_fallback_reason = FallbackReason::kUncalibratedCovariance;
        return StatusCode::kOk;
      }
      samples.push_back(sp);
    }
  }

  SampledPose2D p_end;
  st = interpolateModeAt(mode, t_win_end, actor.error_budget, cfg, p_end, uncal_fb);
  if (st != StatusCode::kOk) return st;
  if (uncal_fb) {
    out_fallback_reason = FallbackReason::kUncalibratedCovariance;
    return StatusCode::kOk;
  }
  samples.push_back(p_end);

  std::vector<Eigen::Vector2d> all_vertices;
  all_vertices.reserve(samples.size() * 4);
  for (const auto& sp : samples) {
    const ConvexPolygon2D box = ConvexPolygon2D::fromOrientedBox(
        sp.pos, sp.heading_rad, actor.half_length_m + sp.err_lon_m,
        actor.half_width_m + sp.err_lat_m);
    if (!box.isValid()) {
      return StatusCode::kInvalidInput;
    }
    all_vertices.insert(all_vertices.end(), box.vertices.begin(), box.vertices.end());
  }

  out_tube = TruckKinematicModel::computeConvexHull(all_vertices);
  return out_tube.isValid() ? StatusCode::kOk : StatusCode::kInvalidInput;
}

// 检查障碍物整体预测准入门禁（返回 kNone 表示可进入模式级处理，否则直接退化）
FallbackReason checkActorPredictionGate(const ActorPrediction2D& actor,
                                        double t_ref_sec,
                                        const PredictionReachabilityConfig& cfg) {
  if (actor.is_occluded || actor.is_track_lost || actor.track_age_sec < cfg.min_track_age_sec) {
    return FallbackReason::kOccludedOrTrackLost;
  }
  if (actor.confidence < cfg.min_prediction_confidence) {
    return FallbackReason::kLowConfidence;
  }
  const double pred_age = t_ref_sec - actor.prediction_stamp_sec;
  if (pred_age > cfg.max_prediction_stale_sec || actor.prediction_stamp_sec > t_ref_sec + kStampTolSec) {
    return FallbackReason::kStalePrediction;
  }
  if (actor.modes.empty()) {
    return FallbackReason::kMissingModes;
  }
  return FallbackReason::kNone;
}

// 提取全部可信模式（p >= min_mode_probability_for_hard_safety），按概率降序、mode_id 升序确定性排序
std::vector<const PredictedMode2D*> selectCredibleModes(const ActorPrediction2D& actor,
                                                        const PredictionReachabilityConfig& cfg) {
  std::vector<const PredictedMode2D*> credible;
  for (const auto& m : actor.modes) {
    if (m.probability >= cfg.min_mode_probability_for_hard_safety) {
      credible.push_back(&m);
    }
  }
  std::sort(credible.begin(), credible.end(),
            [](const PredictedMode2D* lhs, const PredictedMode2D* rhs) {
              if (std::abs(lhs->probability - rhs->probability) > 1e-12) {
                return lhs->probability > rhs->probability;
              }
              return lhs->mode_id < rhs->mode_id;
            });
  return credible;
}

StatusCode validatePredictionInputs(const ActorPredictionSet& prediction_set,
                                    const TimeLayerGrid& grid,
                                    const PredictionReachabilityConfig& cfg) {
  if (!cfg.isValid()) {
    return StatusCode::kInvalidConfig;
  }
  if (!prediction_set.isValid() || !grid.isValid()) {
    return StatusCode::kInvalidInput;
  }
  // 严格时间轴对齐：ActorPredictionSet::t_ref_sec 必须与 TimeLayerGrid::t_ref_sec 一致
  if (std::abs(prediction_set.t_ref_sec - grid.t_ref_sec) > 1e-6) {
    return StatusCode::kInvalidInput;
  }
  for (const auto& actor : prediction_set.actors) {
    for (const auto& mode : actor.modes) {
      if (!mode.isValid()) {
        return StatusCode::kInvalidInput;
      }
    }
    const double state_age = grid.t_ref_sec - actor.state_stamp_sec;
    if (state_age > cfg.max_state_stale_sec || actor.state_stamp_sec > grid.t_ref_sec + kStampTolSec) {
      return StatusCode::kStalePrediction;
    }
  }
  return StatusCode::kOk;
}

StatusCode processActorLayer(const ActorPrediction2D& actor,
                             int layer_idx,
                             double t_ref_sec,
                             double t_layer_start,
                             double t_layer_end,
                             const PredictionReachabilityConfig& cfg,
                             const int* restrict_mode_id,
                             std::vector<StaticRoadObstacle2D>& out_layer_obstacles,
                             ActorLayerDecision& out_decision) {
  out_decision = ActorLayerDecision{};
  out_decision.track_id = actor.track_id;
  out_decision.layer_index = layer_idx;

  const FallbackReason gate_reason = checkActorPredictionGate(actor, t_ref_sec, cfg);
  if (gate_reason != FallbackReason::kNone) {
    out_decision.used_fallback = true;
    out_decision.fallback_reason = gate_reason;
    const bool force_bidir = (gate_reason == FallbackReason::kOccludedOrTrackLost);
    StaticRoadObstacle2D fb_obs;
    fb_obs.id = actor.track_id * 1000;
    fb_obs.polygon = PredictionReachabilityEngine::computeKinematicFallbackPolygon(
        actor, t_layer_start, t_layer_end, force_bidir);
    out_layer_obstacles.push_back(std::move(fb_obs));
    return StatusCode::kOk;
  }

  const auto credible_modes = selectCredibleModes(actor, cfg);
  if (credible_modes.empty()) {
    out_decision.used_fallback = true;
    out_decision.fallback_reason = FallbackReason::kMissingModes;
    StaticRoadObstacle2D fb_obs;
    fb_obs.id = actor.track_id * 1000;
    fb_obs.polygon = PredictionReachabilityEngine::computeKinematicFallbackPolygon(
        actor, t_layer_start, t_layer_end, false);
    out_layer_obstacles.push_back(std::move(fb_obs));
    return StatusCode::kOk;
  }

  std::vector<const PredictedMode2D*> target_modes;
  if (restrict_mode_id != nullptr) {
    for (const auto* m : credible_modes) {
      if (m->mode_id == *restrict_mode_id) {
        target_modes.push_back(m);
        break;
      }
    }
    if (target_modes.empty()) {
      return StatusCode::kInvalidInput;
    }
  } else {
    target_modes = credible_modes;
  }

  bool any_mode_needed_fallback = false;
  FallbackReason first_fallback_reason = FallbackReason::kNone;
  std::vector<StaticRoadObstacle2D> mode_tubes;
  mode_tubes.reserve(target_modes.size());

  for (const auto* mode : target_modes) {
    ConvexPolygon2D tube;
    FallbackReason mode_fb = FallbackReason::kNone;
    const StatusCode st =
        buildModeOccupancyTube(actor, *mode, t_layer_start, t_layer_end, cfg, tube, mode_fb);
    if (st != StatusCode::kOk) {
      return st;
    }
    if (mode_fb != FallbackReason::kNone) {
      any_mode_needed_fallback = true;
      if (first_fallback_reason == FallbackReason::kNone) {
        first_fallback_reason = mode_fb;
      }
    } else {
      StaticRoadObstacle2D obs;
      obs.id = actor.track_id * 1000 + mode->mode_id;
      obs.polygon = std::move(tube);
      mode_tubes.push_back(std::move(obs));
      out_decision.active_mode_ids.push_back(mode->mode_id);
    }
  }

  // 任一可信模式在本层失效（如超出预测时域或未校准无显式误差界），即加入动力学可达集兜底
  if (any_mode_needed_fallback) {
    out_decision.used_fallback = true;
    out_decision.fallback_reason = first_fallback_reason;
    StaticRoadObstacle2D fb_obs;
    fb_obs.id = actor.track_id * 1000 + 999;
    fb_obs.polygon = PredictionReachabilityEngine::computeKinematicFallbackPolygon(
        actor, t_layer_start, t_layer_end, false);
    out_layer_obstacles.push_back(std::move(fb_obs));
  }
  for (auto& mt : mode_tubes) {
    out_layer_obstacles.push_back(std::move(mt));
  }
  return StatusCode::kOk;
}

}  // namespace

// ======================== PredictionReachabilityEngine ========================

bool PredictionReachabilityEngine::extractCalibratedCovarianceRadius(const Eigen::Matrix2d& cov,
                                                                     double chi2_scale_sigma,
                                                                     double max_radius_m,
                                                                     double& out_radius_m) {
  out_radius_m = 0.0;
  if (!isFiniteScalar(chi2_scale_sigma) || chi2_scale_sigma < 0.0 ||
      !isFiniteScalar(max_radius_m) || max_radius_m <= 0.0) {
    return false;
  }
  if (!std::isfinite(cov(0, 0)) || !std::isfinite(cov(0, 1)) || !std::isfinite(cov(1, 0)) ||
      !std::isfinite(cov(1, 1))) {
    return false;
  }
  if (std::abs(cov(0, 1) - cov(1, 0)) > kCovSymTol) {
    return false;
  }
  const double a = cov(0, 0);
  const double d = cov(1, 1);
  const double b = 0.5 * (cov(0, 1) + cov(1, 0));
  const double trace = a + d;
  const double det = a * d - b * b;
  if (a < -kCovPsdTol || d < -kCovPsdTol || trace < -kCovPsdTol || det < -kCovPsdTol) {
    return false;
  }

  const double disc = std::max(0.0, (a - d) * (a - d) + 4.0 * b * b);
  const double lambda_max = std::max(0.0, 0.5 * (trace + std::sqrt(disc)));
  out_radius_m = std::min(chi2_scale_sigma * std::sqrt(lambda_max), max_radius_m);
  return std::isfinite(out_radius_m);
}

ConvexPolygon2D PredictionReachabilityEngine::computeKinematicFallbackPolygon(
    const ActorPrediction2D& actor,
    double t_layer_start_sec,
    double t_layer_end_sec,
    bool force_bidirectional) {
  const double delay = actor.error_budget.totalDelaySec();
  const bool bidirectional =
      force_bidirectional || actor.is_occluded || actor.is_track_lost ||
      actor.actor_class == ActorClass::kPedestrian || actor.actor_class == ActorClass::kUnknown;

  // 遮挡/丢轨或全向行人从 t=0 开始包络，避免起始位姿不确定性被漏掉
  const double dt_start =
      bidirectional ? 0.0 : std::max(0.0, (t_layer_start_sec - actor.state_stamp_sec) - delay);
  const double dt_end = std::max(0.0, t_layer_end_sec - actor.state_stamp_sec) + delay;

  const Eigen::Vector2d e_lon(std::cos(actor.heading_rad), std::sin(actor.heading_rad));
  const Eigen::Vector2d e_lat(-std::sin(actor.heading_rad), std::cos(actor.heading_rad));
  const double v0_lon = actor.vel_mps.dot(e_lon);
  const double v0_lat = actor.vel_mps.dot(e_lat);

  const double v_lon_lo =
      bidirectional ? -actor.fallback_v_lon_max_mps : std::min(0.0, v0_lon);
  const double v_lon_hi = std::max(actor.fallback_v_lon_max_mps, v0_lon);
  const double v_lat_lo = -std::max(actor.fallback_v_lat_max_mps, std::abs(v0_lat));
  const double v_lat_hi = std::max(actor.fallback_v_lat_max_mps, std::abs(v0_lat));

  const double d_lon_min =
      std::min(minDisp1D(dt_start, v0_lon, v_lon_lo, actor.fallback_a_lon_max_mps2),
               minDisp1D(dt_end, v0_lon, v_lon_lo, actor.fallback_a_lon_max_mps2));
  const double d_lon_max =
      std::max(maxDisp1D(dt_start, v0_lon, v_lon_hi, actor.fallback_a_lon_max_mps2),
               maxDisp1D(dt_end, v0_lon, v_lon_hi, actor.fallback_a_lon_max_mps2));

  const double d_lat_min =
      std::min(minDisp1D(dt_start, v0_lat, v_lat_lo, actor.fallback_a_lat_max_mps2),
               minDisp1D(dt_end, v0_lat, v_lat_lo, actor.fallback_a_lat_max_mps2));
  const double d_lat_max =
      std::max(maxDisp1D(dt_start, v0_lat, v_lat_hi, actor.fallback_a_lat_max_mps2),
               maxDisp1D(dt_end, v0_lat, v_lat_hi, actor.fallback_a_lat_max_mps2));

  const double pos_err =
      actor.error_budget.baseAdditivePositionErrorM() + actor.error_budget.prediction_floor_error_m;

  const double lon_center = 0.5 * (d_lon_min + d_lon_max);
  const double lat_center = 0.5 * (d_lat_min + d_lat_max);
  const double half_l = 0.5 * (d_lon_max - d_lon_min) + actor.half_length_m + pos_err;
  const double half_w = 0.5 * (d_lat_max - d_lat_min) + actor.half_width_m + pos_err;

  const Eigen::Vector2d box_center = actor.center_m + lon_center * e_lon + lat_center * e_lat;
  return ConvexPolygon2D::fromOrientedBox(box_center, actor.heading_rad, half_l, half_w);
}

StatusCode PredictionReachabilityEngine::computeUnionReachability(
    const ActorPredictionSet& prediction_set,
    const TimeLayerGrid& grid,
    const PredictionReachabilityConfig& cfg,
    std::vector<RoadReachabilitySet2D>& out_sets,
    std::vector<ActorLayerDecision>& out_decisions) const {
  out_sets.clear();
  out_decisions.clear();

  const StatusCode vst = validatePredictionInputs(prediction_set, grid, cfg);
  if (vst != StatusCode::kOk) {
    return vst;
  }

  std::vector<const ActorPrediction2D*> sorted_actors;
  sorted_actors.reserve(prediction_set.actors.size());
  for (const auto& a : prediction_set.actors) {
    sorted_actors.push_back(&a);
  }
  std::sort(sorted_actors.begin(), sorted_actors.end(),
            [](const ActorPrediction2D* lhs, const ActorPrediction2D* rhs) {
              return lhs->track_id < rhs->track_id;
            });

  const int num_layers = static_cast<int>(grid.layer_end_sec.size());
  out_sets.resize(static_cast<size_t>(num_layers));
  out_decisions.reserve(static_cast<size_t>(num_layers) * sorted_actors.size());

  for (int n = 0; n < num_layers; ++n) {
    RoadReachabilitySet2D& layer = out_sets[static_cast<size_t>(n)];
    layer.layer_index = n;
    layer.t_start_sec = grid.layerStartSec(n);
    layer.t_end_sec = grid.layerEndSec(n);

    for (const auto* actor : sorted_actors) {
      ActorLayerDecision dec;
      const StatusCode st =
          processActorLayer(*actor, n, grid.t_ref_sec, layer.t_start_sec, layer.t_end_sec, cfg,
                            nullptr, layer.obstacles, dec);
      if (st != StatusCode::kOk) {
        out_sets.clear();
        out_decisions.clear();
        return st;
      }
      out_decisions.push_back(std::move(dec));
    }

    std::sort(layer.obstacles.begin(), layer.obstacles.end(),
              [](const StaticRoadObstacle2D& lhs, const StaticRoadObstacle2D& rhs) {
                return lhs.id < rhs.id;
              });
  }

  return StatusCode::kOk;
}

StatusCode PredictionReachabilityEngine::computeModeConditionedReachability(
    const ActorPredictionSet& prediction_set,
    int focus_actor_track_id,
    int focus_mode_id,
    const TimeLayerGrid& grid,
    const PredictionReachabilityConfig& cfg,
    std::vector<RoadReachabilitySet2D>& out_sets,
    std::vector<ActorLayerDecision>& out_decisions) const {
  out_sets.clear();
  out_decisions.clear();

  const StatusCode vst = validatePredictionInputs(prediction_set, grid, cfg);
  if (vst != StatusCode::kOk) {
    return vst;
  }

  bool found_focus = false;
  std::vector<const ActorPrediction2D*> sorted_actors;
  sorted_actors.reserve(prediction_set.actors.size());
  for (const auto& a : prediction_set.actors) {
    if (a.track_id == focus_actor_track_id) {
      found_focus = true;
    }
    sorted_actors.push_back(&a);
  }
  if (!found_focus) {
    return StatusCode::kInvalidInput;
  }

  std::sort(sorted_actors.begin(), sorted_actors.end(),
            [](const ActorPrediction2D* lhs, const ActorPrediction2D* rhs) {
              return lhs->track_id < rhs->track_id;
            });

  const int num_layers = static_cast<int>(grid.layer_end_sec.size());
  out_sets.resize(static_cast<size_t>(num_layers));
  out_decisions.reserve(static_cast<size_t>(num_layers) * sorted_actors.size());

  for (int n = 0; n < num_layers; ++n) {
    RoadReachabilitySet2D& layer = out_sets[static_cast<size_t>(n)];
    layer.layer_index = n;
    layer.t_start_sec = grid.layerStartSec(n);
    layer.t_end_sec = grid.layerEndSec(n);

    for (const auto* actor : sorted_actors) {
      const int* restrict_ptr = (actor->track_id == focus_actor_track_id) ? &focus_mode_id : nullptr;
      ActorLayerDecision dec;
      const StatusCode st =
          processActorLayer(*actor, n, grid.t_ref_sec, layer.t_start_sec, layer.t_end_sec, cfg,
                            restrict_ptr, layer.obstacles, dec);
      if (st != StatusCode::kOk) {
        out_sets.clear();
        out_decisions.clear();
        return st;
      }
      out_decisions.push_back(std::move(dec));
    }

    std::sort(layer.obstacles.begin(), layer.obstacles.end(),
              [](const StaticRoadObstacle2D& lhs, const StaticRoadObstacle2D& rhs) {
                return lhs.id < rhs.id;
              });
  }

  return StatusCode::kOk;
}

// ======================== PredictionCorridorBuilder ========================

StatusCode PredictionCorridorBuilder::buildRobustUnionCorridor(
    const ReferenceLine2D& ref_line,
    const RoadTopologyBranch& branch,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const ActorPredictionSet& prediction_set,
    const ConvexPolygon2D& ego_footprint_local,
    const TimeLayerGrid& time_grid,
    const PredictionReachabilityConfig& pred_cfg,
    const RoadCorridorBuildConfig2D& corr_cfg,
    TimeLayeredRoadCorridor2D& out_corridor,
    std::vector<RoadReachabilitySet2D>& out_dynamic_sets,
    std::vector<ActorLayerDecision>& out_decisions) const {
  out_corridor = TimeLayeredRoadCorridor2D{};
  out_dynamic_sets.clear();
  out_decisions.clear();

  PredictionReachabilityEngine reach_engine;
  const StatusCode rst = reach_engine.computeUnionReachability(prediction_set, time_grid, pred_cfg,
                                                               out_dynamic_sets, out_decisions);
  if (rst != StatusCode::kOk) {
    return rst;
  }

  RoadCorridorBuilder2D corr_builder;
  return corr_builder.buildCorridor(ref_line, branch, static_obstacles, out_dynamic_sets,
                                    ego_footprint_local, time_grid, corr_cfg, out_corridor);
}

StatusCode PredictionCorridorBuilder::buildModeWiseCorridors(
    const ReferenceLine2D& ref_line,
    const RoadTopologyBranch& branch,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const ActorPredictionSet& prediction_set,
    int focus_actor_track_id,
    const ConvexPolygon2D& ego_footprint_local,
    const TimeLayerGrid& time_grid,
    const PredictionReachabilityConfig& pred_cfg,
    const RoadCorridorBuildConfig2D& corr_cfg,
    std::vector<ModeConditionedCorridor2D>& out_mode_corridors,
    std::vector<ActorLayerDecision>& out_decisions) const {
  out_mode_corridors.clear();
  out_decisions.clear();

  const StatusCode vst = validatePredictionInputs(prediction_set, time_grid, pred_cfg);
  if (vst != StatusCode::kOk) {
    return vst;
  }

  const ActorPrediction2D* focus_actor = nullptr;
  for (const auto& a : prediction_set.actors) {
    if (a.track_id == focus_actor_track_id) {
      focus_actor = &a;
      break;
    }
  }
  if (focus_actor == nullptr) {
    return StatusCode::kInvalidInput;
  }

  const FallbackReason gate_reason =
      checkActorPredictionGate(*focus_actor, time_grid.t_ref_sec, pred_cfg);
  const auto credible_modes =
      (gate_reason == FallbackReason::kNone) ? selectCredibleModes(*focus_actor, pred_cfg)
                                             : std::vector<const PredictedMode2D*>{};

  // 若主导交互主体触发预测门禁退化或无任何可信模式，直接输出 1 条动力学兜底走廊
  if (gate_reason != FallbackReason::kNone || credible_modes.empty()) {
    ModeConditionedCorridor2D mc;
    mc.focus_actor_track_id = focus_actor_track_id;
    mc.mode_id = -1;
    mc.mode_label = "kinematic_fallback";
    mc.raw_probability = 1.0;
    mc.used_fallback = true;
    mc.fallback_reason =
        (gate_reason != FallbackReason::kNone) ? gate_reason : FallbackReason::kMissingModes;
    mc.status = buildRobustUnionCorridor(ref_line, branch, static_obstacles, prediction_set,
                                         ego_footprint_local, time_grid, pred_cfg, corr_cfg,
                                         mc.corridor, mc.dynamic_sets, out_decisions);
    if (mc.status == StatusCode::kInvalidConfig || mc.status == StatusCode::kInvalidInput) {
      return mc.status;
    }
    out_mode_corridors.push_back(std::move(mc));
    return out_mode_corridors.back().status;
  }

  PredictionReachabilityEngine reach_engine;
  RoadCorridorBuilder2D corr_builder;
  bool any_feasible = false;

  for (const auto* mode : credible_modes) {
    ModeConditionedCorridor2D mc;
    mc.focus_actor_track_id = focus_actor_track_id;
    mc.mode_id = mode->mode_id;
    mc.mode_label = mode->label;
    mc.raw_probability = mode->probability;

    std::vector<ActorLayerDecision> mode_decisions;
    const StatusCode rst = reach_engine.computeModeConditionedReachability(
        prediction_set, focus_actor_track_id, mode->mode_id, time_grid, pred_cfg, mc.dynamic_sets,
        mode_decisions);
    if (rst != StatusCode::kOk) {
      return rst;
    }

    for (const auto& dec : mode_decisions) {
      if (dec.track_id == focus_actor_track_id && dec.used_fallback) {
        mc.used_fallback = true;
        if (mc.fallback_reason == FallbackReason::kNone) {
          mc.fallback_reason = dec.fallback_reason;
        }
      }
      out_decisions.push_back(dec);
    }

    mc.status = corr_builder.buildCorridor(ref_line, branch, static_obstacles, mc.dynamic_sets,
                                           ego_footprint_local, time_grid, corr_cfg, mc.corridor);
    if (mc.status == StatusCode::kInvalidConfig || mc.status == StatusCode::kInvalidInput) {
      return mc.status;
    }
    if (mc.status == StatusCode::kOk) {
      any_feasible = true;
    }
    out_mode_corridors.push_back(std::move(mc));
  }

  return any_feasible ? StatusCode::kOk : StatusCode::kEmptyCorridor;
}

}  // namespace sando_core
