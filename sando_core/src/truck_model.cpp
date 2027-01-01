#include "sando_core/truck_model.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace sando_core {
namespace {

constexpr double kGeomEps = 1e-9;

double cross2D(const Eigen::Vector2d& o, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
  return (a.x() - o.x()) * (b.y() - o.y()) - (a.y() - o.y()) * (b.x() - o.x());
}

struct StateDeriv6 {
  double dx{0.0};
  double dy{0.0};
  double dpsi{0.0};
  double dv{0.0};
  double ddelta{0.0};
  double dpsi_t{0.0};
};

StateDeriv6 evalKinematics(const TruckState2D& s,
                           const TruckControl2D& u,
                           const TruckParameters& p) {
  StateDeriv6 k;
  const double tan_delta = std::tan(s.delta);
  const double beta = s.psi - s.psi_t;
  k.dx = s.v * std::cos(s.psi);
  k.dy = s.v * std::sin(s.psi);
  k.dpsi = (s.v / p.tractor_wheelbase_m) * tan_delta;
  k.dv = u.accel_mps2;
  k.ddelta = u.steer_rate_radps;
  k.dpsi_t = (s.v / p.trailer_wheelbase_m) *
             (std::sin(beta) + (p.hitch_offset_m / p.tractor_wheelbase_m) * tan_delta * std::cos(beta));
  return k;
}

TruckState2D addScaled(const TruckState2D& s, const StateDeriv6& k, double h) {
  TruckState2D out = s;
  out.x += h * k.dx;
  out.y += h * k.dy;
  out.psi += h * k.dpsi;
  out.v += h * k.dv;
  out.delta += h * k.ddelta;
  out.psi_t += h * k.dpsi_t;
  return out;
}

}  // namespace

// ======================== TruckParameters ========================

bool TruckParameters::isValid() const {
  return isFiniteScalar(mass_kg) && mass_kg > 0.0 && isFiniteScalar(tractor_wheelbase_m) &&
         tractor_wheelbase_m > 0.0 && isFiniteScalar(tractor_front_overhang_m) &&
         tractor_front_overhang_m > 0.0 && isFiniteScalar(tractor_rear_overhang_m) &&
         tractor_rear_overhang_m >= 0.0 && isFiniteScalar(tractor_half_width_m) &&
         tractor_half_width_m > 0.0 && isFiniteScalar(hitch_offset_m) &&
         hitch_offset_m >= -tractor_rear_overhang_m - kGeomEps &&
         hitch_offset_m <= tractor_front_overhang_m + kGeomEps &&
         isFiniteScalar(trailer_wheelbase_m) && trailer_wheelbase_m > 0.0 &&
         isFiniteScalar(trailer_front_overhang_from_kingpin_m) &&
         trailer_front_overhang_from_kingpin_m >= 0.0 && isFiniteScalar(trailer_rear_overhang_m) &&
         trailer_rear_overhang_m >= 0.0 && isFiniteScalar(trailer_half_width_m) &&
         trailer_half_width_m > 0.0;
}

double TruckParameters::totalStraightLengthM() const {
  const double front_x =
      std::max(tractor_front_overhang_m, hitch_offset_m + trailer_front_overhang_from_kingpin_m);
  const double rear_x =
      std::min(-tractor_rear_overhang_m, hitch_offset_m - trailer_wheelbase_m - trailer_rear_overhang_m);
  return front_x - rear_x;
}

ConvexPolygon2D TruckParameters::tractorLocalFootprint() const {
  return ConvexPolygon2D::fromAsymmetricBox(tractor_front_overhang_m, tractor_rear_overhang_m,
                                            tractor_half_width_m);
}

ConvexPolygon2D TruckParameters::trailerLocalFootprint() const {
  return ConvexPolygon2D::fromAsymmetricBox(
      trailer_wheelbase_m + trailer_front_overhang_from_kingpin_m, trailer_rear_overhang_m,
      trailer_half_width_m);
}

// ======================== TruckDynamicLimits ========================

bool TruckDynamicLimits::isValid() const {
  return isFiniteScalar(min_speed_mps) && isFiniteScalar(max_speed_mps) &&
         min_speed_mps <= max_speed_mps && max_speed_mps > 0.0 &&
         isFiniteScalar(max_accel_mps2) && max_accel_mps2 > 0.0 &&
         isFiniteScalar(max_brake_mps2) && max_brake_mps2 > 0.0 &&
         isFiniteScalar(brake_actuation_lag_sec) && brake_actuation_lag_sec >= 0.0 &&
         isFiniteScalar(max_jerk_mps3) && max_jerk_mps3 > 0.0 && isFiniteScalar(max_steer_rad) &&
         max_steer_rad > 0.0 && max_steer_rad < 0.5 * kPi - 1e-3 &&
         isFiniteScalar(max_steer_rate_radps) && max_steer_rate_radps > 0.0 &&
         isFiniteScalar(max_steer_accel_radps2) && max_steer_accel_radps2 > 0.0 &&
         isFiniteScalar(max_curvature_inv_m) && max_curvature_inv_m > 0.0 &&
         isFiniteScalar(max_yaw_rate_radps) && max_yaw_rate_radps > 0.0 &&
         isFiniteScalar(max_lateral_accel_mps2) && max_lateral_accel_mps2 > 0.0 &&
         isFiniteScalar(max_combined_accel_mps2) && max_combined_accel_mps2 > 0.0 &&
         isFiniteScalar(max_articulation_rad) && max_articulation_rad > 0.0 &&
         max_articulation_rad < kPi && isFiniteScalar(max_articulation_rate_radps) &&
         max_articulation_rate_radps > 0.0;
}

double TruckDynamicLimits::minTurningRadiusAtSpeedM(double speed_mps,
                                                    const TruckParameters& params) const {
  if (!isValid() || !params.isValid() || !isFiniteScalar(speed_mps)) {
    return std::numeric_limits<double>::infinity();
  }
  const double abs_v = std::abs(speed_mps);
  const double r_steer = params.tractor_wheelbase_m / std::tan(max_steer_rad);
  const double r_curv = 1.0 / max_curvature_inv_m;
  const double r_yaw = abs_v / max_yaw_rate_radps;
  const double r_lat = (abs_v * abs_v) / max_lateral_accel_mps2;
  return std::max({r_steer, r_curv, r_yaw, r_lat});
}

double TruckDynamicLimits::maxCurvatureAtSpeedInvM(double speed_mps,
                                                   const TruckParameters& params) const {
  const double r_min = minTurningRadiusAtSpeedM(speed_mps, params);
  if (!std::isfinite(r_min) || r_min <= 0.0) {
    return 0.0;
  }
  return 1.0 / r_min;
}

double TruckDynamicLimits::minStoppingDistanceM(double speed_mps) const {
  if (!isValid() || !isFiniteScalar(speed_mps)) {
    return std::numeric_limits<double>::infinity();
  }
  const double abs_v = std::abs(speed_mps);
  return abs_v * brake_actuation_lag_sec + (abs_v * abs_v) / (2.0 * max_brake_mps2);
}

// ======================== TruckState2D / TruckTrajectory2D ========================

double TruckState2D::trailerYawRate(const TruckParameters& params) const {
  const double beta = articulationRad();
  const double tan_delta = std::tan(delta);
  return (v / params.trailer_wheelbase_m) *
         (std::sin(beta) +
          (params.hitch_offset_m / params.tractor_wheelbase_m) * tan_delta * std::cos(beta));
}

bool TruckTrajectory2D::isValid() const {
  if (points.empty()) {
    return false;
  }
  for (size_t i = 0; i < points.size(); ++i) {
    if (!points[i].isValid()) {
      return false;
    }
    if (i > 0 && points[i].t_sec <= points[i - 1].t_sec) {
      return false;
    }
  }
  return true;
}

double TruckTrajectory2D::totalDurationSec() const {
  return (points.size() < 2) ? 0.0 : (points.back().t_sec - points.front().t_sec);
}

// ======================== TruckKinematicModel ========================

StatusCode TruckKinematicModel::stepRK4(const TruckState2D& state,
                                        const TruckControl2D& control,
                                        double dt_sec,
                                        const TruckParameters& params,
                                        TruckState2D& out_next) {
  out_next = TruckState2D{};
  if (!state.isValid() || !control.isValid() || !params.isValid() || !isFiniteScalar(dt_sec) ||
      dt_sec <= 0.0) {
    return StatusCode::kInvalidInput;
  }
  if (std::abs(state.delta) >= 0.5 * kPi - 1e-3 ||
      std::abs(state.delta + control.steer_rate_radps * dt_sec) >= 0.5 * kPi - 1e-3) {
    return StatusCode::kInvalidInput;
  }

  const StateDeriv6 k1 = evalKinematics(state, control, params);
  const StateDeriv6 k2 = evalKinematics(addScaled(state, k1, 0.5 * dt_sec), control, params);
  const StateDeriv6 k3 = evalKinematics(addScaled(state, k2, 0.5 * dt_sec), control, params);
  const StateDeriv6 k4 = evalKinematics(addScaled(state, k3, dt_sec), control, params);

  out_next.x = state.x + (dt_sec / 6.0) * (k1.dx + 2.0 * k2.dx + 2.0 * k3.dx + k4.dx);
  out_next.y = state.y + (dt_sec / 6.0) * (k1.dy + 2.0 * k2.dy + 2.0 * k3.dy + k4.dy);
  out_next.psi = wrapAnglePi(
      state.psi + (dt_sec / 6.0) * (k1.dpsi + 2.0 * k2.dpsi + 2.0 * k3.dpsi + k4.dpsi));
  out_next.v = state.v + (dt_sec / 6.0) * (k1.dv + 2.0 * k2.dv + 2.0 * k3.dv + k4.dv);
  out_next.delta =
      state.delta + (dt_sec / 6.0) * (k1.ddelta + 2.0 * k2.ddelta + 2.0 * k3.ddelta + k4.ddelta);
  out_next.psi_t = wrapAnglePi(
      state.psi_t + (dt_sec / 6.0) * (k1.dpsi_t + 2.0 * k2.dpsi_t + 2.0 * k3.dpsi_t + k4.dpsi_t));

  return out_next.isValid() ? StatusCode::kOk : StatusCode::kInvalidInput;
}

StatusCode TruckKinematicModel::rollout(const TruckState2D& initial_state,
                                        const std::vector<TruckControl2D>& controls,
                                        double dt_sec,
                                        double t_start_sec,
                                        const TruckParameters& params,
                                        TruckTrajectory2D& out_traj) {
  out_traj = TruckTrajectory2D{};
  if (!initial_state.isValid() || !params.isValid() || !isFiniteScalar(dt_sec) || dt_sec <= 0.0 ||
      !isFiniteScalar(t_start_sec) || controls.empty()) {
    return StatusCode::kInvalidInput;
  }

  out_traj.points.reserve(controls.size() + 1);
  TruckState2D curr = initial_state;
  for (size_t k = 0; k < controls.size(); ++k) {
    if (!controls[k].isValid()) {
      out_traj = TruckTrajectory2D{};
      return StatusCode::kInvalidInput;
    }
    TruckTrajectoryPoint2D pt;
    pt.t_sec = t_start_sec + static_cast<double>(k) * dt_sec;
    pt.state = curr;
    pt.control = controls[k];
    out_traj.points.push_back(pt);

    TruckState2D next;
    const StatusCode st = stepRK4(curr, controls[k], dt_sec, params, next);
    if (st != StatusCode::kOk) {
      out_traj = TruckTrajectory2D{};
      return st;
    }
    curr = next;
  }

  TruckTrajectoryPoint2D last_pt;
  last_pt.t_sec = t_start_sec + static_cast<double>(controls.size()) * dt_sec;
  last_pt.state = curr;
  last_pt.control = controls.back();
  out_traj.points.push_back(last_pt);
  return StatusCode::kOk;
}

TruckFootprints2D TruckKinematicModel::computeFootprints(const TruckState2D& state,
                                                         const TruckParameters& params) {
  TruckFootprints2D out;
  if (!state.isValid() || !params.isValid()) {
    return out;
  }
  const Eigen::Vector2d tractor_pos = state.tractorPos();
  const Eigen::Vector2d tractor_dir(std::cos(state.psi), std::sin(state.psi));
  const Eigen::Vector2d trailer_dir(std::cos(state.psi_t), std::sin(state.psi_t));

  out.hitch_pos = tractor_pos + params.hitch_offset_m * tractor_dir;
  out.trailer_rear_axle_pos = out.hitch_pos - params.trailer_wheelbase_m * trailer_dir;
  out.tractor = params.tractorLocalFootprint().transformed(tractor_pos, state.psi);
  out.trailer = params.trailerLocalFootprint().transformed(out.trailer_rear_axle_pos, state.psi_t);
  return out;
}

ConvexPolygon2D TruckKinematicModel::computeConvexHull(
    const std::vector<Eigen::Vector2d>& points) {
  ConvexPolygon2D hull;
  if (points.size() < 3) {
    return hull;
  }
  std::vector<Eigen::Vector2d> pts;
  pts.reserve(points.size());
  for (const auto& p : points) {
    if (!isFiniteVec2(p)) {
      return hull;
    }
    pts.push_back(p);
  }

  std::sort(pts.begin(), pts.end(), [](const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    if (std::abs(a.x() - b.x()) > 1e-12) {
      return a.x() < b.x();
    }
    return a.y() < b.y();
  });

  // 去除几乎重合的重复点
  std::vector<Eigen::Vector2d> uniq;
  uniq.reserve(pts.size());
  for (const auto& p : pts) {
    if (uniq.empty() || (p - uniq.back()).norm() > 1e-10) {
      uniq.push_back(p);
    }
  }
  if (uniq.size() < 3) {
    return hull;
  }

  std::vector<Eigen::Vector2d> lower;
  for (const auto& p : uniq) {
    while (lower.size() >= 2 && cross2D(lower[lower.size() - 2], lower.back(), p) <= 1e-12) {
      lower.pop_back();
    }
    lower.push_back(p);
  }

  std::vector<Eigen::Vector2d> upper;
  for (auto it = uniq.rbegin(); it != uniq.rend(); ++it) {
    while (upper.size() >= 2 && cross2D(upper[upper.size() - 2], upper.back(), *it) <= 1e-12) {
      upper.pop_back();
    }
    upper.push_back(*it);
  }

  lower.pop_back();
  upper.pop_back();
  hull.vertices = std::move(lower);
  hull.vertices.insert(hull.vertices.end(), upper.begin(), upper.end());
  if (!hull.isValid()) {
    return ConvexPolygon2D{};
  }
  return hull;
}

StatusCode TruckKinematicModel::computeSweptEnvelope(const TruckTrajectory2D& traj,
                                                     const TruckParameters& params,
                                                     const ReferenceLine2D* ref_line,
                                                     TruckSweptEnvelope2D& out_envelope) {
  out_envelope = TruckSweptEnvelope2D{};
  if (!traj.isValid() || !params.isValid()) {
    return StatusCode::kInvalidInput;
  }
  if (ref_line != nullptr && !ref_line->isValid()) {
    return StatusCode::kInvalidInput;
  }

  const size_t n = traj.points.size();
  out_envelope.footprints.resize(n);
  for (size_t k = 0; k < n; ++k) {
    out_envelope.footprints[k] = computeFootprints(traj.points[k].state, params);
    if (!out_envelope.footprints[k].isValid()) {
      out_envelope = TruckSweptEnvelope2D{};
      return StatusCode::kInvalidInput;
    }

    if (ref_line != nullptr) {
      const FrenetPoint2D f_trac = ref_line->cartesianToFrenet(traj.points[k].state.tractorPos());
      const FrenetPoint2D f_trai =
          ref_line->cartesianToFrenet(out_envelope.footprints[k].trailer_rear_axle_pos);
      if (f_trac.valid && f_trai.valid) {
        out_envelope.max_off_tracking_m =
            std::max(out_envelope.max_off_tracking_m, std::abs(f_trac.l - f_trai.l));
      }
      for (const auto& v : out_envelope.footprints[k].tractor.vertices) {
        const FrenetPoint2D fv = ref_line->cartesianToFrenet(v);
        if (fv.valid) {
          out_envelope.max_outer_excursion_m =
              std::max(out_envelope.max_outer_excursion_m, std::abs(fv.l));
        }
      }
      for (const auto& v : out_envelope.footprints[k].trailer.vertices) {
        const FrenetPoint2D fv = ref_line->cartesianToFrenet(v);
        if (fv.valid) {
          out_envelope.max_outer_excursion_m =
              std::max(out_envelope.max_outer_excursion_m, std::abs(fv.l));
        }
      }
    }
  }

  if (n >= 2) {
    out_envelope.tractor_step_hulls.resize(n - 1);
    out_envelope.trailer_step_hulls.resize(n - 1);
    for (size_t k = 0; k + 1 < n; ++k) {
      std::vector<Eigen::Vector2d> trac_pts = out_envelope.footprints[k].tractor.vertices;
      trac_pts.insert(trac_pts.end(), out_envelope.footprints[k + 1].tractor.vertices.begin(),
                      out_envelope.footprints[k + 1].tractor.vertices.end());
      out_envelope.tractor_step_hulls[k] = computeConvexHull(trac_pts);

      std::vector<Eigen::Vector2d> trai_pts = out_envelope.footprints[k].trailer.vertices;
      trai_pts.insert(trai_pts.end(), out_envelope.footprints[k + 1].trailer.vertices.begin(),
                      out_envelope.footprints[k + 1].trailer.vertices.end());
      out_envelope.trailer_step_hulls[k] = computeConvexHull(trai_pts);
    }
  }

  return StatusCode::kOk;
}

StatusCode TruckKinematicModel::computeSteadyTurnMetrics(double tractor_turn_radius_m,
                                                         const TruckParameters& params,
                                                         SteadyTurnMetrics& out_metrics) {
  out_metrics = SteadyTurnMetrics{};
  if (!params.isValid() || !isFiniteScalar(tractor_turn_radius_m) ||
      tractor_turn_radius_m <= kGeomEps) {
    return StatusCode::kInvalidInput;
  }

  const double r1 = tractor_turn_radius_m;
  const double h1 = params.hitch_offset_m;
  const double l2 = params.trailer_wheelbase_m;
  const double r_hitch_sq = r1 * r1 + h1 * h1;
  const double r2_sq = r_hitch_sq - l2 * l2;
  if (r2_sq <= kGeomEps) {
    return StatusCode::kInvalidInput;
  }

  const double r_hitch = std::sqrt(r_hitch_sq);
  const double r2 = std::sqrt(r2_sq);
  const double beta = std::asin(std::clamp(l2 / r_hitch, -1.0, 1.0)) - std::atan2(h1, r1);

  const double r_tractor_front_outer =
      std::hypot(r1 + params.tractor_half_width_m, params.tractor_front_overhang_m);
  const double r_trailer_tail_outer =
      std::hypot(r2 + params.trailer_half_width_m, params.trailer_rear_overhang_m);
  const double r_inner = std::max(0.0, r2 - params.trailer_half_width_m);
  const double r_outer = std::max(r_tractor_front_outer, r_trailer_tail_outer);

  out_metrics.tractor_turn_radius_m = r1;
  out_metrics.trailer_turn_radius_m = r2;
  out_metrics.steady_articulation_rad = beta;
  out_metrics.off_tracking_m = r1 - r2;
  out_metrics.trailer_tail_outer_radius_m = r_trailer_tail_outer;
  out_metrics.tractor_front_outer_radius_m = r_tractor_front_outer;
  out_metrics.swept_path_width_m = r_outer - r_inner;
  return StatusCode::kOk;
}

}  // namespace sando_core
