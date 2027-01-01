#include "sando_core/reachability_engine.hpp"

#include <algorithm>
#include <cmath>

namespace sando_core {
namespace {

constexpr double kFutureStampTolSec = 1e-9;

void sortBoxesDeterministically(std::vector<InflatedObstacleBox>& boxes) {
  std::sort(boxes.begin(), boxes.end(),
            [](const InflatedObstacleBox& lhs, const InflatedObstacleBox& rhs) {
              if (lhs.obstacle_id != rhs.obstacle_id) {
                return lhs.obstacle_id < rhs.obstacle_id;
              }
              for (int i = 0; i < 3; ++i) {
                if (lhs.min_corner_m(i) != rhs.min_corner_m(i)) {
                  return lhs.min_corner_m(i) < rhs.min_corner_m(i);
                }
              }
              return false;
            });
}

InflatedObstacleBox inflateObstacleAtHorizon(const DynamicObstacle& obs,
                                             const EgoEnvelope3D& ego,
                                             double t_end_sec) {
  // 外推时长显式包含：传感器时间戳到 t_ref（数据年龄）+ t_ref 到 A_time（前瞻偏移）+
  // A_time 到 t_end + 通信/感知延迟。
  const double dt_horizon =
      std::max(0.0, t_end_sec - obs.stamp_sec) + obs.uncertainty.totalDelaySec();

  Eigen::Vector3d motion_m = Eigen::Vector3d::Zero();
  if (obs.vel_bound.use_l2_ball) {
    const double r = obs.vel_bound.max_abs_vel_mps.maxCoeff() * dt_horizon;
    motion_m = Eigen::Vector3d::Constant(r);
  } else {
    motion_m = obs.vel_bound.max_abs_vel_mps * dt_horizon;
  }

  // 即使 motion_m == 0 且 uncertainty == 0，仍保留 obs.half_extents_m + ego.half_extents_m 本体；
  // 且自车尺寸仅叠加一次，避免原版 sando_node + EllipsoidDecomp3D 双重膨胀。
  const Eigen::Vector3d total_half_extents =
      obs.half_extents_m + ego.half_extents_m + obs.uncertainty.totalPositionErrorM() + motion_m;

  InflatedObstacleBox box;
  box.obstacle_id = obs.id;
  box.min_corner_m = obs.position_m - total_half_extents;
  box.max_corner_m = obs.position_m + total_half_extents;
  return box;
}

}  // namespace

StatusCode ReachabilityEngine::computeLayerReachability(
    const std::vector<DynamicObstacle>& obstacles,
    const EgoEnvelope3D& ego,
    const TimeLayerGrid& grid,
    double max_stale_sec,
    std::vector<ReachabilitySet>& out_sets) const {
  out_sets.clear();

  if (!grid.isValid() || !ego.isValid()) {
    return StatusCode::kInvalidInput;
  }
  if (!isFiniteScalar(max_stale_sec) || max_stale_sec < 0.0) {
    return StatusCode::kInvalidConfig;
  }

  for (const auto& obs : obstacles) {
    if (!obs.isValid()) {
      return StatusCode::kInvalidInput;
    }
    const double age_sec = grid.t_ref_sec - obs.stamp_sec;
    if (age_sec > max_stale_sec || obs.stamp_sec > grid.t_ref_sec + kFutureStampTolSec) {
      return StatusCode::kStalePrediction;
    }
  }

  const int num_layers = static_cast<int>(grid.layer_end_sec.size());
  out_sets.resize(static_cast<size_t>(num_layers));

  for (int n = 0; n < num_layers; ++n) {
    ReachabilitySet& layer_set = out_sets[static_cast<size_t>(n)];
    layer_set.layer_index = n;
    layer_set.t_start_sec = grid.layerStartSec(n);
    layer_set.t_end_sec = grid.layerEndSec(n);
    layer_set.obstacle_boxes.reserve(obstacles.size());

    for (const auto& obs : obstacles) {
      layer_set.obstacle_boxes.push_back(inflateObstacleAtHorizon(obs, ego, layer_set.t_end_sec));
    }
    sortBoxesDeterministically(layer_set.obstacle_boxes);
  }

  return StatusCode::kOk;
}

StatusCode ReachabilityEngine::computeWorstCaseReachability(
    const std::vector<DynamicObstacle>& obstacles,
    const EgoEnvelope3D& ego,
    const TimeLayerGrid& grid,
    double max_stale_sec,
    ReachabilitySet& out_set) const {
  out_set = ReachabilitySet{};
  if (!grid.isValid() || !ego.isValid()) {
    return StatusCode::kInvalidInput;
  }
  if (!isFiniteScalar(max_stale_sec) || max_stale_sec < 0.0) {
    return StatusCode::kInvalidConfig;
  }

  for (const auto& obs : obstacles) {
    if (!obs.isValid()) {
      return StatusCode::kInvalidInput;
    }
    const double age_sec = grid.t_ref_sec - obs.stamp_sec;
    if (age_sec > max_stale_sec || obs.stamp_sec > grid.t_ref_sec + kFutureStampTolSec) {
      return StatusCode::kStalePrediction;
    }
  }

  out_set.layer_index = 0;
  out_set.t_start_sec = grid.t_start_sec;
  out_set.t_end_sec = grid.layer_end_sec.back();
  out_set.obstacle_boxes.reserve(obstacles.size());
  for (const auto& obs : obstacles) {
    out_set.obstacle_boxes.push_back(inflateObstacleAtHorizon(obs, ego, out_set.t_end_sec));
  }
  sortBoxesDeterministically(out_set.obstacle_boxes);
  return StatusCode::kOk;
}

}  // namespace sando_core
