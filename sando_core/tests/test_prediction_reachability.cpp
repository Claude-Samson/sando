#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include "sando_core/prediction_reachability.hpp"
#include "sando_core/prediction_types.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace sando_test {
inline std::string stringify(sando_core::FallbackReason reason) {
  return sando_core::fallbackReasonToString(reason);
}
}  // namespace sando_test

namespace {

using sando_core::ActorClass;
using sando_core::ActorLayerDecision;
using sando_core::ActorPrediction2D;
using sando_core::ActorPredictionSet;
using sando_core::ConvexPolygon2D;
using sando_core::FallbackReason;
using sando_core::PredictedMode2D;
using sando_core::PredictedWaypoint2D;
using sando_core::PredictionErrorBudget2D;
using sando_core::PredictionReachabilityConfig;
using sando_core::PredictionReachabilityEngine;
using sando_core::RoadReachabilitySet2D;
using sando_core::StaticRoadObstacle2D;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;

TimeLayerGrid makeGrid(double t_ref_sec, double t_start_sec,
                       const std::vector<double>& layer_end_sec) {
  TimeLayerGrid grid;
  grid.t_ref_sec = t_ref_sec;
  grid.t_start_sec = t_start_sec;
  grid.layer_end_sec = layer_end_sec;
  return grid;
}

Eigen::Matrix2d makeCov(double a, double b, double c, double d) {
  Eigen::Matrix2d cov;
  cov << a, b, c, d;
  return cov;
}

PredictedWaypoint2D makeWaypoint(double t_sec, double x, double y,
                                 const Eigen::Matrix2d& cov = Eigen::Matrix2d::Zero(),
                                 double explicit_lon = 0.0, double explicit_lat = 0.0) {
  PredictedWaypoint2D wp;
  wp.t_sec = t_sec;
  wp.pos = Eigen::Vector2d(x, y);
  wp.heading_rad = 0.0;
  wp.cov_2x2 = cov;
  wp.explicit_error_lon_m = explicit_lon;
  wp.explicit_error_lat_m = explicit_lat;
  return wp;
}

PredictedMode2D makeStraightMode(int mode_id, double probability, double vx,
                                 double t_end, bool calibrated = true) {
  PredictedMode2D mode;
  mode.mode_id = mode_id;
  mode.label = "mode_" + std::to_string(mode_id);
  mode.probability = probability;
  mode.covariance_calibrated = calibrated;
  mode.chi2_scale_sigma = 1.0;
  const int steps = static_cast<int>(std::lround(t_end / 0.5));
  for (int i = 0; i <= steps; ++i) {
    const double t = 0.5 * static_cast<double>(i);
    mode.waypoints.push_back(makeWaypoint(t, vx * t, 0.0));
  }
  return mode;
}

ActorPrediction2D makeVehicleActor(int track_id, double vx) {
  ActorPrediction2D actor;
  actor.track_id = track_id;
  actor.actor_class = ActorClass::kVehicle;
  actor.state_stamp_sec = 0.0;
  actor.prediction_stamp_sec = 0.0;
  actor.center_m = Eigen::Vector2d(0.0, 0.0);
  actor.heading_rad = 0.0;
  actor.vel_mps = Eigen::Vector2d(vx, 0.0);
  actor.half_length_m = 2.0;
  actor.half_width_m = 1.0;
  actor.confidence = 1.0;
  actor.track_age_sec = 1.0;
  actor.fallback_v_lon_max_mps = 25.0;
  actor.fallback_v_lat_max_mps = 3.0;
  actor.fallback_a_lon_max_mps2 = 5.0;
  actor.fallback_a_lat_max_mps2 = 3.0;
  actor.modes.push_back(makeStraightMode(0, 1.0, vx, 2.0, true));
  return actor;
}

ActorPredictionSet makeSingleActorSet(const ActorPrediction2D& actor, double t_ref_sec = 0.0) {
  ActorPredictionSet set;
  set.t_ref_sec = t_ref_sec;
  set.actors.push_back(actor);
  return set;
}

const StaticRoadObstacle2D* findObstacle(const RoadReachabilitySet2D& layer, int id) {
  for (const auto& obs : layer.obstacles) {
    if (obs.id == id) {
      return &obs;
    }
  }
  return nullptr;
}

}  // namespace

// 用例 1：协方差校准门禁、2x2 PSD 校验、校准协方差进入 Occupancy Tube，
// 以及未校准协方差在提供显式误差界时被忽略。
SANDO_TEST(prediction_reachability, calibrated_covariance_gate_and_psd_validation) {
  PredictionReachabilityEngine engine;

  double radius = 0.0;
  const double chi2 = 3.408;
  // 对角矩阵 diag(4, 1)：lambda_max = 4，半径 = chi2 * 2
  SANDO_CHECK(engine.extractCalibratedCovarianceRadius(makeCov(4.0, 0.0, 0.0, 1.0), chi2, 10.0,
                                                       radius));
  SANDO_CHECK_NEAR(radius, chi2 * 2.0, 1e-12);

  // 带相关项的 2x2 PSD 矩阵：[[4, 3.6], [3.6, 4]]，lambda_max = 7.6
  const double lambda_max = 7.6;
  SANDO_CHECK(engine.extractCalibratedCovarianceRadius(makeCov(4.0, 3.6, 3.6, 4.0), chi2, 10.0,
                                                       radius));
  SANDO_CHECK_NEAR(radius, chi2 * std::sqrt(lambda_max), 1e-12);

  // max_radius_m 截断
  SANDO_CHECK(engine.extractCalibratedCovarianceRadius(makeCov(4.0, 0.0, 0.0, 1.0), chi2, 5.0,
                                                       radius));
  SANDO_CHECK_NEAR(radius, 5.0, 1e-12);

  // 非对称矩阵拒绝
  SANDO_CHECK(!engine.extractCalibratedCovarianceRadius(makeCov(1.0, 0.2, 0.1, 1.0), chi2, 10.0,
                                                        radius));
  // 负特征值（非 PSD）拒绝：[[1, 2], [2, 1]] 特征值为 3 与 -1
  SANDO_CHECK(!engine.extractCalibratedCovarianceRadius(makeCov(1.0, 2.0, 2.0, 1.0), chi2, 10.0,
                                                        radius));
  // NaN 拒绝
  const double nan = std::numeric_limits<double>::quiet_NaN();
  SANDO_CHECK(!engine.extractCalibratedCovarianceRadius(makeCov(nan, 0.0, 0.0, 1.0), chi2, 10.0,
                                                        radius));

  // 校准协方差模式进入 Occupancy Tube：cov = I, chi2 = 2 -> 误差半径 2 m
  ActorPrediction2D calibrated_actor = makeVehicleActor(1, 10.0);
  calibrated_actor.modes.clear();
  PredictedMode2D calibrated_mode;
  calibrated_mode.mode_id = 0;
  calibrated_mode.probability = 1.0;
  calibrated_mode.covariance_calibrated = true;
  calibrated_mode.chi2_scale_sigma = 2.0;
  calibrated_mode.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0, makeCov(1.0, 0.0, 0.0, 1.0)));
  calibrated_mode.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0, makeCov(1.0, 0.0, 0.0, 1.0)));
  calibrated_mode.waypoints.push_back(makeWaypoint(2.0, 20.0, 0.0, makeCov(1.0, 0.0, 0.0, 1.0)));
  calibrated_actor.modes.push_back(calibrated_mode);

  PredictionReachabilityConfig cfg;
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  std::vector<RoadReachabilitySet2D> sets;
  std::vector<ActorLayerDecision> decisions;
  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(calibrated_actor), grid, cfg, sets,
                                      decisions),
      StatusCode::kOk);
  SANDO_CHECK_EQ(decisions.size(), std::size_t{1});
  SANDO_CHECK(!decisions[0].used_fallback);
  SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kNone);
  SANDO_CHECK_EQ(decisions[0].active_mode_ids.size(), std::size_t{1});
  SANDO_CHECK_EQ(decisions[0].active_mode_ids[0], 0);
  const StaticRoadObstacle2D* calibrated_obs = findObstacle(sets[0], 1 * 1000 + 0);
  SANDO_CHECK(calibrated_obs != nullptr);
  // 横向半宽 = half_width(1) + 协方差半径(2) = 3
  SANDO_CHECK_NEAR(calibrated_obs->polygon.supportMax(Eigen::Vector2d(0.0, 1.0)), 3.0, 1e-9);
  SANDO_CHECK_NEAR(calibrated_obs->polygon.supportMin(Eigen::Vector2d(0.0, 1.0)), -3.0, 1e-9);

  // 未校准协方差 + 显式误差界：忽略巨大未校准协方差，仅使用显式误差界
  ActorPrediction2D explicit_actor = makeVehicleActor(2, 10.0);
  explicit_actor.modes.clear();
  PredictedMode2D explicit_mode;
  explicit_mode.mode_id = 0;
  explicit_mode.probability = 1.0;
  explicit_mode.covariance_calibrated = false;
  const Eigen::Matrix2d huge_cov = makeCov(1e6, 0.0, 0.0, 1e6);
  explicit_mode.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0, huge_cov, 0.2, 0.1));
  explicit_mode.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0, huge_cov, 0.2, 0.1));
  explicit_mode.waypoints.push_back(makeWaypoint(2.0, 20.0, 0.0, huge_cov, 0.2, 0.1));
  explicit_actor.modes.push_back(explicit_mode);

  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(explicit_actor), grid, cfg, sets,
                                      decisions),
      StatusCode::kOk);
  SANDO_CHECK(!decisions[0].used_fallback);
  SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kNone);
  const StaticRoadObstacle2D* explicit_obs = findObstacle(sets[0], 2 * 1000 + 0);
  SANDO_CHECK(explicit_obs != nullptr);
  // 横向半宽 = half_width(1) + explicit_lat(0.1) = 1.1，而非被未校准协方差放大
  SANDO_CHECK_NEAR(explicit_obs->polygon.supportMax(Eigen::Vector2d(0.0, 1.0)), 1.1, 1e-9);
  SANDO_CHECK_NEAR(explicit_obs->polygon.supportMin(Eigen::Vector2d(0.0, 1.0)), -1.1, 1e-9);
  // 纵向最前端 = 10 + half_length(2) + explicit_lon(0.2) = 12.2
  SANDO_CHECK_NEAR(explicit_obs->polygon.supportMax(Eigen::Vector2d(1.0, 0.0)), 12.2, 1e-9);
  SANDO_CHECK_NEAR(explicit_obs->polygon.supportMin(Eigen::Vector2d(1.0, 0.0)), -2.2, 1e-9);
}

// 用例 2：未校准协方差且无显式误差界 -> 自动退化 kUncalibratedCovariance，绝不当作硬安全边界
SANDO_TEST(prediction_reachability, uncalibrated_covariance_without_explicit_bound_triggers_fallback) {
  PredictionReachabilityEngine engine;
  ActorPrediction2D actor = makeVehicleActor(3, 10.0);
  actor.modes.clear();
  PredictedMode2D mode;
  mode.mode_id = 0;
  mode.probability = 1.0;
  mode.covariance_calibrated = false;
  mode.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0));
  mode.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0));
  mode.waypoints.push_back(makeWaypoint(2.0, 20.0, 0.0));
  actor.modes.push_back(mode);

  PredictionReachabilityConfig cfg;
  SANDO_CHECK(cfg.require_calibrated_covariance);
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  std::vector<RoadReachabilitySet2D> sets;
  std::vector<ActorLayerDecision> decisions;
  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
      StatusCode::kOk);
  SANDO_CHECK_EQ(decisions.size(), std::size_t{1});
  SANDO_CHECK(decisions[0].used_fallback);
  SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kUncalibratedCovariance);
  SANDO_CHECK(decisions[0].active_mode_ids.empty());

  const StaticRoadObstacle2D* fb = findObstacle(sets[0], 3 * 1000 + 999);
  SANDO_CHECK(fb != nullptr);
  SANDO_CHECK(fb->polygon.isValid());
  // 保守动力学可达集覆盖起始位姿并向前扩展
  SANDO_CHECK(fb->polygon.contains(actor.center_m));
  // d_lon_max(1.0, v0=10, v_max=25, a=5) = 10 + 0.5*5*1 = 12.5，加 half_length(2) = 14.5
  SANDO_CHECK_NEAR(fb->polygon.supportMax(Eigen::Vector2d(1.0, 0.0)), 14.5, 1e-9);
  // 后向停在制动下界：d_lon_min = 0，后沿 = -half_length = -2
  SANDO_CHECK_NEAR(fb->polygon.supportMin(Eigen::Vector2d(1.0, 0.0)), -2.0, 1e-9);
}

// 用例 3：逐一触发其余 5 类退化原因（含分时间层 kInsufficientHorizon）
SANDO_TEST(prediction_reachability, all_six_fallback_reasons_trigger_kinematic_reachability) {
  PredictionReachabilityEngine engine;
  PredictionReachabilityConfig cfg;
  const auto grid = makeGrid(0.0, 0.0, {1.0});

  // kMissingModes：空 modes
  {
    ActorPrediction2D actor = makeVehicleActor(10, 8.0);
    actor.modes.clear();
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK_EQ(decisions.size(), std::size_t{1});
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kMissingModes);
    const auto* fb = findObstacle(sets[0], 10 * 1000);
    SANDO_CHECK(fb != nullptr);
    SANDO_CHECK(fb->polygon.isValid());
  }

  // kStalePrediction：prediction_stamp 过期
  {
    ActorPrediction2D actor = makeVehicleActor(11, 8.0);
    actor.prediction_stamp_sec = -0.5;  // age = 0.5 > max_prediction_stale_sec(0.3)
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kStalePrediction);
    SANDO_CHECK(findObstacle(sets[0], 11 * 1000) != nullptr);
  }

  // kLowConfidence：confidence < min_prediction_confidence
  {
    ActorPrediction2D actor = makeVehicleActor(12, 8.0);
    actor.confidence = 0.1;  // < 0.3
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kLowConfidence);
    SANDO_CHECK(findObstacle(sets[0], 12 * 1000) != nullptr);
  }

  // kOccludedOrTrackLost：遮挡 / 丢轨 / track_age 不足 三种触发方式
  {
    ActorPrediction2D occluded = makeVehicleActor(13, 8.0);
    occluded.is_occluded = true;
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(occluded), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kOccludedOrTrackLost);
    const auto* fb = findObstacle(sets[0], 13 * 1000);
    SANDO_CHECK(fb != nullptr);
    SANDO_CHECK(fb->polygon.contains(occluded.center_m));

    ActorPrediction2D lost = makeVehicleActor(14, 8.0);
    lost.is_track_lost = true;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(lost), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kOccludedOrTrackLost);

    ActorPrediction2D young = makeVehicleActor(15, 8.0);
    young.track_age_sec = 0.1;  // < min_track_age_sec(0.2)
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(young), grid, cfg, sets, decisions),
        StatusCode::kOk);
    SANDO_CHECK(decisions[0].used_fallback);
    SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kOccludedOrTrackLost);
  }

  // kInsufficientHorizon：分时间层触发，预测仅覆盖 0..1.0 s，网格为 {0.5, 1.0, 2.0}
  {
    ActorPrediction2D actor = makeVehicleActor(16, 10.0);
    actor.modes.clear();
    PredictedMode2D mode = makeStraightMode(0, 1.0, 10.0, 1.0, true);
    actor.modes.push_back(mode);
    const auto layered_grid = makeGrid(0.0, 0.0, {0.5, 1.0, 2.0});
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), layered_grid, cfg, sets,
                                        decisions),
        StatusCode::kOk);
    SANDO_CHECK_EQ(sets.size(), std::size_t{3});
    SANDO_CHECK_EQ(decisions.size(), std::size_t{3});

    // 第 0 层 [0, 0.5] 与第 1 层 [0.5, 1.0] 使用预测管
    for (int layer = 0; layer < 2; ++layer) {
      const auto& dec = decisions[static_cast<std::size_t>(layer)];
      SANDO_CHECK_EQ(dec.layer_index, layer);
      SANDO_CHECK(!dec.used_fallback);
      SANDO_CHECK_EQ(dec.fallback_reason, FallbackReason::kNone);
      SANDO_CHECK_EQ(dec.active_mode_ids.size(), std::size_t{1});
      SANDO_CHECK_EQ(dec.active_mode_ids[0], 0);
      SANDO_CHECK(findObstacle(sets[static_cast<std::size_t>(layer)], 16 * 1000 + 0) != nullptr);
      SANDO_CHECK(findObstacle(sets[static_cast<std::size_t>(layer)], 16 * 1000 + 999) == nullptr);
    }
    // 第 2 层 [1.0, 2.0] 超出预测时域，自动退化
    const auto& layer2_dec = decisions[2];
    SANDO_CHECK_EQ(layer2_dec.layer_index, 2);
    SANDO_CHECK(layer2_dec.used_fallback);
    SANDO_CHECK_EQ(layer2_dec.fallback_reason, FallbackReason::kInsufficientHorizon);
    SANDO_CHECK(layer2_dec.active_mode_ids.empty());
    const auto* fb2 = findObstacle(sets[2], 16 * 1000 + 999);
    SANDO_CHECK(fb2 != nullptr);
    SANDO_CHECK(fb2->polygon.isValid());
  }
}

// 用例 4：高速车辆前向受加减速约束、后向停在制动下界；行人/遮挡启用双向保守包络并覆盖 t=0 位姿
SANDO_TEST(prediction_reachability, asymmetric_forward_vehicle_vs_bidirectional_pedestrian_fallback) {
  // 15 m/s 车辆，层 [0.5, 1.5]
  ActorPrediction2D vehicle = makeVehicleActor(20, 15.0);
  vehicle.half_length_m = 2.4;
  vehicle.half_width_m = 1.0;
  const ConvexPolygon2D vehicle_poly =
      PredictionReachabilityEngine::computeKinematicFallbackPolygon(vehicle, 0.5, 1.5, false);
  SANDO_CHECK(vehicle_poly.isValid());

  // 后向：d_lon_min = minDisp(0.5, 15, 0, 5) = 6.875，后沿 = 6.875 - 2.4 = 4.475 > 0（不向后方扩张）
  SANDO_CHECK_NEAR(vehicle_poly.supportMin(Eigen::Vector2d(1.0, 0.0)), 4.475, 1e-9);
  // 前向：d_lon_max = maxDisp(1.5, 15, 25, 5) = 15*1.5 + 0.5*5*1.5^2 = 28.125，前沿 = 30.525
  SANDO_CHECK_NEAR(vehicle_poly.supportMax(Eigen::Vector2d(1.0, 0.0)), 30.525, 1e-9);

  // 行人：双向保守包络，覆盖 t=0 起始位姿并向后方扩展
  ActorPrediction2D pedestrian = makeVehicleActor(21, 1.2);
  pedestrian.actor_class = ActorClass::kPedestrian;
  pedestrian.half_length_m = 0.6;
  pedestrian.half_width_m = 0.5;
  const ConvexPolygon2D pedestrian_poly =
      PredictionReachabilityEngine::computeKinematicFallbackPolygon(pedestrian, 0.5, 1.5, false);
  SANDO_CHECK(pedestrian_poly.isValid());
  SANDO_CHECK(pedestrian_poly.contains(pedestrian.center_m));
  // 后向至少扩展到 d_lon_min = -3.825，后沿 = -3.825 - 0.6 = -4.425
  SANDO_CHECK(pedestrian_poly.supportMin(Eigen::Vector2d(1.0, 0.0)) < -4.0);
  SANDO_CHECK(pedestrian_poly.supportMax(Eigen::Vector2d(1.0, 0.0)) > 7.0);

  // 遮挡车辆：启用双向包络并覆盖 t=0 起始位姿，后向包络比非遮挡状态更保守
  ActorPrediction2D occluded = makeVehicleActor(22, 2.0);
  occluded.is_occluded = true;
  const ConvexPolygon2D occluded_poly =
      PredictionReachabilityEngine::computeKinematicFallbackPolygon(occluded, 0.5, 1.5, false);
  SANDO_CHECK(occluded_poly.isValid());
  SANDO_CHECK(occluded_poly.contains(occluded.center_m));

  ActorPrediction2D normal = makeVehicleActor(23, 2.0);
  const ConvexPolygon2D normal_poly =
      PredictionReachabilityEngine::computeKinematicFallbackPolygon(normal, 0.5, 1.5, false);
  SANDO_CHECK(occluded_poly.supportMin(Eigen::Vector2d(1.0, 0.0)) <
              normal_poly.supportMin(Eigen::Vector2d(1.0, 0.0)) - 1.0);
  SANDO_CHECK(occluded_poly.supportMin(Eigen::Vector2d(1.0, 0.0)) < -2.0);
}

// 用例 5：低概率可信模式（0.14）仍进入硬安全并集，仅过滤 0.001 数值噪声模式
SANDO_TEST(prediction_reachability, credible_low_probability_modes_enter_hard_safety_union) {
  PredictionReachabilityEngine engine;
  ActorPrediction2D actor = makeVehicleActor(30, 10.0);
  actor.modes.clear();

  PredictedMode2D mode0;
  mode0.mode_id = 0;
  mode0.label = "straight";
  mode0.probability = 0.85;
  mode0.covariance_calibrated = true;
  mode0.chi2_scale_sigma = 1.0;
  mode0.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0));
  mode0.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0));
  mode0.waypoints.push_back(makeWaypoint(2.0, 20.0, 0.0));

  PredictedMode2D mode1;
  mode1.mode_id = 1;
  mode1.label = "cut_in";
  mode1.probability = 0.14;
  mode1.covariance_calibrated = true;
  mode1.chi2_scale_sigma = 1.0;
  mode1.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0));
  mode1.waypoints.push_back(makeWaypoint(1.0, 10.0, 2.0));
  mode1.waypoints.push_back(makeWaypoint(2.0, 20.0, 4.0));

  PredictedMode2D mode2;
  mode2.mode_id = 2;
  mode2.label = "noise";
  mode2.probability = 0.001;  // < min_mode_probability_for_hard_safety(0.01)
  mode2.covariance_calibrated = true;
  mode2.chi2_scale_sigma = 1.0;
  mode2.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0));
  mode2.waypoints.push_back(makeWaypoint(1.0, 10.0, 50.0));
  mode2.waypoints.push_back(makeWaypoint(2.0, 20.0, 100.0));

  actor.modes.push_back(mode0);
  actor.modes.push_back(mode1);
  actor.modes.push_back(mode2);

  PredictionReachabilityConfig cfg;
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  std::vector<RoadReachabilitySet2D> sets;
  std::vector<ActorLayerDecision> decisions;
  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
      StatusCode::kOk);
  SANDO_CHECK_EQ(decisions.size(), std::size_t{1});
  SANDO_CHECK(!decisions[0].used_fallback);
  SANDO_CHECK_EQ(decisions[0].fallback_reason, FallbackReason::kNone);
  // Mode 0 与 Mode 1 全部进入硬安全层，仅 Mode 2 被过滤
  SANDO_CHECK_EQ(decisions[0].active_mode_ids.size(), std::size_t{2});
  SANDO_CHECK_EQ(decisions[0].active_mode_ids[0], 0);
  SANDO_CHECK_EQ(decisions[0].active_mode_ids[1], 1);
  SANDO_CHECK(findObstacle(sets[0], 30 * 1000 + 0) != nullptr);
  SANDO_CHECK(findObstacle(sets[0], 30 * 1000 + 1) != nullptr);
  SANDO_CHECK(findObstacle(sets[0], 30 * 1000 + 2) == nullptr);
  SANDO_CHECK(findObstacle(sets[0], 30 * 1000 + 999) == nullptr);

  const auto* obs0 = findObstacle(sets[0], 30 * 1000 + 0);
  const auto* obs1 = findObstacle(sets[0], 30 * 1000 + 1);
  SANDO_CHECK(obs0 != nullptr && obs1 != nullptr);
  SANDO_CHECK(obs0->polygon.contains(Eigen::Vector2d(10.0, 0.0)));
  SANDO_CHECK(obs1->polygon.contains(Eigen::Vector2d(10.0, 2.0)));
  // 噪声模式的远端点不被任何障碍物包络覆盖
  for (const auto& obs : sets[0].obstacles) {
    SANDO_CHECK(!obs.polygon.contains(Eigen::Vector2d(10.0, 50.0)));
  }
}

// 用例 6：通信与感知延迟扩展时间窗并严格包络；定位/跟踪/预测下界误差分别生效
SANDO_TEST(prediction_reachability, communication_and_perception_delays_expand_occupancy_tube) {
  PredictionReachabilityEngine engine;
  PredictionReachabilityConfig cfg;
  const auto grid = makeGrid(0.0, 0.5, {1.5});  // 第 0 层 [0.5, 1.5]

  ActorPrediction2D base_actor = makeVehicleActor(40, 10.0);
  base_actor.half_length_m = 2.0;
  base_actor.half_width_m = 1.0;
  base_actor.modes.clear();
  base_actor.modes.push_back(makeStraightMode(0, 1.0, 10.0, 2.0, true));

  std::vector<RoadReachabilitySet2D> base_sets;
  std::vector<ActorLayerDecision> base_decisions;
  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(base_actor), grid, cfg, base_sets,
                                      base_decisions),
      StatusCode::kOk);
  SANDO_CHECK(!base_decisions[0].used_fallback);
  const auto* base_obs = findObstacle(base_sets[0], 40 * 1000 + 0);
  SANDO_CHECK(base_obs != nullptr);
  const double base_min_x = base_obs->polygon.supportMin(Eigen::Vector2d(1.0, 0.0));
  const double base_max_x = base_obs->polygon.supportMax(Eigen::Vector2d(1.0, 0.0));
  SANDO_CHECK_NEAR(base_min_x, 5.0 - 2.0, 1e-9);
  SANDO_CHECK_NEAR(base_max_x, 15.0 + 2.0, 1e-9);

  // 加入通信延迟 0.15 s + 感知延迟 0.10 s = 0.25 s，时间窗扩展为 [0.25, 1.75]
  ActorPrediction2D delayed_actor = base_actor;
  delayed_actor.error_budget.communication_delay_sec = 0.15;
  delayed_actor.error_budget.perception_delay_sec = 0.10;
  std::vector<RoadReachabilitySet2D> delayed_sets;
  std::vector<ActorLayerDecision> delayed_decisions;
  SANDO_CHECK_STATUS(
      engine.computeUnionReachability(makeSingleActorSet(delayed_actor), grid, cfg, delayed_sets,
                                      delayed_decisions),
      StatusCode::kOk);
  SANDO_CHECK(!delayed_decisions[0].used_fallback);
  const auto* delayed_obs = findObstacle(delayed_sets[0], 40 * 1000 + 0);
  SANDO_CHECK(delayed_obs != nullptr);
  const double delayed_min_x = delayed_obs->polygon.supportMin(Eigen::Vector2d(1.0, 0.0));
  const double delayed_max_x = delayed_obs->polygon.supportMax(Eigen::Vector2d(1.0, 0.0));
  SANDO_CHECK_NEAR(delayed_min_x, 2.5 - 2.0, 1e-9);
  SANDO_CHECK_NEAR(delayed_max_x, 17.5 + 2.0, 1e-9);
  SANDO_CHECK(delayed_min_x < base_min_x);
  SANDO_CHECK(delayed_max_x > base_max_x);

  // 定位 / 自车跟踪 / 预测下界误差分别生效：各自单独增加 0.3 m 横向膨胀
  for (int which = 0; which < 3; ++which) {
    ActorPrediction2D actor = base_actor;
    actor.error_budget = PredictionErrorBudget2D{};
    if (which == 0) {
      actor.error_budget.localization_error_m = 0.3;
    } else if (which == 1) {
      actor.error_budget.ego_tracking_error_m = 0.3;
    } else {
      actor.error_budget.prediction_floor_error_m = 0.3;
    }
    std::vector<RoadReachabilitySet2D> sets;
    std::vector<ActorLayerDecision> decisions;
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kOk);
    const auto* obs = findObstacle(sets[0], 40 * 1000 + 0);
    SANDO_CHECK(obs != nullptr);
    SANDO_CHECK_NEAR(obs->polygon.supportMax(Eigen::Vector2d(0.0, 1.0)), 1.3, 1e-9);
    SANDO_CHECK_NEAR(obs->polygon.supportMin(Eigen::Vector2d(0.0, 1.0)), -1.3, 1e-9);
  }
}

// 用例 7：严格时间轴对齐与非法输入拦截
SANDO_TEST(prediction_reachability, strict_time_alignment_and_invalid_inputs_rejected) {
  PredictionReachabilityEngine engine;
  PredictionReachabilityConfig cfg;
  const auto grid = makeGrid(0.0, 0.0, {1.0});
  std::vector<RoadReachabilitySet2D> sets;
  std::vector<ActorLayerDecision> decisions;

  // prediction_set.t_ref_sec != grid.t_ref_sec -> kInvalidInput
  {
    ActorPrediction2D actor = makeVehicleActor(50, 10.0);
    ActorPredictionSet set = makeSingleActorSet(actor, 1.0);
    SANDO_CHECK_STATUS(engine.computeUnionReachability(set, grid, cfg, sets, decisions),
                       StatusCode::kInvalidInput);
  }

  // 基础状态 state_stamp_sec 过期 -> kStalePrediction
  {
    ActorPrediction2D actor = makeVehicleActor(51, 10.0);
    actor.state_stamp_sec = -1.0;  // age = 1.0 > max_state_stale_sec(0.5)
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kStalePrediction);
  }

  // 非单调模式路点 -> kInvalidInput
  {
    ActorPrediction2D actor = makeVehicleActor(52, 10.0);
    actor.modes.clear();
    PredictedMode2D mode;
    mode.mode_id = 0;
    mode.probability = 1.0;
    mode.covariance_calibrated = true;
    mode.chi2_scale_sigma = 1.0;
    mode.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0));
    mode.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0));
    mode.waypoints.push_back(makeWaypoint(0.5, 5.0, 0.0));
    actor.modes.push_back(mode);
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kInvalidInput);
  }

  // NaN 路点 -> kInvalidInput
  {
    ActorPrediction2D actor = makeVehicleActor(53, 10.0);
    actor.modes[0].waypoints[1].pos.x() = std::numeric_limits<double>::quiet_NaN();
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kInvalidInput);
  }

  // 非 PSD 校准协方差 -> kInvalidInput
  {
    ActorPrediction2D actor = makeVehicleActor(54, 10.0);
    actor.modes.clear();
    PredictedMode2D mode;
    mode.mode_id = 0;
    mode.probability = 1.0;
    mode.covariance_calibrated = true;
    mode.chi2_scale_sigma = 3.408;
    const Eigen::Matrix2d non_psd = makeCov(1.0, 2.0, 2.0, 1.0);
    mode.waypoints.push_back(makeWaypoint(0.0, 0.0, 0.0, non_psd));
    mode.waypoints.push_back(makeWaypoint(1.0, 10.0, 0.0, non_psd));
    mode.waypoints.push_back(makeWaypoint(2.0, 20.0, 0.0, non_psd));
    actor.modes.push_back(mode);
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, cfg, sets, decisions),
        StatusCode::kInvalidInput);
  }

  // 非法 cfg -> kInvalidConfig
  {
    ActorPrediction2D actor = makeVehicleActor(55, 10.0);
    PredictionReachabilityConfig bad_cfg = cfg;
    bad_cfg.min_prediction_confidence = 1.5;  // > 1.0
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, bad_cfg, sets, decisions),
        StatusCode::kInvalidConfig);

    bad_cfg = cfg;
    bad_cfg.max_cov_error_radius_m = 0.0;  // <= 0
    SANDO_CHECK_STATUS(
        engine.computeUnionReachability(makeSingleActorSet(actor), grid, bad_cfg, sets, decisions),
        StatusCode::kInvalidConfig);
  }
}

SANDO_TEST_MAIN()
