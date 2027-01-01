#pragma once

#include <vector>

#include "sando_core/prediction_types.hpp"
#include "sando_core/road_corridor_2d.hpp"
#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct PredictionReachabilityConfig {
  double max_state_stale_sec{0.5};              // [s] 障碍物基础状态最大容忍过期时间（超时直接报错）
  double max_prediction_stale_sec{0.3};         // [s] 预测时间戳最大容忍过期时间（超时自动退化兜底）
  double min_prediction_confidence{0.3};        // [-] 低于该置信度自动退化兜底
  double min_track_age_sec{0.2};                // [s] 新建未稳定轨迹自动退化兜底
  double min_mode_probability_for_hard_safety{0.01};  // [-] 仅过滤数值噪声，全部 >= 该阈值的模式均进硬安全层
  bool require_calibrated_covariance{true};     // true: 未校准协方差且无显式确定性误差界时自动退化兜底
  double max_cov_error_radius_m{5.0};           // [m] 协方差半径上界截断（防异常大协方差导致全空间瘫痪）

  bool isValid() const {
    return isFiniteScalar(max_state_stale_sec) && max_state_stale_sec >= 0.0 &&
           isFiniteScalar(max_prediction_stale_sec) && max_prediction_stale_sec >= 0.0 &&
           isFiniteScalar(min_prediction_confidence) && min_prediction_confidence >= 0.0 &&
           min_prediction_confidence <= 1.0 && isFiniteScalar(min_track_age_sec) &&
           min_track_age_sec >= 0.0 && isFiniteScalar(min_mode_probability_for_hard_safety) &&
           min_mode_probability_for_hard_safety >= 0.0 &&
           min_mode_probability_for_hard_safety <= 1.0 &&
           isFiniteScalar(max_cov_error_radius_m) && max_cov_error_radius_m > 0.0;
  }
};

// 多模态预测 -> 校准 Occupancy Tube / 退化动力学可达集转换引擎（无状态、线程安全）
class PredictionReachabilityEngine {
 public:
  // 校验 2x2 协方差矩阵是否对称半正定并提取经校准的确定性置信半径 k_sigma * sqrt(lambda_max)
  static bool extractCalibratedCovarianceRadius(const Eigen::Matrix2d& cov,
                                                double chi2_scale_sigma,
                                                double max_radius_m,
                                                double& out_radius_m);

  // 为单个障碍物在单个时间层 [t_start, t_end] 构造物理有界的保守动力学可达多边形
  static ConvexPolygon2D computeKinematicFallbackPolygon(const ActorPrediction2D& actor,
                                                         double t_layer_start_sec,
                                                         double t_layer_end_sec,
                                                         bool force_bidirectional);

  // 计算全部障碍物在每个时间层的鲁棒并集可达集（全部可信模式 Occupancy Tube + 失效自动退化兜底）
  StatusCode computeUnionReachability(const ActorPredictionSet& prediction_set,
                                      const TimeLayerGrid& grid,
                                      const PredictionReachabilityConfig& cfg,
                                      std::vector<RoadReachabilitySet2D>& out_sets,
                                      std::vector<ActorLayerDecision>& out_decisions) const;

  // 针对指定障碍物的单个模式（其余障碍物保持鲁棒并集）计算条件时间层可达集
  StatusCode computeModeConditionedReachability(const ActorPredictionSet& prediction_set,
                                                int focus_actor_track_id,
                                                int focus_mode_id,
                                                const TimeLayerGrid& grid,
                                                const PredictionReachabilityConfig& cfg,
                                                std::vector<RoadReachabilitySet2D>& out_sets,
                                                std::vector<ActorLayerDecision>& out_decisions) const;
};

// 面向多模态预测的 2D 道路时空走廊构造器（支持 kRobustUnion 与 kModeWise 双模式）
class PredictionCorridorBuilder {
 public:
  // 构造鲁棒并集硬安全走廊（对所有可信预测模式及退化可达集同时安全）
  StatusCode buildRobustUnionCorridor(const ReferenceLine2D& ref_line,
                                      const RoadTopologyBranch& branch,
                                      const std::vector<StaticRoadObstacle2D>& static_obstacles,
                                      const ActorPredictionSet& prediction_set,
                                      const ConvexPolygon2D& ego_footprint_local,
                                      const TimeLayerGrid& time_grid,
                                      const PredictionReachabilityConfig& pred_cfg,
                                      const RoadCorridorBuildConfig2D& corr_cfg,
                                      TimeLayeredRoadCorridor2D& out_corridor,
                                      std::vector<RoadReachabilitySet2D>& out_dynamic_sets,
                                      std::vector<ActorLayerDecision>& out_decisions) const;

  // 围绕主导交互障碍物 focus_actor_track_id 构造按模式条件的走廊集合（供 Phase 5 Contingency 决策）
  StatusCode buildModeWiseCorridors(const ReferenceLine2D& ref_line,
                                    const RoadTopologyBranch& branch,
                                    const std::vector<StaticRoadObstacle2D>& static_obstacles,
                                    const ActorPredictionSet& prediction_set,
                                    int focus_actor_track_id,
                                    const ConvexPolygon2D& ego_footprint_local,
                                    const TimeLayerGrid& time_grid,
                                    const PredictionReachabilityConfig& pred_cfg,
                                    const RoadCorridorBuildConfig2D& corr_cfg,
                                    std::vector<ModeConditionedCorridor2D>& out_mode_corridors,
                                    std::vector<ActorLayerDecision>& out_decisions) const;
};

}  // namespace sando_core
