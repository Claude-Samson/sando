#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct CorridorBuildConfig {
  CorridorMode mode{CorridorMode::kTimeLayeredDynamic};
  Eigen::Vector3d local_bbox_half_extents_m{3.0, 3.0, 3.0};
  Eigen::Vector3d map_min_m{-200.0, -200.0, 0.0};
  Eigen::Vector3d map_max_m{200.0, 200.0, 10.0};
  double safety_margin_m{0.0};  // 额外半空间安全内缩（>= 0）

  bool isValid() const {
    return isNonNegativeFiniteVec3(local_bbox_half_extents_m) &&
           local_bbox_half_extents_m.minCoeff() > 0.0 && isFiniteVec3(map_min_m) &&
           isFiniteVec3(map_max_m) && map_min_m.x() < map_max_m.x() &&
           map_min_m.y() < map_max_m.y() && map_min_m.z() < map_max_m.z() &&
           isFiniteScalar(safety_margin_m) && safety_margin_m >= 0.0;
  }
};

// 确定性凸时空安全走廊构造器（零 ROS / 零 DecompUtil / 零随机性，线程安全）
// 基于“线段-AABB 精确最近点分离超平面定理”为每段 (n, p) 构造精确排除全部障碍物盒的凸多面体。
class CorridorBuilder {
 public:
  StatusCode buildCorridor(const std::vector<Eigen::Vector3d>& path_waypoints,
                           const std::vector<InflatedObstacleBox>& static_obstacles,
                           const std::vector<ReachabilitySet>& dynamic_sets,
                           const TimeLayerGrid& time_grid,
                           const CorridorBuildConfig& cfg,
                           TimeLayeredCorridor& out_corridor) const;

  // 为单条空间路径段 [seg_start, seg_end] 相对一组障碍物盒构造单个确定性凸多面体。
  // 若线段中点位于障碍物内部导致无法分离，输出空多面体（A.rows()==0, b.rows()==0）。
  HalfspacePolytope3D buildSegmentPolytope(const Eigen::Vector3d& seg_start,
                                           const Eigen::Vector3d& seg_end,
                                           const std::vector<InflatedObstacleBox>& obstacles,
                                           const CorridorBuildConfig& cfg) const;
};

}  // namespace sando_core
