#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct RoadCorridorBuildConfig2D {
  CorridorMode mode{CorridorMode::kTimeLayeredDynamic};
  double local_lon_margin_m{6.0};
  double local_lat_margin_m{6.0};
  Eigen::Vector2d map_min_m{-500.0, -500.0};
  Eigen::Vector2d map_max_m{500.0, 500.0};
  double safety_margin_m{0.0};          // 额外对路沿与障碍物的保守安全裕度（>= 0）
  double default_heading_tol_rad{0.15}; // 当拓扑分支未显式给航向区间时的默认半宽（>= 0）

  bool isValid() const {
    return isFiniteScalar(local_lon_margin_m) && local_lon_margin_m > 0.0 &&
           isFiniteScalar(local_lat_margin_m) && local_lat_margin_m > 0.0 &&
           isFiniteVec2(map_min_m) && isFiniteVec2(map_max_m) &&
           map_min_m.x() < map_max_m.x() && map_min_m.y() < map_max_m.y() &&
           isFiniteScalar(safety_margin_m) && safety_margin_m >= 0.0 &&
           isFiniteScalar(default_heading_tol_rad) && default_heading_tol_rad >= 0.0 &&
           default_heading_tol_rad <= kPi;
  }
};

// 2D 有向动态道路障碍物可达集计算引擎（无状态、线程安全）
class RoadReachabilityEngine2D {
 public:
  // 按 TimeLayerGrid 计算每时间层的 2D 有向矩形障碍物外包络。
  // 不变量：
  // 1. 仅对障碍物自身按航向对齐的纵/横向速度与误差膨胀，不混入自车尺寸（自车包络由走廊精确 Minkowski 内缩处理）；
  // 2. 即使速度与误差均为 0，仍保留障碍物自身 (half_length_m, half_width_m) 本体；
  // 3. 过期或未来时间戳返回 kStalePrediction，非法输入返回 kInvalidInput/kInvalidConfig。
  StatusCode computeLayerReachability(const std::vector<DynamicRoadObstacle2D>& obstacles,
                                      const TimeLayerGrid& grid,
                                      double max_stale_sec,
                                      std::vector<RoadReachabilitySet2D>& out_sets) const;
};

// 确定性 2D 道路时空安全走廊构造器（支持弯道、路口、窄路、多拓扑分支与整车包络内缩）
class RoadCorridorBuilder2D {
 public:
  // 为单个拓扑分支构造 2D 时空走廊（同时输出 raw_layers 与按整车包络内缩的 ego_ref_layers）。
  StatusCode buildCorridor(const ReferenceLine2D& ref_line,
                           const RoadTopologyBranch& branch,
                           const std::vector<StaticRoadObstacle2D>& static_obstacles,
                           const std::vector<RoadReachabilitySet2D>& dynamic_sets,
                           const ConvexPolygon2D& ego_footprint_local,
                           const TimeLayerGrid& time_grid,
                           const RoadCorridorBuildConfig2D& cfg,
                           TimeLayeredRoadCorridor2D& out_corridor) const;

  // 批量为多个道路拓扑分支（如保持车道 / 左并线 / 右绕行）构造候选时空走廊
  StatusCode buildTopologyCorridors(const ReferenceLine2D& ref_line,
                                    const std::vector<RoadTopologyBranch>& branches,
                                    const std::vector<StaticRoadObstacle2D>& static_obstacles,
                                    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
                                    const ConvexPolygon2D& ego_footprint_local,
                                    const TimeLayerGrid& time_grid,
                                    const RoadCorridorBuildConfig2D& cfg,
                                    std::vector<TimeLayeredRoadCorridor2D>& out_corridors,
                                    std::vector<StatusCode>& out_statuses) const;
};

}  // namespace sando_core
