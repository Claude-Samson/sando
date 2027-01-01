#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/safety_validator.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct DynamicLimits2D {
  DynamicNormType norm_type{DynamicNormType::kL2};
  double max_vel_mps{25.0};
  double max_accel_mps2{6.0};
  double max_jerk_mps3{10.0};

  bool isValid() const {
    return isFiniteScalar(max_vel_mps) && max_vel_mps > 0.0 &&
           isFiniteScalar(max_accel_mps2) && max_accel_mps2 > 0.0 &&
           isFiniteScalar(max_jerk_mps3) && max_jerk_mps3 > 0.0;
  }
};

struct RoadValidationReport2D {
  StatusCode status{StatusCode::kOk};
  double max_ref_corridor_violation{0.0};     // 参考点控制点/采样对 ego_ref_layers 最大违背（<= 0 合法）
  double max_footprint_corridor_violation{0.0}; // 完整车体多边形顶点对 raw_layers 最大违背（<= 0 合法）
  double max_heading_interval_violation{0.0}; // 采样航向超出段航向区间的最大违背（rad，<= 0 合法）
  double max_velocity_violation{0.0};
  double max_accel_violation{0.0};
  double max_jerk_violation{0.0};
  double max_continuity_violation{0.0};
  bool boundary_collision_detected{false};
  bool obstacle_collision_detected{false};
  int worst_segment_index{-1};
  double worst_time_sec{0.0};
  std::string diagnostic;
};

// 独立 2D 道路安全校验器（验证连续时间控制点证书与独立整车包络采样的一致性）
class RoadSafetyValidator2D {
 public:
  // 校验 2D 道路走廊自身合法性：raw_layers 与 ego_ref_layers 均非空且相邻时间层精确连通
  RoadValidationReport2D validateRoadCorridor(const TimeLayeredRoadCorridor2D& corridor,
                                              double tol = 1e-9) const;

  // 双重独立校验 2D 道路轨迹：
  // 1. 连续时间证书：轨迹控制点（Bézier 或 MINVO）落入 ego_ref_layers[n][p] 且航向落入段航向区间；
  // 2. 独立整车几何采样：在每个密集采样时刻，将完整有向车体多边形 ego_footprint_local 放置于 (pos, heading)，
  //    独立检查：a) 全部顶点位于 raw_layers[n][p] 内；b) 与参考线左右路沿折线零相交；
  //    c) 与所有静态障碍多边形及对应时间层动态可达多边形零相交；
  // 3. 动力学界与段间 C^2 连续性检查。
  RoadValidationReport2D validateRoadTrajectory(
      const PiecewiseCubicTrajectory2D& traj,
      const TimeLayeredRoadCorridor2D& corridor,
      const ReferenceLine2D& ref_line,
      const std::vector<StaticRoadObstacle2D>& static_obstacles,
      const std::vector<RoadReachabilitySet2D>& dynamic_sets,
      const ConvexPolygon2D& ego_footprint_local,
      const DynamicLimits2D& limits,
      ControlPointBasis basis,
      double sample_dt,
      const ValidatorTolerance& tol = ValidatorTolerance{}) const;
};

}  // namespace sando_core
