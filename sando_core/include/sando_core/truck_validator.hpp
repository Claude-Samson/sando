#pragma once

#include <string>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/safety_validator.hpp"
#include "sando_core/truck_model.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct TruckValidatorTolerance {
  double dynamic_tol{1e-6};
  double kinematic_tol{1e-3};
  double corridor_tol{1e-6};
  double obstacle_tol{1e-6};
};

struct TruckValidationReport {
  StatusCode status{StatusCode::kOk};
  double max_speed_violation_mps{0.0};
  double max_lon_accel_violation_mps2{0.0};
  double max_jerk_violation_mps3{0.0};
  double max_steer_violation_rad{0.0};
  double max_steer_rate_violation_radps{0.0};
  double max_steer_accel_violation_radps2{0.0};
  double max_curvature_violation_inv_m{0.0};
  double max_yaw_rate_violation_radps{0.0};
  double max_lateral_accel_violation_mps2{0.0};
  double max_tire_friction_violation{0.0};  // 归一化椭圆超限量 + 合成加速度超限
  double max_articulation_violation_rad{0.0};
  double max_articulation_rate_violation_radps{0.0};
  double max_kinematic_residual{0.0};
  double max_tractor_corridor_violation_m{0.0};
  double max_trailer_corridor_violation_m{0.0};
  bool tractor_curb_collision{false};
  bool trailer_curb_collision{false};
  bool tractor_obstacle_collision{false};
  bool trailer_obstacle_collision{false};
  int worst_step_index{-1};
  double worst_time_sec{0.0};
  std::string diagnostic;
};

// 49 t 牵引半挂独立安全与动力学校验器（无状态、线程安全）
class TruckSafetyValidator {
 public:
  // 校验整条卡车轨迹的动力学界、轮胎附着椭圆、铰接防折头约束与（可选）RK4 运动学一致性
  TruckValidationReport validateKinematicsAndDynamics(
      const TruckTrajectory2D& traj,
      const TruckParameters& params,
      const TruckDynamicLimits& limits,
      bool check_kinematic_consistency = true,
      const TruckValidatorTolerance& tol = TruckValidatorTolerance{}) const;

  // 全量校验：动力学/运动学 + 牵引车与半挂车双刚体扫掠包络相对 2D 道路时空走廊、左右路沿与动/静态障碍物
  TruckValidationReport validateAgainstRoadCorridor(
      const TruckTrajectory2D& traj,
      const TruckParameters& params,
      const TruckDynamicLimits& limits,
      const TimeLayeredRoadCorridor2D& corridor,
      const ReferenceLine2D& ref_line,
      const std::vector<StaticRoadObstacle2D>& static_obstacles,
      const std::vector<RoadReachabilitySet2D>& dynamic_sets,
      bool check_kinematic_consistency = true,
      const TruckValidatorTolerance& tol = TruckValidatorTolerance{}) const;
};

}  // namespace sando_core
