#pragma once

#include <Eigen/Core>
#include <string>

#include "sando_core/polytope.hpp"
#include "sando_core/safety_validator.hpp"
#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

struct KinematicState3D {
  Eigen::Vector3d pos{Eigen::Vector3d::Zero()};
  Eigen::Vector3d vel{Eigen::Vector3d::Zero()};
  Eigen::Vector3d acc{Eigen::Vector3d::Zero()};
  double yaw_rad{0.0};

  bool isValid() const {
    return isFiniteVec3(pos) && isFiniteVec3(vel) && isFiniteVec3(acc) && isFiniteScalar(yaw_rad);
  }
};

struct SolverConfig {
  int num_segments{5};
  double interpolation_dt_sec{0.01};
  DynamicLimits3D dynamic_limits{};
  ControlPointBasis basis{ControlPointBasis::kBezier};
  double max_comp_time_sec{0.1};
  double jerk_smooth_weight{10.0};
  int num_threads{1};
  std::string backend_name{"reference"};

  bool isValid() const {
    return num_segments > 0 && isFiniteScalar(interpolation_dt_sec) && interpolation_dt_sec > 0.0 &&
           dynamic_limits.isValid() && isFiniteScalar(max_comp_time_sec) &&
           max_comp_time_sec > 0.0 && isFiniteScalar(jerk_smooth_weight) &&
           jerk_smooth_weight >= 0.0 && num_threads > 0;
  }
};

struct SolveRequest {
  KinematicState3D start_state{};
  KinematicState3D goal_state{};
  TimeLayeredCorridor corridor{};
  double time_allocation_factor{1.0};

  bool isValid() const {
    return start_state.isValid() && goal_state.isValid() && corridor.time_grid.isValid() &&
           isFiniteScalar(time_allocation_factor) && time_allocation_factor > 0.0;
  }
};

struct SolveTimingBreakdown {
  double setup_ms{0.0};
  double optimize_ms{0.0};
  double postprocess_ms{0.0};
  double total_ms{0.0};
};

struct SolveResult {
  StatusCode status{StatusCode::kNotImplemented};
  PiecewiseCubicTrajectory3D trajectory{};
  double objective_value{0.0};
  double factor_used{0.0};
  SolveTimingBreakdown timing{};
  std::string message{};
};

// 零 Gurobi / 零 ROS 依赖的纯虚轨迹求解器接口。
// 线程安全契约：同一实例不允许并发调用 solve()；requestAbort()/resetAbort() 必须线程安全（atomic）。
class ITrajectorySolver {
 public:
  virtual ~ITrajectorySolver() = default;

  virtual StatusCode initialize(const SolverConfig& cfg) = 0;
  virtual StatusCode solve(const SolveRequest& req, SolveResult& out) = 0;
  virtual void requestAbort() = 0;
  virtual void resetAbort() = 0;
  virtual bool isAbortRequested() const = 0;
};

}  // namespace sando_core
