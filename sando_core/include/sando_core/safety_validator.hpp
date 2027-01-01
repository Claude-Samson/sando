#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

enum class DynamicNormType : int {
  kLinf = 0,
  kL1 = 1,
  kL2 = 2,
};

struct DynamicLimits3D {
  DynamicNormType norm_type{DynamicNormType::kLinf};
  Eigen::Vector3d max_vel_mps{5.0, 5.0, 5.0};
  Eigen::Vector3d max_accel_mps2{20.0, 20.0, 20.0};
  Eigen::Vector3d max_jerk_mps3{100.0, 100.0, 100.0};

  bool isValid() const {
    return isNonNegativeFiniteVec3(max_vel_mps) && isNonNegativeFiniteVec3(max_accel_mps2) &&
           isNonNegativeFiniteVec3(max_jerk_mps3) && max_vel_mps.minCoeff() > 0.0 &&
           max_accel_mps2.minCoeff() > 0.0 && max_jerk_mps3.minCoeff() > 0.0;
  }
};

struct ValidatorTolerance {
  double corridor_tol{1e-6};
  double dynamic_tol{1e-6};
  double continuity_tol{1e-5};
  double obstacle_tol{1e-6};
};

// 独立安全校验器（无状态、线程安全）
class SafetyValidator {
 public:
  // 校验走廊自身结构合法性：非空时间层、非空多面体、且相邻时间层存在非空交集（精确 3D LP）
  ValidationReport validateCorridor(const TimeLayeredCorridor& corridor,
                                    double tol = 1e-9) const;

  // 校验分段三次轨迹：
  // 1. 走廊时间轴与段数匹配；
  // 2. 控制点凸包证书（Bézier 或 MINVO）+ 密集采样双重走廊包含校验；
  // 3. 动力学界（Linf / L1 / L2，控制点 + 采样双重校验）；
  // 4. 相邻段位置/速度/加速度 C^2 连续性校验；
  // 5. 对应时间层 ReachabilitySet 障碍物盒零侵入校验。
  ValidationReport validateTrajectory(const PiecewiseCubicTrajectory3D& traj,
                                      const TimeLayeredCorridor& corridor,
                                      const std::vector<ReachabilitySet>& reach_sets,
                                      const DynamicLimits3D& limits,
                                      ControlPointBasis basis,
                                      double sample_dt,
                                      const ValidatorTolerance& tol = ValidatorTolerance{}) const;
};

}  // namespace sando_core
