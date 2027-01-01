#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/types.hpp"

namespace sando_core {

enum class ControlPointBasis : int {
  kBezier = 0,
  kMinvo = 1,
};

// 预计算 Bézier 与 MINVO 多项式基矩阵（归一化 u in [0,1]，降幂 [u^k, ..., 1]^T）
struct BasisMatrices {
  Eigen::Matrix<double, 4, 4> A_pos_bezier;
  Eigen::Matrix<double, 4, 4> A_pos_bezier_inv;
  Eigen::Matrix<double, 4, 4> A_pos_minvo;
  Eigen::Matrix<double, 4, 4> A_pos_minvo_inv;

  Eigen::Matrix<double, 3, 3> A_vel_bezier;
  Eigen::Matrix<double, 3, 3> A_vel_bezier_inv;
  Eigen::Matrix<double, 3, 3> A_vel_minvo;
  Eigen::Matrix<double, 3, 3> A_vel_minvo_inv;

  Eigen::Matrix<double, 2, 2> A_acc;
  Eigen::Matrix<double, 2, 2> A_acc_inv;

  static const BasisMatrices& instance();

 private:
  BasisMatrices();
};

// 单段三次多项式 p(tau) = a*tau^3 + b*tau^2 + c*tau + d, tau in [0, dt]
struct CubicSegment3D {
  double dt{0.0};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()};
  Eigen::Vector3d b{Eigen::Vector3d::Zero()};
  Eigen::Vector3d c{Eigen::Vector3d::Zero()};
  Eigen::Vector3d d{Eigen::Vector3d::Zero()};

  bool isValid() const;

  Eigen::Vector3d pos(double tau) const;
  Eigen::Vector3d vel(double tau) const;
  Eigen::Vector3d acc(double tau) const;
  Eigen::Vector3d jerk() const;

  // 显式返回位置(3x4)、速度(3x3)、加速度(3x2)控制点矩阵（列向量为各控制点）
  Eigen::Matrix<double, 3, 4> positionControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 3, 3> velocityControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 3, 2> accelControlPoints(ControlPointBasis basis) const;

  // 从起止位置与速度构造 Hermite 三次段（便捷构造，用于测试与参考生成）
  static CubicSegment3D fromHermite(double dt,
                                    const Eigen::Vector3d& p0,
                                    const Eigen::Vector3d& v0,
                                    const Eigen::Vector3d& p1,
                                    const Eigen::Vector3d& v1);
};

struct PiecewiseCubicTrajectory3D {
  double t_start_sec{0.0};
  std::vector<CubicSegment3D> segments;
  std::vector<int> assigned_polytope_indices;  // 可选：每段显式分配的走廊多面体索引 p_n

  bool isValid() const;
  double totalDurationSec() const;
};

}  // namespace sando_core
