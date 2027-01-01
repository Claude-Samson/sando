#include "sando_core/trajectory.hpp"

#include <Eigen/LU>

namespace sando_core {

BasisMatrices::BasisMatrices() {
  // 三次 Bézier 基（u in [0,1]，降幂 [u^3, u^2, u, 1]）
  A_pos_bezier << -1.0, 3.0, -3.0, 1.0,
                   3.0, -6.0, 3.0, 0.0,
                  -3.0, 3.0,  0.0, 0.0,
                   1.0, 0.0,  0.0, 0.0;
  A_pos_bezier_inv = A_pos_bezier.inverse();

  // 三次 MINVO 基（与原版 sando_type.hpp:234-243 精确一致）
  A_pos_minvo << -3.4416308968564117698463178385282, 6.9895481477801393310755884158425,
                 -4.4622887507045296828778191411402, 0.91437149978080234369315348885721,
                  6.6792587327074839365081970754545, -11.845989901556746914934592496138,
                  5.2523596690684613008670567069203, 0.0,
                 -6.6792587327074839365081970754545, 8.1917862965657040064115790301003,
                 -1.5981560640774179482548333908198, 0.085628500219197656306846511142794,
                  3.4416308968564117698463178385282, -3.3353445427890959784633650997421,
                  0.80808514571348655231020075007109,
                 -0.0000000000000000084567769453869345852581318467855;
  A_pos_minvo_inv = A_pos_minvo.inverse();

  // 二次 Bézier 速度基（u in [0,1]，降幂 [u^2, u, 1]）
  A_vel_bezier <<  1.0, -2.0, 1.0,
                  -2.0,  2.0, 0.0,
                   1.0,  0.0, 0.0;
  A_vel_bezier_inv = A_vel_bezier.inverse();

  // 二次 MINVO 速度基（与原版 sando_type.hpp:249-253 精确一致）
  A_vel_minvo << 1.4999999992328318931811281800037, -2.3660254034601951866889635311964,
                 0.9330127021136816189983420599674,
                -2.9999999984656637863622563600074, 2.9999999984656637863622563600074,
                 0.0,
                 1.4999999992328318931811281800037, -0.6339745950054685996732928288111,
                 0.066987297886318325490506708774774;
  A_vel_minvo_inv = A_vel_minvo.inverse();

  // 一次加速度基（Bézier 与 MINVO 一致）
  A_acc << -1.0, 1.0,
            1.0, 0.0;
  A_acc_inv = A_acc.inverse();
}

const BasisMatrices& BasisMatrices::instance() {
  static const BasisMatrices kInstance;
  return kInstance;
}

bool CubicSegment3D::isValid() const {
  return isFiniteScalar(dt) && dt > 0.0 && isFiniteVec3(a) && isFiniteVec3(b) && isFiniteVec3(c) &&
         isFiniteVec3(d);
}

Eigen::Vector3d CubicSegment3D::pos(double tau) const {
  return ((a * tau + b) * tau + c) * tau + d;
}

Eigen::Vector3d CubicSegment3D::vel(double tau) const {
  return (3.0 * a * tau + 2.0 * b) * tau + c;
}

Eigen::Vector3d CubicSegment3D::acc(double tau) const { return 6.0 * a * tau + 2.0 * b; }

Eigen::Vector3d CubicSegment3D::jerk() const { return 6.0 * a; }

Eigen::Matrix<double, 3, 4> CubicSegment3D::positionControlPoints(ControlPointBasis basis) const {
  // 归一化系数 P = [a*dt^3, b*dt^2, c*dt, d]
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  Eigen::Matrix<double, 3, 4> P;
  P.col(0) = a * dt3;
  P.col(1) = b * dt2;
  P.col(2) = c * dt;
  P.col(3) = d;

  const auto& bm = BasisMatrices::instance();
  if (basis == ControlPointBasis::kMinvo) {
    return P * bm.A_pos_minvo_inv;
  }
  return P * bm.A_pos_bezier_inv;
}

Eigen::Matrix<double, 3, 3> CubicSegment3D::velocityControlPoints(ControlPointBasis basis) const {
  // 归一化速度系数 Pv = [3*a*dt^2, 2*b*dt, c]
  const double dt2 = dt * dt;
  Eigen::Matrix<double, 3, 3> Pv;
  Pv.col(0) = 3.0 * a * dt2;
  Pv.col(1) = 2.0 * b * dt;
  Pv.col(2) = c;

  const auto& bm = BasisMatrices::instance();
  if (basis == ControlPointBasis::kMinvo) {
    return Pv * bm.A_vel_minvo_inv;
  }
  return Pv * bm.A_vel_bezier_inv;
}

Eigen::Matrix<double, 3, 2> CubicSegment3D::accelControlPoints(ControlPointBasis /*basis*/) const {
  // 归一化加速度系数 Pa = [6*a*dt, 2*b]
  Eigen::Matrix<double, 3, 2> Pa;
  Pa.col(0) = 6.0 * a * dt;
  Pa.col(1) = 2.0 * b;
  return Pa * BasisMatrices::instance().A_acc_inv;
}

CubicSegment3D CubicSegment3D::fromHermite(double dt,
                                           const Eigen::Vector3d& p0,
                                           const Eigen::Vector3d& v0,
                                           const Eigen::Vector3d& p1,
                                           const Eigen::Vector3d& v1) {
  CubicSegment3D seg;
  seg.dt = dt;
  if (!isFiniteScalar(dt) || dt <= 0.0) {
    return seg;
  }
  const double inv_dt = 1.0 / dt;
  const double inv_dt2 = inv_dt * inv_dt;
  const double inv_dt3 = inv_dt2 * inv_dt;
  seg.d = p0;
  seg.c = v0;
  seg.b = 3.0 * (p1 - p0) * inv_dt2 - (2.0 * v0 + v1) * inv_dt;
  seg.a = 2.0 * (p0 - p1) * inv_dt3 + (v0 + v1) * inv_dt2;
  return seg;
}

bool PiecewiseCubicTrajectory3D::isValid() const {
  if (!isFiniteScalar(t_start_sec) || segments.empty()) {
    return false;
  }
  for (const auto& seg : segments) {
    if (!seg.isValid()) {
      return false;
    }
  }
  if (!assigned_polytope_indices.empty() && assigned_polytope_indices.size() != segments.size()) {
    return false;
  }
  return true;
}

double PiecewiseCubicTrajectory3D::totalDurationSec() const {
  double total = 0.0;
  for (const auto& seg : segments) {
    total += seg.dt;
  }
  return total;
}

}  // namespace sando_core
