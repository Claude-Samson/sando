#include <Eigen/LU>

#include <cmath>
#include <vector>

#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::BasisMatrices;
using sando_core::ControlPointBasis;
using sando_core::CubicSegment3D;

Eigen::Vector4d cubicPowerVector(double u) { return Eigen::Vector4d(u * u * u, u * u, u, 1.0); }

Eigen::Vector3d quadraticPowerVector(double u) { return Eigen::Vector3d(u * u, u, 1.0); }

Eigen::Vector2d linearPowerVector(double u) { return Eigen::Vector2d(u, 1.0); }

CubicSegment3D makeCurvedSegment() {
  return CubicSegment3D::fromHermite(1.0, Eigen::Vector3d(0.0, 0.0, 0.0),
                                     Eigen::Vector3d(1.0, 0.0, 0.5), Eigen::Vector3d(1.0, 1.0, 0.0),
                                     Eigen::Vector3d(0.0, 1.0, 0.0));
}

std::vector<double> unitSamples() {
  std::vector<double> us;
  for (int i = 0; i <= 200; ++i) {
    us.push_back(static_cast<double>(i) / 200.0);
  }
  return us;
}

// 控制点凸包包含性（按坐标轴盒判定：basis 非负与单位分解同时得到验证）
void expectInsideControlPointBox(const Eigen::MatrixXd& points, const Eigen::Vector3d& point,
                                 double tol) {
  for (int axis = 0; axis < 3; ++axis) {
    const double lower = points.row(axis).minCoeff();
    const double upper = points.row(axis).maxCoeff();
    if (!(point(axis) >= lower - tol && point(axis) <= upper + tol)) {
      SANDO_FAIL("point leaves control point box");
    }
  }
}

}  // namespace

SANDO_TEST(trajectory_basis, basis_matrices_are_invertible) {
  const auto& bm = BasisMatrices::instance();
  const Eigen::Matrix4d identity4 = Eigen::Matrix4d::Identity();
  const Eigen::Matrix3d identity3 = Eigen::Matrix3d::Identity();
  const Eigen::Matrix2d identity2 = Eigen::Matrix2d::Identity();

  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_bezier * bm.A_pos_bezier_inv, identity4, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_minvo * bm.A_pos_minvo_inv, identity4, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_vel_bezier * bm.A_vel_bezier_inv, identity3, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_vel_minvo * bm.A_vel_minvo_inv, identity3, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_acc * bm.A_acc_inv, identity2, 1e-12);

  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_bezier_inv * bm.A_pos_bezier, identity4, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_minvo_inv * bm.A_pos_minvo, identity4, 1e-12);
}

// 列和必须为 [0,...,0,1]（单位分解：sum_j B_j(u) == 1，实现 u = 1 处的基函数和为 1）
SANDO_TEST(trajectory_basis, basis_columns_form_partition_of_unity) {
  const auto& bm = BasisMatrices::instance();
  const Eigen::Vector4d ones4 = Eigen::Vector4d::Ones();
  const Eigen::Vector3d ones3 = Eigen::Vector3d::Ones();
  const Eigen::Vector2d ones2 = Eigen::Vector2d::Ones();

  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_bezier.transpose() * ones4, Eigen::Vector4d(0.0, 0.0, 0.0, 1.0),
                          1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_pos_minvo.transpose() * ones4, Eigen::Vector4d(0.0, 0.0, 0.0, 1.0),
                          1e-9);
  SANDO_CHECK_MATRIX_NEAR(bm.A_vel_bezier.transpose() * ones3, Eigen::Vector3d(0.0, 0.0, 1.0),
                          1e-12);
  SANDO_CHECK_MATRIX_NEAR(bm.A_vel_minvo.transpose() * ones3, Eigen::Vector3d(0.0, 0.0, 1.0),
                          1e-9);
  SANDO_CHECK_MATRIX_NEAR(bm.A_acc.transpose() * ones2, Eigen::Vector2d(0.0, 1.0), 1e-12);
}

SANDO_TEST(trajectory_basis, basis_functions_nonnegative_and_partition_of_unity) {
  const auto& bm = BasisMatrices::instance();

  for (double u : unitSamples()) {
    const Eigen::Vector4d pos_basis = bm.A_pos_bezier * cubicPowerVector(u);
    const Eigen::Vector4d minvo_basis = bm.A_pos_minvo * cubicPowerVector(u);
    for (int k = 0; k < 4; ++k) {
      SANDO_CHECK(pos_basis(k) >= -1e-12);
      SANDO_CHECK(minvo_basis(k) >= -1e-9);
    }
    SANDO_CHECK_NEAR(pos_basis.sum(), 1.0, 1e-12);
    SANDO_CHECK_NEAR(minvo_basis.sum(), 1.0, 1e-9);

    const Eigen::Vector3d vel_basis = bm.A_vel_bezier * quadraticPowerVector(u);
    const Eigen::Vector3d vel_minvo_basis = bm.A_vel_minvo * quadraticPowerVector(u);
    for (int k = 0; k < 3; ++k) {
      SANDO_CHECK(vel_basis(k) >= -1e-12);
      SANDO_CHECK(vel_minvo_basis(k) >= -1e-9);
    }
    SANDO_CHECK_NEAR(vel_basis.sum(), 1.0, 1e-12);
    SANDO_CHECK_NEAR(vel_minvo_basis.sum(), 1.0, 1e-9);

    const Eigen::Vector2d acc_basis = bm.A_acc * linearPowerVector(u);
    SANDO_CHECK(acc_basis(0) >= -1e-12);
    SANDO_CHECK(acc_basis(1) >= -1e-12);
    SANDO_CHECK_NEAR(acc_basis.sum(), 1.0, 1e-12);
  }
}

SANDO_TEST(trajectory_basis, control_points_reconstruct_polynomial_and_enclose_curve) {
  const auto& bm = BasisMatrices::instance();
  const CubicSegment3D seg = makeCurvedSegment();
  SANDO_CHECK(seg.isValid());

  const ControlPointBasis bases[2] = {ControlPointBasis::kBezier, ControlPointBasis::kMinvo};
  for (ControlPointBasis basis : bases) {
    const Eigen::Matrix<double, 3, 4> pos_cps = seg.positionControlPoints(basis);
    const Eigen::Matrix<double, 3, 3> vel_cps = seg.velocityControlPoints(basis);
    const Eigen::Matrix<double, 3, 2> acc_cps = seg.accelControlPoints(basis);

    for (double u : unitSamples()) {
      const double tau = u * seg.dt;

      const Eigen::Vector4d pos_basis = bm.A_pos_bezier * cubicPowerVector(u);
      const Eigen::Vector4d minvo_basis = bm.A_pos_minvo * cubicPowerVector(u);
      const Eigen::Vector3d reconstructed_pos = pos_cps * (basis == ControlPointBasis::kMinvo ? minvo_basis : pos_basis);
      SANDO_CHECK_MATRIX_NEAR(reconstructed_pos, seg.pos(tau), 1e-12);
      expectInsideControlPointBox(pos_cps, seg.pos(tau), 1e-9);

      const Eigen::Vector3d vel_basis = bm.A_vel_bezier * quadraticPowerVector(u);
      const Eigen::Vector3d vel_minvo_basis = bm.A_vel_minvo * quadraticPowerVector(u);
      const Eigen::Vector3d reconstructed_vel = vel_cps * (basis == ControlPointBasis::kMinvo ? vel_minvo_basis : vel_basis);
      SANDO_CHECK_MATRIX_NEAR(reconstructed_vel, seg.vel(tau), 1e-12);
      expectInsideControlPointBox(vel_cps, seg.vel(tau), 1e-9);

      const Eigen::Vector2d acc_basis = bm.A_acc * linearPowerVector(u);
      const Eigen::Vector3d reconstructed_acc = acc_cps * acc_basis;
      SANDO_CHECK_MATRIX_NEAR(reconstructed_acc, seg.acc(tau), 1e-12);
      expectInsideControlPointBox(acc_cps, seg.acc(tau), 1e-9);
    }
  }
}

// 修复 P0-1：Bézier 与 MINVO 控制点必须不同，且 MINVO 单纯形体积严格更小。
SANDO_TEST(trajectory_basis, minvo_differs_from_bezier_with_smaller_simplex) {
  const CubicSegment3D seg = makeCurvedSegment();
  const Eigen::Matrix<double, 3, 4> bezier = seg.positionControlPoints(ControlPointBasis::kBezier);
  const Eigen::Matrix<double, 3, 4> minvo = seg.positionControlPoints(ControlPointBasis::kMinvo);

  const double max_diff = (bezier - minvo).cwiseAbs().maxCoeff();
  SANDO_CHECK(max_diff > 1e-3);

  const auto simplexVolume = [](const Eigen::Matrix<double, 3, 4>& cps) {
    Eigen::Matrix3d edges;
    edges.col(0) = cps.col(1) - cps.col(0);
    edges.col(1) = cps.col(2) - cps.col(0);
    edges.col(2) = cps.col(3) - cps.col(0);
    return std::abs(edges.determinant()) / 6.0;
  };

  const double bezier_volume = simplexVolume(bezier);
  const double minvo_volume = simplexVolume(minvo);
  SANDO_CHECK(bezier_volume > 1e-6);
  SANDO_CHECK(minvo_volume < bezier_volume);
}

SANDO_TEST(trajectory_basis, hermite_segment_endpoints_and_validation) {
  const Eigen::Vector3d p0(1.0, -2.0, 0.5);
  const Eigen::Vector3d v0(0.3, 0.0, -0.2);
  const Eigen::Vector3d p1(4.0, 1.0, 2.5);
  const Eigen::Vector3d v1(-0.1, 0.7, 0.0);
  const double dt = 0.7;

  const CubicSegment3D seg = CubicSegment3D::fromHermite(dt, p0, v0, p1, v1);
  SANDO_CHECK(seg.isValid());
  SANDO_CHECK_MATRIX_NEAR(seg.pos(0.0), p0, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(seg.vel(0.0), v0, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(seg.pos(dt), p1, 1e-12);
  SANDO_CHECK_MATRIX_NEAR(seg.vel(dt), v1, 1e-12);

  SANDO_CHECK(!CubicSegment3D::fromHermite(0.0, p0, v0, p1, v1).isValid());
  SANDO_CHECK(!CubicSegment3D::fromHermite(-0.5, p0, v0, p1, v1).isValid());
  SANDO_CHECK(!CubicSegment3D::fromHermite(std::nan(""), p0, v0, p1, v1).isValid());

  CubicSegment3D nan_segment = seg;
  nan_segment.b.y() = std::nan("");
  SANDO_CHECK(!nan_segment.isValid());

  CubicSegment3D zero_dt = seg;
  zero_dt.dt = 0.0;
  SANDO_CHECK(!zero_dt.isValid());
}

SANDO_TEST_MAIN()
