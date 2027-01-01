#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::ConvexPolygon2D;
using sando_core::FrenetPoint2D;
using sando_core::HalfspacePolytope2D;
using sando_core::kPi;
using sando_core::ReferenceLine2D;
using sando_core::StatusCode;

constexpr int kHeadingSamples = 1000;
constexpr double kInf = std::numeric_limits<double>::infinity();

// 轴对齐矩形走廊：x in [xmin, xmax], y in [ymin, ymax]，A 行为单位法向量
HalfspacePolytope2D makeRectPolytope(double xmin, double xmax, double ymin, double ymax) {
  HalfspacePolytope2D poly;
  poly.A.resize(4, 2);
  poly.b.resize(4);
  poly.A << 1.0, 0.0, -1.0, 0.0, 0.0, 1.0, 0.0, -1.0;
  poly.b << xmax, -xmin, ymax, -ymin;
  poly.interior_seed = Eigen::Vector2d(0.5 * (xmin + xmax), 0.5 * (ymin + ymax));
  return poly;
}

// 非对称整车局部包络：前悬 4.5 m、后悬 1.5 m、半宽 1.25 m
ConvexPolygon2D makeEgoFootprint() {
  return ConvexPolygon2D::fromAsymmetricBox(4.5, 1.5, 1.25);
}

double headingSampleAt(double heading_min, double heading_max, int index) {
  const double ratio = static_cast<double>(index) / static_cast<double>(kHeadingSamples - 1);
  return heading_min + (heading_max - heading_min) * ratio;
}

// 单个航向下整车包络在单位法向上的支撑值
 double footprintSupportAt(const ConvexPolygon2D& footprint,
                          const Eigen::Vector2d& unit_normal,
                          double heading_rad) {
  const Eigen::Matrix2d rot = sando_core::rotation2D(heading_rad);
  double best = -kInf;
  for (const auto& v : footprint.vertices) {
    best = std::max(best, unit_normal.dot(rot * v));
  }
  return best;
}

struct SupportProbe {
  double sup{-kInf};
  double heading_rad{0.0};
};

// 与库内实现无关的参考支撑函数上界：
// 每个顶点的支撑是 rho * cos(psi + phi - theta_n)，其无约束最大点 psi* = theta_n - phi；
// 因此区间上的精确上界只能取自 {区间端点, 落在区间内的 psi*(+2*pi*k)}。
SupportProbe referenceSupportMax(const ConvexPolygon2D& footprint,
                                 const Eigen::Vector2d& normal,
                                 double heading_min,
                                 double heading_max) {
  const Eigen::Vector2d n = normal.normalized();
  const double theta_n = std::atan2(n.y(), n.x());
  SupportProbe out;
  auto consider = [&](double psi) {
    const double value = footprintSupportAt(footprint, n, psi);
    if (value > out.sup) {
      out.sup = value;
      out.heading_rad = psi;
    }
  };
  consider(heading_min);
  consider(heading_max);
  for (const auto& v : footprint.vertices) {
    const double rho = v.norm();
    if (rho <= 1e-15) {
      continue;
    }
    const double phi = std::atan2(v.y(), v.x());
    const double psi_star = theta_n - phi;
    for (int k = -2; k <= 2; ++k) {
      const double candidate = psi_star + 2.0 * kPi * static_cast<double>(k);
      if (candidate >= heading_min && candidate <= heading_max) {
        consider(candidate);
      }
    }
  }
  return out;
}

// 圆弧路点：theta in [0, angle_span]，mirror 为 true 时镜像到 y 负半轴（顺时针弯道）
std::vector<Eigen::Vector2d> arcWaypoints(double radius,
                                          double angle_span,
                                          int steps,
                                          bool mirror) {
  std::vector<Eigen::Vector2d> points;
  points.reserve(static_cast<std::size_t>(steps) + 1);
  for (int k = 0; k <= steps; ++k) {
    const double theta = angle_span * static_cast<double>(k) / static_cast<double>(steps);
    const double y = radius * std::sin(theta);
    points.push_back(Eigen::Vector2d(radius * std::cos(theta), mirror ? -y : y));
  }
  return points;
}

}  // namespace

// 1) 凸多边形合法性（CCW 正面积 / 顺时针 / 非凸 / NaN / 少于 3 点）与两种包络构造。
SANDO_TEST(road_geometry_2d, convex_polygon2d_validation_and_constructors) {
  ConvexPolygon2D ccw;
  ccw.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(2.0, 0.0),
                  Eigen::Vector2d(2.0, 2.0), Eigen::Vector2d(0.0, 2.0)};
  SANDO_CHECK(ccw.isValid());
  SANDO_CHECK_NEAR(ccw.signedArea(), 4.0, 1e-12);
  SANDO_CHECK(ccw.contains(Eigen::Vector2d(1.0, 1.0), 1e-12));
  SANDO_CHECK(ccw.contains(Eigen::Vector2d(2.0, 1.0), 1e-12));
  SANDO_CHECK(!ccw.contains(Eigen::Vector2d(2.0 + 1e-6, 1.0), 1e-9));
  SANDO_CHECK_NEAR(ccw.supportMax(Eigen::Vector2d(1.0, 0.0)), 2.0, 1e-12);
  SANDO_CHECK_NEAR(ccw.supportMin(Eigen::Vector2d(1.0, 0.0)), 0.0, 1e-12);

  ConvexPolygon2D cw;
  cw.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.0, 2.0),
                 Eigen::Vector2d(2.0, 2.0), Eigen::Vector2d(2.0, 0.0)};
  SANDO_CHECK_NEAR(cw.signedArea(), -4.0, 1e-12);
  SANDO_CHECK(!cw.isValid());
  SANDO_CHECK(!cw.contains(Eigen::Vector2d(1.0, 1.0), 1e-9));

  ConvexPolygon2D reflex;
  reflex.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(2.0, 0.0),
                     Eigen::Vector2d(1.0, 0.5), Eigen::Vector2d(0.0, 2.0)};
  SANDO_CHECK(!reflex.isValid());

  ConvexPolygon2D collinear;
  collinear.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(1.0, 0.0),
                        Eigen::Vector2d(2.0, 0.0)};
  SANDO_CHECK(!collinear.isValid());

  ConvexPolygon2D too_few;
  too_few.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(1.0, 0.0)};
  SANDO_CHECK(!too_few.isValid());
  SANDO_CHECK_NEAR(too_few.signedArea(), 0.0, 1e-15);

  ConvexPolygon2D with_nan;
  with_nan.vertices = {Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(std::nan(""), 0.0),
                       Eigen::Vector2d(1.0, 1.0)};
  SANDO_CHECK(!with_nan.isValid());
  SANDO_CHECK(!with_nan.contains(Eigen::Vector2d(0.2, 0.2), 1e-9));

  // fromOrientedBox：面积 = 4 * hl * hw，CCW 顺序
  const ConvexPolygon2D box = ConvexPolygon2D::fromOrientedBox(
      Eigen::Vector2d(1.0, -2.0), 0.4, 2.0, 1.0);
  SANDO_CHECK(box.isValid());
  SANDO_CHECK_NEAR(box.signedArea(), 8.0, 1e-12);
  const Eigen::Vector2d axis_x = sando_core::rotation2D(0.4).col(0);
  const Eigen::Vector2d axis_y = sando_core::rotation2D(0.4).col(1);
  SANDO_CHECK_NEAR(box.supportMax(axis_x), Eigen::Vector2d(1.0, -2.0).dot(axis_x) + 2.0, 1e-12);
  SANDO_CHECK_NEAR(box.supportMax(axis_y), Eigen::Vector2d(1.0, -2.0).dot(axis_y) + 1.0, 1e-12);
  SANDO_CHECK_NEAR(box.supportMin(axis_x), Eigen::Vector2d(1.0, -2.0).dot(axis_x) - 2.0, 1e-12);
  SANDO_CHECK(ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d(0.0, 0.0), 0.0, 0.0, 1.0)
                   .isValid() == false);

  // transformed 与直接构造同姿态箱体互为子集
  const Eigen::Matrix2d rot = sando_core::rotation2D(0.7);
  const ConvexPolygon2D local = ConvexPolygon2D::fromAsymmetricBox(4.5, 1.5, 1.25);
  SANDO_CHECK(local.isValid());
  SANDO_CHECK_NEAR(local.signedArea(), 15.0, 1e-12);
  SANDO_CHECK_NEAR(local.supportMax(Eigen::Vector2d(1.0, 0.0)), 4.5, 1e-12);
  SANDO_CHECK_NEAR(local.supportMin(Eigen::Vector2d(1.0, 0.0)), -1.5, 1e-12);
  SANDO_CHECK_NEAR(local.supportMax(Eigen::Vector2d(0.0, 1.0)), 1.25, 1e-12);
  SANDO_CHECK(local.contains(Eigen::Vector2d(4.49, 0.0), 1e-12));
  SANDO_CHECK(!local.contains(Eigen::Vector2d(4.51, 0.0), 1e-9));
  SANDO_CHECK(local.contains(Eigen::Vector2d(-1.49, 0.0), 1e-12));
  SANDO_CHECK(!local.contains(Eigen::Vector2d(-1.51, 0.0), 1e-9));

  const Eigen::Vector2d pos(3.0, 4.0);
  const ConvexPolygon2D world = local.transformed(pos, 0.7);
  SANDO_CHECK(world.isValid());
  SANDO_CHECK_NEAR(world.signedArea(), 15.0, 1e-9);
  for (const auto& v : local.vertices) {
    SANDO_CHECK(world.contains(pos + rot * v, 1e-12));
  }
  SANDO_CHECK(!world.contains(pos + rot * Eigen::Vector2d(4.6, 0.0), 1e-9));

  // 非对称包络的非法参数
  SANDO_CHECK(!ConvexPolygon2D::fromAsymmetricBox(0.0, 0.0, 1.0).isValid());
  SANDO_CHECK(!ConvexPolygon2D::fromAsymmetricBox(4.5, 1.5, 0.0).isValid());
  SANDO_CHECK(!ConvexPolygon2D::fromAsymmetricBox(std::nan(""), 1.5, 1.0).isValid());
}

// 2) SAT 多边形相交（分离 / 重叠 / 切边 / 角接触）与线段相关精确最近点。
SANDO_TEST(road_geometry_2d, sat_intersection_and_segment_closest_point) {
  const ConvexPolygon2D box = ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d(0.0, 0.0), 0.0,
                                                              2.0, 1.0);
  SANDO_CHECK(box.isValid());
  const ConvexPolygon2D far_box =
      ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d(10.0, 0.0), 0.0, 2.0, 1.0);
  const ConvexPolygon2D overlapping =
      ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d(3.0, 0.0), 0.0, 2.0, 1.0);
  const ConvexPolygon2D edge_touch =
      ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d(4.0, 0.0), 0.0, 2.0, 1.0);

  SANDO_CHECK(!ConvexPolygon2D::intersects(box, far_box));
  SANDO_CHECK(ConvexPolygon2D::intersects(box, overlapping));
  // 边恰好相切：x = 2 处接触，SAT 在容差内不得判为分离
  SANDO_CHECK(ConvexPolygon2D::intersects(box, edge_touch, 0.0));

  // 角点接触：三角包络仅与箱体角点 (2, 1) 相交
  ConvexPolygon2D corner_touch;
  corner_touch.vertices = {Eigen::Vector2d(2.0, 1.0), Eigen::Vector2d(3.0, 0.5),
                           Eigen::Vector2d(3.0, 2.0)};
  SANDO_CHECK(corner_touch.isValid());
  SANDO_CHECK(ConvexPolygon2D::intersects(box, corner_touch, 0.0));

  ConvexPolygon2D invalid_box;
  SANDO_CHECK(!ConvexPolygon2D::intersects(box, invalid_box));

  // 线段与多边形
  SANDO_CHECK(ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(-3.0, 0.0),
                                                 Eigen::Vector2d(3.0, 0.0)));
  SANDO_CHECK(ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(2.0, -1.0),
                                                 Eigen::Vector2d(2.0, 1.0), 0.0));
  SANDO_CHECK(!ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(2.001, -1.0),
                                                  Eigen::Vector2d(2.001, 1.0), 0.0));
  SANDO_CHECK(ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(0.5, 0.5),
                                                 Eigen::Vector2d(0.5, 0.5)));
  SANDO_CHECK(!ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(3.0, 3.0),
                                                  Eigen::Vector2d(3.0, 3.0)));
  SANDO_CHECK(!ConvexPolygon2D::intersectsSegment(box, Eigen::Vector2d(std::nan(""), 0.0),
                                                  Eigen::Vector2d(1.0, 0.0)));

  // 线段-线段精确最近点：垂直、平行、共线重叠、零长、相交
  Eigen::Vector2d xa = Eigen::Vector2d::Zero();
  Eigen::Vector2d xb = Eigen::Vector2d::Zero();
  double dist = ConvexPolygon2D::closestSegmentToSegment(
      Eigen::Vector2d(0.0, 3.0), Eigen::Vector2d(0.0, 5.0), Eigen::Vector2d(-1.0, 1.0),
      Eigen::Vector2d(1.0, 1.0), xa, xb);
  SANDO_CHECK_NEAR(dist, 2.0, 1e-12);
  SANDO_CHECK_NEAR((xa - Eigen::Vector2d(0.0, 3.0)).norm(), 0.0, 1e-12);
  SANDO_CHECK_NEAR((xb - Eigen::Vector2d(0.0, 1.0)).norm(), 0.0, 1e-12);

  dist = ConvexPolygon2D::closestSegmentToSegment(
      Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(4.0, 0.0), Eigen::Vector2d(0.0, 2.0),
      Eigen::Vector2d(4.0, 2.0), xa, xb);
  SANDO_CHECK_NEAR(dist, 2.0, 1e-12);
  SANDO_CHECK_NEAR((xa - xb).norm(), 2.0, 1e-12);
  SANDO_CHECK(std::abs(xa.y()) <= 1e-12 && std::abs(xb.y() - 2.0) <= 1e-12);

  dist = ConvexPolygon2D::closestSegmentToSegment(
      Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(4.0, 0.0), Eigen::Vector2d(2.0, 0.0),
      Eigen::Vector2d(6.0, 0.0), xa, xb);
  SANDO_CHECK_NEAR(dist, 0.0, 1e-12);

  dist = ConvexPolygon2D::closestSegmentToSegment(
      Eigen::Vector2d(1.0, 1.0), Eigen::Vector2d(1.0, 1.0), Eigen::Vector2d(4.0, 1.0),
      Eigen::Vector2d(4.0, 5.0), xa, xb);
  SANDO_CHECK_NEAR(dist, 3.0, 1e-12);
  SANDO_CHECK_NEAR((xb - Eigen::Vector2d(4.0, 1.0)).norm(), 0.0, 1e-12);

  dist = ConvexPolygon2D::closestSegmentToSegment(
      Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(2.0, 2.0), Eigen::Vector2d(0.0, 2.0),
      Eigen::Vector2d(2.0, 0.0), xa, xb);
  SANDO_CHECK_NEAR(dist, 0.0, 1e-12);
  SANDO_CHECK_NEAR((xa - Eigen::Vector2d(1.0, 1.0)).norm(), 0.0, 1e-12);

  // 线段-多边形最近点：外部垂直 2 m、相交返回 0、内部返回 0
  Eigen::Vector2d x_seg = Eigen::Vector2d::Zero();
  Eigen::Vector2d q_poly = Eigen::Vector2d::Zero();
  dist = ConvexPolygon2D::closestSegmentToPolygon(Eigen::Vector2d(0.0, 3.0),
                                                  Eigen::Vector2d(0.0, 5.0), box, x_seg, q_poly);
  SANDO_CHECK_NEAR(dist, 2.0, 1e-12);
  SANDO_CHECK_NEAR((x_seg - Eigen::Vector2d(0.0, 3.0)).norm(), 0.0, 1e-12);
  SANDO_CHECK_NEAR((q_poly - Eigen::Vector2d(0.0, 1.0)).norm(), 0.0, 1e-12);
  SANDO_CHECK(box.contains(q_poly, 1e-12));

  dist = ConvexPolygon2D::closestSegmentToPolygon(Eigen::Vector2d(-3.0, 0.0),
                                                  Eigen::Vector2d(3.0, 0.0), box, x_seg, q_poly);
  SANDO_CHECK_NEAR(dist, 0.0, 1e-12);

  dist = ConvexPolygon2D::closestSegmentToPolygon(Eigen::Vector2d(-0.5, 0.2),
                                                  Eigen::Vector2d(0.5, -0.2), box, x_seg, q_poly);
  SANDO_CHECK_NEAR(dist, 0.0, 1e-12);
  // 相交分支只保证距离为 0；最近点输出为线段中点而非真实接触点，不作坐标断言
}

// 3) HalfspacePolytope2D 的 2D Seidel LP：非空性、交集、单点角接触与矛盾半空间。
SANDO_TEST(road_geometry_2d, halfspace_polytope2d_seidel_lp_nonemptiness_and_intersection) {
  const HalfspacePolytope2D unit_square = makeRectPolytope(0.0, 1.0, 0.0, 1.0);
  SANDO_CHECK(unit_square.isValid());
  Eigen::Vector2d witness = Eigen::Vector2d::Zero();
  SANDO_CHECK(unit_square.isNonEmpty(&witness));
  SANDO_CHECK(unit_square.contains(witness, 1e-9));
  SANDO_CHECK_NEAR(unit_square.maxViolation(Eigen::Vector2d(0.5, 0.5)), -0.5, 1e-12);
  SANDO_CHECK(!unit_square.contains(Eigen::Vector2d(1.5, 0.5), 1e-12));

  // 内部种子不在可行域内，必须走 Seidel LP 找见证点
  HalfspacePolytope2D shifted = makeRectPolytope(5.0, 6.0, 5.0, 6.0);
  shifted.interior_seed = Eigen::Vector2d(0.0, 0.0);
  SANDO_CHECK(shifted.isValid());
  witness = Eigen::Vector2d::Zero();
  SANDO_CHECK(shifted.isNonEmpty(&witness));
  SANDO_CHECK(witness.x() >= 5.0 - 1e-9 && witness.x() <= 6.0 + 1e-9);
  SANDO_CHECK(witness.y() >= 5.0 - 1e-9 && witness.y() <= 6.0 + 1e-9);

  // 矛盾半空间：x <= 0 且 x >= 1
  HalfspacePolytope2D contradictory;
  contradictory.A.resize(2, 2);
  contradictory.A << 1.0, 0.0, -1.0, 0.0;
  contradictory.b.resize(2);
  contradictory.b << 0.0, -1.0;
  contradictory.interior_seed = Eigen::Vector2d::Zero();
  SANDO_CHECK(contradictory.isValid());
  SANDO_CHECK(!contradictory.isNonEmpty());

  // 交集：分离 / 重叠 / 精确单点角接触 / 包含
  const HalfspacePolytope2D separated = makeRectPolytope(2.0, 3.0, 2.0, 3.0);
  const HalfspacePolytope2D overlapping = makeRectPolytope(0.5, 2.5, 0.5, 2.5);
  const HalfspacePolytope2D corner_contact = makeRectPolytope(1.0, 2.0, 1.0, 2.0);
  const HalfspacePolytope2D small_inside = makeRectPolytope(0.25, 0.75, 0.25, 0.75);

  SANDO_CHECK(!HalfspacePolytope2D::intersects(unit_square, separated));
  SANDO_CHECK(HalfspacePolytope2D::intersects(unit_square, overlapping));
  witness = Eigen::Vector2d::Zero();
  SANDO_CHECK(HalfspacePolytope2D::intersects(unit_square, corner_contact, &witness));
  SANDO_CHECK_NEAR((witness - Eigen::Vector2d(1.0, 1.0)).norm(), 0.0, 1e-6);
  SANDO_CHECK(HalfspacePolytope2D::intersects(unit_square, small_inside));
  SANDO_CHECK(!HalfspacePolytope2D::intersects(unit_square, contradictory));

  // 非法多面体
  HalfspacePolytope2D empty_matrix;
  SANDO_CHECK(!empty_matrix.isValid());
  SANDO_CHECK(!empty_matrix.isNonEmpty());
  SANDO_CHECK(!HalfspacePolytope2D::intersects(unit_square, empty_matrix));

  HalfspacePolytope2D zero_normal = unit_square;
  zero_normal.A.row(0) = Eigen::RowVector2d::Zero();
  SANDO_CHECK(!zero_normal.isValid());

  HalfspacePolytope2D nan_bound = unit_square;
  nan_bound.b(1) = std::nan("");
  SANDO_CHECK(!nan_bound.isValid());
  SANDO_CHECK(std::isinf(unit_square.maxViolation(Eigen::Vector2d(std::nan(""), 0.0))));
}

// 4) 航向区间精确 Minkowski 内缩引理：内缩后参考点 + 区间内 1000 个航向的整车包络 100% 落在原始走廊内。
SANDO_TEST(road_geometry_2d, footprint_erosion_heading_interval_containment) {
  const ConvexPolygon2D footprint = makeEgoFootprint();
  const double heading_cases[][2] = {{2.9, 3.4}, {-0.3, 0.3}, {-2.6, 3.4}, {-kPi, kPi}};

  for (const auto& heading_case : heading_cases) {
    const double heading_min = heading_case[0];
    const double heading_max = heading_case[1];
    const HalfspacePolytope2D raw = makeRectPolytope(-40.0, 40.0, -6.0, 6.0);
    const HalfspacePolytope2D eroded =
        raw.erodeByFootprint(footprint, heading_min, heading_max);
    SANDO_CHECK(eroded.isValid());
    SANDO_CHECK(eroded.isNonEmpty());
    SANDO_CHECK_EQ(eroded.A.rows(), raw.A.rows());

    for (Eigen::Index row = 0; row < eroded.A.rows(); ++row) {
      const Eigen::Vector2d unit_normal = eroded.A.row(row).transpose().normalized();
      // 内缩是缩紧：每个墙面都向走廊内部平移
      SANDO_CHECK(eroded.b(row) <= raw.b(row) / raw.A.row(row).norm() + 1e-12);

      const Eigen::Vector2d p_on_wall = eroded.b(row) * unit_normal;
      SANDO_CHECK(eroded.contains(p_on_wall, 1e-9));
      for (int i = 0; i < kHeadingSamples; ++i) {
        const double psi = headingSampleAt(heading_min, heading_max, i);
        const ConvexPolygon2D world = footprint.transformed(p_on_wall, psi);
        SANDO_CHECK(raw.maxFootprintViolation(world) <= 1e-9);
      }
    }

    // 内缩结果见证点（内部点）同样对全部航向安全
    SANDO_CHECK(eroded.contains(eroded.interior_seed, 1e-9));
    for (int i = 0; i < kHeadingSamples; i += 7) {
      const double psi = headingSampleAt(heading_min, heading_max, i);
      SANDO_CHECK(raw.maxFootprintViolation(footprint.transformed(eroded.interior_seed, psi)) <=
                  1e-9);
    }
  }

  // 非对称整车包络：相同纵/横外廓的对称箱体无法覆盖前后悬偏置，内缩量必须严格更大
  const HalfspacePolytope2D raw = makeRectPolytope(-40.0, 40.0, -6.0, 6.0);
  const HalfspacePolytope2D eroded = raw.erodeByFootprint(footprint, 2.9, 3.4);
  const HalfspacePolytope2D symmetric =
      raw.erodeByFootprint(ConvexPolygon2D::fromOrientedBox(Eigen::Vector2d::Zero(), 0.0, 3.0, 1.25),
                           2.9, 3.4);
  SANDO_CHECK(eroded.isValid());
  SANDO_CHECK(symmetric.isValid());
  SANDO_CHECK(raw.b(2) - eroded.b(2) > raw.b(2) - symmetric.b(2) + 0.2);

  // 航向完全确定时内缩量等于该姿态的真实支撑值
  const HalfspacePolytope2D single = raw.erodeByFootprint(footprint, 0.7, 0.7);
  SANDO_CHECK(single.isValid());
  for (Eigen::Index row = 0; row < raw.A.rows(); ++row) {
    const Eigen::Vector2d unit_normal = raw.A.row(row).transpose().normalized();
    SANDO_CHECK_NEAR(raw.b(row) - single.b(row),
                     footprintSupportAt(footprint, unit_normal, 0.7), 1e-12);
  }
}

// 5) 解析上界紧性：内缩量 == 精确支撑上界；边界点恰好接触；外移 1e-6 立即侵入；不可行区间被拒绝。
SANDO_TEST(road_geometry_2d, footprint_erosion_tightness_and_infeasible_inputs) {
  const ConvexPolygon2D footprint = makeEgoFootprint();
  const double heading_cases[][2] = {
      {2.9, 3.4}, {-0.3, 0.3}, {0.7, 0.7}, {2.6, 3.6}, {-kPi, kPi}};

  for (const auto& heading_case : heading_cases) {
    const double heading_min = heading_case[0];
    const double heading_max = heading_case[1];
    const HalfspacePolytope2D raw = makeRectPolytope(-40.0, 40.0, -6.0, 6.0);
    const HalfspacePolytope2D eroded = raw.erodeByFootprint(footprint, heading_min, heading_max);
    SANDO_CHECK(eroded.isValid());

    for (Eigen::Index row = 0; row < raw.A.rows(); ++row) {
      const double row_norm = raw.A.row(row).norm();
      const Eigen::Vector2d unit_normal = raw.A.row(row).transpose() / row_norm;
      const double offset = raw.b(row) / row_norm - eroded.b(row);
      const SupportProbe reference =
          referenceSupportMax(footprint, unit_normal, heading_min, heading_max);

      // 解析内缩量恰为上界（无额外保守量）
      SANDO_CHECK_NEAR(offset, reference.sup, 1e-10);

      // 1000 点密集采样必须落在解析上界下方且足够贴近
      double grid_max = -kInf;
      for (int i = 0; i < kHeadingSamples; ++i) {
        grid_max = std::max(
            grid_max,
            footprintSupportAt(footprint, unit_normal,
                               headingSampleAt(heading_min, heading_max, i)));
      }
      SANDO_CHECK(grid_max <= offset + 1e-12);
      SANDO_CHECK(grid_max >= offset - 1e-4);

      // 紧性：内缩墙面上的点在参考最坏航向下恰好接触原始墙面
      const Eigen::Vector2d p_on_wall = eroded.b(row) * unit_normal;
      SANDO_CHECK(eroded.contains(p_on_wall, 1e-9));
      const double contact =
          raw.maxFootprintViolation(footprint.transformed(p_on_wall, reference.heading_rad));
      SANDO_CHECK_NEAR(contact, 0.0, 1e-9);

      // 外移 1e-6 m 后同一航向立即违反原始走廊（内缩不多留余量）
      const Eigen::Vector2d p_outside = (eroded.b(row) + 1e-6) * unit_normal;
      SANDO_CHECK(raw.maxFootprintViolation(footprint.transformed(p_outside,
                                                                 reference.heading_rad)) > 5e-7);
    }
  }

  // 反例 1：走廊半宽 3 m 无法承受全向（2*pi）航向不确定度（最大顶点半径 4.670 m）
  const HalfspacePolytope2D narrow = makeRectPolytope(-40.0, 40.0, -3.0, 3.0);
  SANDO_CHECK(!narrow.erodeByFootprint(footprint, -kPi, kPi).isValid());

  // 反例 2：航向区间反向 / NaN / 非法包络
  SANDO_CHECK(!narrow.erodeByFootprint(footprint, 1.0, 0.5).isValid());
  SANDO_CHECK(!narrow.erodeByFootprint(footprint, std::nan(""), 0.5).isValid());
  SANDO_CHECK(!narrow.erodeByFootprint(ConvexPolygon2D{}, 0.0, 0.5).isValid());
}

// 6) 直线参考线：Frenet/Cartesian 往返、路沿折线、非法输入拦截。
SANDO_TEST(road_geometry_2d, reference_line2d_straight_roundtrip_and_boundaries) {
  const std::vector<Eigen::Vector2d> waypoints{Eigen::Vector2d(0.0, 0.0),
                                               Eigen::Vector2d(10.0, 0.0),
                                               Eigen::Vector2d(20.0, 0.0)};
  ReferenceLine2D ref;
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints, {3.5, 3.5, 3.5}, {3.0, 3.0, 3.0}, ref),
                     StatusCode::kOk);
  SANDO_CHECK(ref.isValid());
  SANDO_CHECK_NEAR(ref.totalLengthM(), 20.0, 1e-12);
  SANDO_CHECK_EQ(ref.points.size(), waypoints.size());
  for (std::size_t i = 0; i < ref.points.size(); ++i) {
    SANDO_CHECK_NEAR(ref.points[i].heading_rad, 0.0, 1e-12);
    SANDO_CHECK_NEAR(ref.points[i].curvature, 0.0, 1e-12);
    SANDO_CHECK_NEAR(ref.points[i].s, 10.0 * static_cast<double>(i), 1e-12);
  }

  const FrenetPoint2D frenet = ref.cartesianToFrenet(Eigen::Vector2d(7.0, 2.0));
  SANDO_CHECK(frenet.valid);
  SANDO_CHECK_NEAR(frenet.s, 7.0, 1e-12);
  SANDO_CHECK_NEAR(frenet.l, 2.0, 1e-12);
  SANDO_CHECK_NEAR(frenet.heading_ref_rad, 0.0, 1e-12);

  const FrenetPoint2D behind = ref.cartesianToFrenet(Eigen::Vector2d(25.0, 0.0));
  SANDO_CHECK(behind.valid);
  SANDO_CHECK_NEAR(behind.s, 20.0, 1e-12);
  SANDO_CHECK_NEAR(behind.l, 0.0, 1e-12);

  const double s_values[] = {0.0, 2.5, 7.3, 12.8, 20.0};
  const double l_values[] = {-3.0, -1.0, 0.0, 1.0, 3.0};
  for (const double s : s_values) {
    for (const double l : l_values) {
      Eigen::Vector2d xy = Eigen::Vector2d::Zero();
      double heading_ref = 0.0;
      SANDO_CHECK(ref.frenetToCartesian(s, l, xy, &heading_ref));
      SANDO_CHECK_NEAR(xy.x(), s, 1e-12);
      SANDO_CHECK_NEAR(xy.y(), l, 1e-12);
      SANDO_CHECK_NEAR(heading_ref, 0.0, 1e-12);
      const FrenetPoint2D back = ref.cartesianToFrenet(xy);
      SANDO_CHECK(back.valid);
      SANDO_CHECK_NEAR(back.s, s, 1e-12);
      SANDO_CHECK_NEAR(back.l, l, 1e-12);
    }
  }

  const auto left = ref.leftBoundaryPolyline();
  const auto right = ref.rightBoundaryPolyline();
  SANDO_CHECK_EQ(left.size(), std::size_t{3});
  SANDO_CHECK_EQ(right.size(), std::size_t{3});
  for (std::size_t i = 0; i < left.size(); ++i) {
    SANDO_CHECK_NEAR(left[i].x(), 10.0 * static_cast<double>(i), 1e-12);
    SANDO_CHECK_NEAR(left[i].y(), 3.5, 1e-12);
    SANDO_CHECK_NEAR(right[i].x(), 10.0 * static_cast<double>(i), 1e-12);
    SANDO_CHECK_NEAR(right[i].y(), -3.0, 1e-12);
  }

  // 非法输入：NaN / 重复点 / 非正宽度 / 数量不匹配 / 越界 s
  ReferenceLine2D rejected;
  const std::vector<Eigen::Vector2d> duplicate{Eigen::Vector2d(0.0, 0.0),
                                               Eigen::Vector2d(0.0, 0.0)};
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(duplicate, {3.5, 3.5}, {3.0, 3.0}, rejected),
                     StatusCode::kInvalidInput);
  SANDO_CHECK(rejected.points.empty());
  SANDO_CHECK_STATUS(
      ReferenceLine2D::fromWaypoints({{0.0, 0.0}}, {3.5}, {3.0}, rejected),
      StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints, {3.5, 3.5}, {3.0, 3.0, 3.0}, rejected),
                     StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(
      ReferenceLine2D::fromWaypoints(waypoints, {3.5, 0.0, 3.5}, {3.0, 3.0, 3.0}, rejected),
      StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(
      ReferenceLine2D::fromWaypoints(waypoints, {3.5, 3.5, 3.5}, {3.0, -1.0, 3.0}, rejected),
      StatusCode::kInvalidInput);
  SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints({Eigen::Vector2d(0.0, 0.0),
                                                     Eigen::Vector2d(std::nan(""), 1.0)},
                                                    {3.5, 3.5}, {3.0, 3.0}, rejected),
                     StatusCode::kInvalidInput);

  Eigen::Vector2d xy = Eigen::Vector2d::Zero();
  SANDO_CHECK(!ref.frenetToCartesian(-0.5, 0.0, xy, nullptr));
  SANDO_CHECK(!ref.frenetToCartesian(20.5, 0.0, xy, nullptr));
  SANDO_CHECK(!ref.frenetToCartesian(std::nan(""), 0.0, xy, nullptr));
  SANDO_CHECK(!ref.frenetToCartesian(1.0, std::nan(""), xy, nullptr));

  ReferenceLine2D invalid_ref;
  SANDO_CHECK(!invalid_ref.isValid());
  SANDO_CHECK(!invalid_ref.frenetToCartesian(0.0, 0.0, xy, nullptr));
  SANDO_CHECK(!invalid_ref.cartesianToFrenet(Eigen::Vector2d(0.0, 0.0)).valid);
  SANDO_CHECK(!ref.cartesianToFrenet(Eigen::Vector2d(std::nan(""), 0.0)).valid);
  SANDO_CHECK_NEAR(invalid_ref.totalLengthM(), 0.0, 1e-15);

  // s 非单调或宽度非正的参考线必须判为非法
  ReferenceLine2D non_monotone = ref;
  non_monotone.points[2].s = non_monotone.points[1].s;
  SANDO_CHECK(!non_monotone.isValid());
  ReferenceLine2D negative_width = ref;
  negative_width.points[1].left_width_m = 0.0;
  SANDO_CHECK(!negative_width.isValid());
}

// 7) 90° 圆弧弯道：曲率符号与精度、路沿宽度、Frenet/Cartesian 往返。
SANDO_TEST(road_geometry_2d, reference_line2d_arc_curvature_sign_and_roundtrip) {
  constexpr double radius = 10.0;
  constexpr int steps = 629;  // 每段 2.5 mrad，弦高误差 ~ R * (dtheta/2)^2 < 2e-5 m
  constexpr double kLeftWidth = 3.5;
  constexpr double kRightWidth = 2.5;

  for (int mirror = 0; mirror < 2; ++mirror) {
    const bool clockwise = (mirror != 0);
    const double sign = clockwise ? -1.0 : 1.0;
    const auto waypoints = arcWaypoints(radius, 0.5 * kPi, steps, clockwise);
    const std::size_t n = waypoints.size();
    ReferenceLine2D ref;
    SANDO_CHECK_STATUS(ReferenceLine2D::fromWaypoints(waypoints,
                                                     std::vector<double>(n, kLeftWidth),
                                                     std::vector<double>(n, kRightWidth), ref),
                       StatusCode::kOk);
    SANDO_CHECK(ref.isValid());
    SANDO_CHECK_EQ(ref.points.size(), n);
    SANDO_CHECK_NEAR(ref.totalLengthM(), radius * 0.5 * kPi, 1e-4);

    // 曲率符号与幅值：三阶中心差分要求两侧均为真实切向顶点，故取 [2, n-3]；
    // 端点/邻端点使用弦中点航向，曲率被低估为 3/4 或 1/4，不作精确断言。
    for (std::size_t i = 2; i + 2 < n; ++i) {
      const double theta =
          0.5 * kPi * static_cast<double>(i) / static_cast<double>(steps);
      SANDO_CHECK_NEAR(ref.points[i].curvature, sign / radius, 1e-6);
      const double expected_heading = clockwise ? -(theta + 0.5 * kPi) : (theta + 0.5 * kPi);
      SANDO_CHECK_NEAR(sando_core::wrapAnglePi(ref.points[i].heading_rad - expected_heading), 0.0,
                       1e-12);
    }

    // 左右路沿折线：内侧 radius - left_width，外侧 radius + right_width
    const auto left = ref.leftBoundaryPolyline();
    const auto right = ref.rightBoundaryPolyline();
    SANDO_CHECK_EQ(left.size(), n);
    SANDO_CHECK_EQ(right.size(), n);
    for (std::size_t i = 1; i + 1 < n; ++i) {
      SANDO_CHECK_NEAR(left[i].norm(), radius - sign * kLeftWidth, 1e-9);
      SANDO_CHECK_NEAR(right[i].norm(), radius + sign * kRightWidth, 1e-9);
    }

    // Frenet <-> Cartesian 往返按侧别断言：
    // 凸侧（sign * l <= 0，背离曲率中心）最近弦唯一，s 与 l 均精确到 1e-9；
    // 凹侧（sign * l > 0）在折线拐点附近最近点不唯一，最近段可能落到相邻弦：
    // s 偏差上界为 |l| * dtheta，l 偏差为二阶量 |l| * dtheta^2。
    // 经 (s, l) 再转回 Cartesian 恒为精确幂等（与选段无关），仍按 1e-9 断言。
    const double dtheta = 0.5 * kPi / static_cast<double>(steps);
    const double s_values[] = {0.5, 5.0, 10.0, 0.4 * ref.totalLengthM(),
                              ref.totalLengthM() - 0.1};
    const double l_values[] = {-2.0, -0.5, 0.0, 1.5};
    for (const double s : s_values) {
      for (const double l : l_values) {
        Eigen::Vector2d xy = Eigen::Vector2d::Zero();
        double heading_ref = 0.0;
        SANDO_CHECK(ref.frenetToCartesian(s, l, xy, &heading_ref));
        SANDO_CHECK_NEAR(xy.norm(), radius - sign * l, 1e-4);
        const FrenetPoint2D back = ref.cartesianToFrenet(xy);
        SANDO_CHECK(back.valid);
        if (sign * l <= 0.0) {
          SANDO_CHECK_NEAR(back.s, s, 1e-9);
          SANDO_CHECK_NEAR(back.l, l, 1e-9);
        } else {
          SANDO_CHECK_NEAR(back.s, s, 2.0 * std::abs(l) * dtheta + 1e-9);
          SANDO_CHECK_NEAR(back.l, l, 2.0 * std::abs(l) * dtheta * dtheta + 1e-9);
        }
        Eigen::Vector2d xy_again = Eigen::Vector2d::Zero();
        SANDO_CHECK(ref.frenetToCartesian(back.s, back.l, xy_again, nullptr));
        SANDO_CHECK_NEAR((xy_again - xy).norm(), 0.0, 1e-9);
      }
    }
  }
}

SANDO_TEST_MAIN()
