#include "sando_core/road_corridor_2d.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

namespace sando_core {
namespace {

constexpr double kZeroNormEps = 1e-12;
constexpr double kGeomEps = 1e-9;
constexpr double kLpBoxBound2D = 1e6;
constexpr double kFutureStampTolSec = 1e-9;

double cross2D(const Eigen::Vector2d& u, const Eigen::Vector2d& v) {
  return u.x() * v.y() - u.y() * v.x();
}

Eigen::Vector2d closestPointOnSegment(const Eigen::Vector2d& p,
                                      const Eigen::Vector2d& s0,
                                      const Eigen::Vector2d& s1) {
  const Eigen::Vector2d d = s1 - s0;
  const double len2 = d.squaredNorm();
  if (len2 <= 1e-24) {
    return s0;
  }
  const double t = std::clamp((p - s0).dot(d) / len2, 0.0, 1.0);
  return s0 + t * d;
}

// 确定性 2D/1D 精确 Seidel LP：求解 min obj^T x  s.t. A[i] * x <= b[i], x in [-box_bound, box_bound]^dim
bool solveLowDimLP2D(int dim,
                     const std::vector<std::array<double, 2>>& A,
                     const std::vector<double>& b,
                     const std::array<double, 2>& obj,
                     double box_bound,
                     std::array<double, 2>& x_out,
                     double tol) {
  if (dim == 1) {
    double lo = -box_bound;
    double hi = box_bound;
    for (size_t i = 0; i < A.size(); ++i) {
      const double a0 = A[i][0];
      const double bi = b[i];
      if (std::abs(a0) <= kZeroNormEps) {
        if (bi < -tol) {
          return false;
        }
        continue;
      }
      if (a0 > 0.0) {
        hi = std::min(hi, bi / a0);
      } else {
        lo = std::max(lo, bi / a0);
      }
    }
    if (lo > hi + tol) {
      return false;
    }
    if (lo > hi) {
      x_out[0] = 0.5 * (lo + hi);
    } else {
      x_out[0] = (obj[0] >= 0.0) ? lo : hi;
    }
    return std::isfinite(x_out[0]);
  }

  std::array<double, 2> x{
      (obj[0] >= 0.0) ? -box_bound : box_bound,
      (obj[1] >= 0.0) ? -box_bound : box_bound,
  };

  for (size_t i = 0; i < A.size(); ++i) {
    const double lhs = A[i][0] * x[0] + A[i][1] * x[1];
    if (lhs <= b[i] + tol) {
      continue;
    }

    const int pivot = (std::abs(A[i][0]) >= std::abs(A[i][1])) ? 0 : 1;
    const int other = 1 - pivot;
    const double ak = A[i][static_cast<size_t>(pivot)];
    if (std::abs(ak) <= kZeroNormEps) {
      if (b[i] < -tol) {
        return false;
      }
      continue;
    }

    const double alpha0 = b[i] / ak;
    const double alpha1 = A[i][static_cast<size_t>(other)] / ak;
    const std::array<double, 2> obj_sub{
        obj[static_cast<size_t>(other)] - obj[static_cast<size_t>(pivot)] * alpha1,
        0.0,
    };

    std::vector<std::array<double, 2>> A_sub;
    std::vector<double> b_sub;
    A_sub.reserve(i + 2);
    b_sub.reserve(i + 2);

    for (size_t p = 0; p < i; ++p) {
      const double apk = A[p][static_cast<size_t>(pivot)];
      A_sub.push_back({A[p][static_cast<size_t>(other)] - apk * alpha1, 0.0});
      b_sub.push_back(b[p] - apk * alpha0);
    }
    // 盒界 -box_bound <= x_pivot = alpha0 - alpha1 * y <= box_bound
    A_sub.push_back({-alpha1, 0.0});
    b_sub.push_back(box_bound - alpha0);
    A_sub.push_back({alpha1, 0.0});
    b_sub.push_back(box_bound + alpha0);

    std::array<double, 2> y_sub{0.0, 0.0};
    if (!solveLowDimLP2D(1, A_sub, b_sub, obj_sub, box_bound, y_sub, tol)) {
      return false;
    }
    x[static_cast<size_t>(other)] = y_sub[0];
    x[static_cast<size_t>(pivot)] = alpha0 - alpha1 * y_sub[0];
  }

  for (size_t i = 0; i < A.size(); ++i) {
    const double lhs = A[i][0] * x[0] + A[i][1] * x[1];
    if (!std::isfinite(lhs) || lhs > b[i] + 10.0 * tol) {
      return false;
    }
  }
  x_out = x;
  return true;
}

bool appendNormalizedHalfspaces2D(const HalfspacePolytope2D& poly,
                                  std::vector<std::array<double, 2>>& A_out,
                                  std::vector<double>& b_out) {
  if (!poly.isValid()) {
    return false;
  }
  for (Eigen::Index r = 0; r < poly.A.rows(); ++r) {
    const Eigen::RowVector2d row = poly.A.row(r);
    const double nrm = row.norm();
    if (!std::isfinite(nrm) || nrm <= kZeroNormEps) {
      return false;
    }
    A_out.push_back({row(0) / nrm, row(1) / nrm});
    b_out.push_back(poly.b(r) / nrm);
  }
  return true;
}

// 航向区间精确支撑函数上界：sup_{psi in [psi_min, psi_max]} max_k (unit_normal^T R(psi) v_k)
double exactHeadingIntervalSupportMax(const ConvexPolygon2D& footprint_local,
                                      const Eigen::Vector2d& unit_normal,
                                      double heading_min_rad,
                                      double heading_max_rad) {
  const double delta = 0.5 * (heading_max_rad - heading_min_rad);
  const double psi0 = 0.5 * (heading_min_rad + heading_max_rad);
  const double theta_n = std::atan2(unit_normal.y(), unit_normal.x());

  double max_sup = -std::numeric_limits<double>::infinity();
  for (const auto& v : footprint_local.vertices) {
    const double rho = v.norm();
    if (rho <= 1e-15) {
      max_sup = std::max(max_sup, 0.0);
      continue;
    }
    if (delta >= kPi - 1e-12) {
      max_sup = std::max(max_sup, rho);
      continue;
    }
    const double phi = std::atan2(v.y(), v.x());
    const double alpha0 = wrapAnglePi(psi0 + phi - theta_n);
    double val = 0.0;
    if (std::abs(alpha0) <= delta) {
      val = rho;
    } else {
      val = rho * std::max(std::cos(alpha0 - delta), std::cos(alpha0 + delta));
    }
    max_sup = std::max(max_sup, val);
  }
  return max_sup;
}

struct Halfspace2D {
  Eigen::Vector2d n;
  double b;
};

struct ObstacleEntity2D {
  int sort_group{0};  // 0: 障碍多边形, 1: 道路边界线段
  int id{0};
  double dist{0.0};
  Eigen::Vector2d x_seg{Eigen::Vector2d::Zero()};
  Eigen::Vector2d q_obs{Eigen::Vector2d::Zero()};
  std::vector<Eigen::Vector2d> vertices;  // 多边形全部顶点或边界线段 2 个端点
  bool is_polygon{true};
  ConvexPolygon2D polygon{};
};

double verticesMinSupport(const std::vector<Eigen::Vector2d>& verts, const Eigen::Vector2d& n) {
  double s = std::numeric_limits<double>::infinity();
  for (const auto& v : verts) {
    s = std::min(s, n.dot(v));
  }
  return s;
}

HalfspacePolytope2D buildRawRoadSegmentPolytope(
    const Eigen::Vector2d& seg_start,
    const Eigen::Vector2d& seg_end,
    const std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>>& curb_edges,
    const std::vector<StaticRoadObstacle2D>& obstacles,
    const RoadCorridorBuildConfig2D& cfg) {
  HalfspacePolytope2D empty_poly;
  const Eigen::Vector2d midpoint = 0.5 * (seg_start + seg_end);
  const Eigen::Vector2d seg_vec = seg_end - seg_start;
  const double seg_len = seg_vec.norm();
  const Eigen::Vector2d tangent =
      (seg_len > kGeomEps) ? (seg_vec / seg_len) : Eigen::Vector2d(1.0, 0.0);
  const Eigen::Vector2d left_normal(-tangent.y(), tangent.x());

  std::vector<Halfspace2D> planes;
  planes.reserve(8 + curb_edges.size() + obstacles.size());

  // 1. 局部沿线段对齐窗 + 全局地图盒界
  const double half_lon = 0.5 * seg_len + cfg.local_lon_margin_m;
  const double half_lat = cfg.local_lat_margin_m;
  planes.push_back({tangent, tangent.dot(midpoint) + half_lon});
  planes.push_back({-tangent, (-tangent).dot(midpoint) + half_lon});
  planes.push_back({left_normal, left_normal.dot(midpoint) + half_lat});
  planes.push_back({-left_normal, (-left_normal).dot(midpoint) + half_lat});

  planes.push_back({Eigen::Vector2d(1.0, 0.0), cfg.map_max_m.x()});
  planes.push_back({Eigen::Vector2d(-1.0, 0.0), -cfg.map_min_m.x()});
  planes.push_back({Eigen::Vector2d(0.0, 1.0), cfg.map_max_m.y()});
  planes.push_back({Eigen::Vector2d(0.0, -1.0), -cfg.map_min_m.y()});

  const double local_radius = std::hypot(half_lon, half_lat) + cfg.safety_margin_m + 1.0;

  std::vector<ObstacleEntity2D> ranked;
  ranked.reserve(curb_edges.size() + obstacles.size());

  // 2. 收集在局部窗附近的道路边界线段
  for (size_t i = 0; i < curb_edges.size(); ++i) {
    const Eigen::Vector2d& e0 = curb_edges[i].first;
    const Eigen::Vector2d& e1 = curb_edges[i].second;
    if ((closestPointOnSegment(midpoint, e0, e1) - midpoint).norm() > local_radius + 0.5 * seg_len) {
      continue;
    }
    Eigen::Vector2d x_seg = Eigen::Vector2d::Zero();
    Eigen::Vector2d q_obs = Eigen::Vector2d::Zero();
    const double d = ConvexPolygon2D::closestSegmentToSegment(seg_start, seg_end, e0, e1, x_seg, q_obs);
    ObstacleEntity2D ent;
    ent.sort_group = 1;
    ent.id = static_cast<int>(i);
    ent.dist = d;
    ent.x_seg = x_seg;
    ent.q_obs = q_obs;
    ent.vertices = {e0, e1};
    ent.is_polygon = false;
    ranked.push_back(std::move(ent));
  }

  // 3. 收集静态与动态凸多边形障碍物
  for (const auto& obs : obstacles) {
    if (!obs.isValid()) {
      return empty_poly;
    }
    Eigen::Vector2d x_seg = Eigen::Vector2d::Zero();
    Eigen::Vector2d q_obs = Eigen::Vector2d::Zero();
    const double d =
        ConvexPolygon2D::closestSegmentToPolygon(seg_start, seg_end, obs.polygon, x_seg, q_obs);
    if (d > local_radius) {
      continue;
    }
    ObstacleEntity2D ent;
    ent.sort_group = 0;
    ent.id = obs.id;
    ent.dist = d;
    ent.x_seg = x_seg;
    ent.q_obs = q_obs;
    ent.vertices = obs.polygon.vertices;
    ent.is_polygon = true;
    ent.polygon = obs.polygon;
    ranked.push_back(std::move(ent));
  }

  // 确定性排序：由近及远裁剪，同距按组别/ID/坐标排序
  std::sort(ranked.begin(), ranked.end(), [](const ObstacleEntity2D& lhs, const ObstacleEntity2D& rhs) {
    if (std::abs(lhs.dist - rhs.dist) > 1e-12) {
      return lhs.dist < rhs.dist;
    }
    if (lhs.sort_group != rhs.sort_group) {
      return lhs.sort_group < rhs.sort_group;
    }
    if (lhs.id != rhs.id) {
      return lhs.id < rhs.id;
    }
    if (lhs.q_obs.x() != rhs.q_obs.x()) {
      return lhs.q_obs.x() < rhs.q_obs.x();
    }
    return lhs.q_obs.y() < rhs.q_obs.y();
  });

  for (const auto& ent : ranked) {
    bool already_separated = false;
    for (const auto& hp : planes) {
      if (verticesMinSupport(ent.vertices, hp.n) >= hp.b + cfg.safety_margin_m - 1e-12) {
        already_separated = true;
        break;
      }
    }
    if (already_separated) {
      continue;
    }

    if (ent.dist > kGeomEps) {
      const Eigen::Vector2d n = (ent.q_obs - ent.x_seg) / ent.dist;
      const double b = verticesMinSupport(ent.vertices, n) - cfg.safety_margin_m;
      planes.push_back({n, b});
    } else {
      // 线段与路沿或障碍物相交：退回以中点分离；若中点也在内部/边界上，则返回空多面体
      Eigen::Vector2d x_m = midpoint;
      Eigen::Vector2d q_m = Eigen::Vector2d::Zero();
      double d_mid = 0.0;
      if (ent.is_polygon) {
        d_mid = ConvexPolygon2D::closestSegmentToPolygon(midpoint, midpoint, ent.polygon, x_m, q_m);
      } else {
        q_m = closestPointOnSegment(midpoint, ent.vertices[0], ent.vertices[1]);
        d_mid = (q_m - midpoint).norm();
      }
      if (d_mid <= kGeomEps) {
        return empty_poly;
      }
      const Eigen::Vector2d n = (q_m - midpoint) / d_mid;
      const double b = verticesMinSupport(ent.vertices, n) - cfg.safety_margin_m;
      planes.push_back({n, b});
    }
  }

  HalfspacePolytope2D poly;
  poly.A.resize(static_cast<Eigen::Index>(planes.size()), 2);
  poly.b.resize(static_cast<Eigen::Index>(planes.size()));
  for (size_t i = 0; i < planes.size(); ++i) {
    poly.A.row(static_cast<Eigen::Index>(i)) = planes[i].n.transpose();
    poly.b(static_cast<Eigen::Index>(i)) = planes[i].b;
  }
  poly.interior_seed = midpoint;

  Eigen::Vector2d witness = midpoint;
  if (!poly.isNonEmpty(&witness)) {
    return empty_poly;
  }
  if (!poly.contains(poly.interior_seed, 1e-9)) {
    poly.interior_seed = witness;
  }
  return poly;
}

std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> extractPolylineEdges(
    const std::vector<Eigen::Vector2d>& poly) {
  std::vector<std::pair<Eigen::Vector2d, Eigen::Vector2d>> edges;
  if (poly.size() < 2) {
    return edges;
  }
  edges.reserve(poly.size() - 1);
  for (size_t i = 0; i + 1 < poly.size(); ++i) {
    if ((poly[i + 1] - poly[i]).squaredNorm() > 1e-20) {
      edges.emplace_back(poly[i], poly[i + 1]);
    }
  }
  return edges;
}

}  // namespace

// ======================== ConvexPolygon2D ========================

bool ConvexPolygon2D::isValid() const {
  if (vertices.size() < 3) {
    return false;
  }
  for (const auto& v : vertices) {
    if (!isFiniteVec2(v)) {
      return false;
    }
  }
  if (signedArea() <= 1e-12) {
    return false;
  }
  const size_t n = vertices.size();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d e1 = vertices[(i + 1) % n] - vertices[i];
    const Eigen::Vector2d e2 = vertices[(i + 2) % n] - vertices[(i + 1) % n];
    if (e1.squaredNorm() <= 1e-20 || cross2D(e1, e2) < -1e-10) {
      return false;
    }
  }
  return true;
}

double ConvexPolygon2D::signedArea() const {
  if (vertices.size() < 3) {
    return 0.0;
  }
  double area2 = 0.0;
  const size_t n = vertices.size();
  for (size_t i = 0; i < n; ++i) {
    area2 += cross2D(vertices[i], vertices[(i + 1) % n]);
  }
  return 0.5 * area2;
}

double ConvexPolygon2D::supportMax(const Eigen::Vector2d& dir) const {
  double best = -std::numeric_limits<double>::infinity();
  for (const auto& v : vertices) {
    best = std::max(best, dir.dot(v));
  }
  return best;
}

double ConvexPolygon2D::supportMin(const Eigen::Vector2d& dir) const {
  double best = std::numeric_limits<double>::infinity();
  for (const auto& v : vertices) {
    best = std::min(best, dir.dot(v));
  }
  return best;
}

bool ConvexPolygon2D::contains(const Eigen::Vector2d& p, double tol) const {
  if (!isValid() || !isFiniteVec2(p)) {
    return false;
  }
  const size_t n = vertices.size();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d edge = vertices[(i + 1) % n] - vertices[i];
    const Eigen::Vector2d outward(edge.y(), -edge.x());
    const double nrm = outward.norm();
    if (nrm <= kZeroNormEps) continue;
    if (outward.dot(p - vertices[i]) > tol * nrm) {
      return false;
    }
  }
  return true;
}

ConvexPolygon2D ConvexPolygon2D::transformed(const Eigen::Vector2d& pos, double heading_rad) const {
  ConvexPolygon2D out;
  out.vertices.reserve(vertices.size());
  const Eigen::Matrix2d R = rotation2D(heading_rad);
  for (const auto& v : vertices) {
    out.vertices.push_back(pos + R * v);
  }
  return out;
}

ConvexPolygon2D ConvexPolygon2D::fromOrientedBox(const Eigen::Vector2d& center,
                                                 double heading_rad,
                                                 double half_length_m,
                                                 double half_width_m) {
  ConvexPolygon2D poly;
  if (!isFiniteVec2(center) || !isFiniteScalar(heading_rad) || !isFiniteScalar(half_length_m) ||
      !isFiniteScalar(half_width_m) || half_length_m <= 0.0 || half_width_m <= 0.0) {
    return poly;
  }
  const Eigen::Matrix2d R = rotation2D(heading_rad);
  const Eigen::Vector2d ex = R.col(0) * half_length_m;
  const Eigen::Vector2d ey = R.col(1) * half_width_m;
  // CCW 顺序：前右 -> 前左 -> 后左 -> 后右
  poly.vertices = {center + ex - ey, center + ex + ey, center - ex + ey, center - ex - ey};
  return poly;
}

ConvexPolygon2D ConvexPolygon2D::fromAsymmetricBox(double front_overhang_m,
                                                   double rear_overhang_m,
                                                   double half_width_m) {
  ConvexPolygon2D poly;
  if (!isFiniteScalar(front_overhang_m) || !isFiniteScalar(rear_overhang_m) ||
      !isFiniteScalar(half_width_m) || (front_overhang_m + rear_overhang_m) <= 0.0 ||
      half_width_m <= 0.0) {
    return poly;
  }
  // CCW 顺序（局部车体系 +x 前、+y 左）
  poly.vertices = {
      Eigen::Vector2d(front_overhang_m, -half_width_m),
      Eigen::Vector2d(front_overhang_m, half_width_m),
      Eigen::Vector2d(-rear_overhang_m, half_width_m),
      Eigen::Vector2d(-rear_overhang_m, -half_width_m),
  };
  return poly;
}

bool ConvexPolygon2D::intersects(const ConvexPolygon2D& a, const ConvexPolygon2D& b, double tol) {
  if (!a.isValid() || !b.isValid()) {
    return false;
  }
  auto hasSeparatingAxis = [&](const ConvexPolygon2D& p1, const ConvexPolygon2D& p2) {
    const size_t n = p1.vertices.size();
    for (size_t i = 0; i < n; ++i) {
      const Eigen::Vector2d e = p1.vertices[(i + 1) % n] - p1.vertices[i];
      Eigen::Vector2d axis(e.y(), -e.x());
      const double nrm = axis.norm();
      if (nrm <= kZeroNormEps) continue;
      axis /= nrm;
      if (p1.supportMax(axis) < p2.supportMin(axis) - tol ||
          p2.supportMax(axis) < p1.supportMin(axis) - tol) {
        return true;
      }
    }
    return false;
  };
  return !hasSeparatingAxis(a, b) && !hasSeparatingAxis(b, a);
}

bool ConvexPolygon2D::intersectsSegment(const ConvexPolygon2D& poly,
                                        const Eigen::Vector2d& s0,
                                        const Eigen::Vector2d& s1,
                                        double tol) {
  if (!poly.isValid() || !isFiniteVec2(s0) || !isFiniteVec2(s1)) {
    return false;
  }
  const size_t n = poly.vertices.size();
  for (size_t i = 0; i < n; ++i) {
    const Eigen::Vector2d e = poly.vertices[(i + 1) % n] - poly.vertices[i];
    Eigen::Vector2d axis(e.y(), -e.x());
    const double nrm = axis.norm();
    if (nrm <= kZeroNormEps) continue;
    axis /= nrm;
    const double seg_min = std::min(axis.dot(s0), axis.dot(s1));
    const double seg_max = std::max(axis.dot(s0), axis.dot(s1));
    if (poly.supportMax(axis) < seg_min - tol || seg_max < poly.supportMin(axis) - tol) {
      return false;
    }
  }
  const Eigen::Vector2d seg_dir = s1 - s0;
  const double seg_len = seg_dir.norm();
  if (seg_len > kZeroNormEps) {
    const Eigen::Vector2d seg_normal(-seg_dir.y() / seg_len, seg_dir.x() / seg_len);
    const double seg_val = seg_normal.dot(s0);
    if (poly.supportMax(seg_normal) < seg_val - tol ||
        poly.supportMin(seg_normal) > seg_val + tol) {
      return false;
    }
  }
  return true;
}

double ConvexPolygon2D::closestSegmentToSegment(const Eigen::Vector2d& a0,
                                                const Eigen::Vector2d& a1,
                                                const Eigen::Vector2d& b0,
                                                const Eigen::Vector2d& b1,
                                                Eigen::Vector2d& x_a_out,
                                                Eigen::Vector2d& x_b_out) {
  const Eigen::Vector2d u = a1 - a0;
  const Eigen::Vector2d v = b1 - b0;
  const Eigen::Vector2d w = a0 - b0;

  double best_d2 = std::numeric_limits<double>::infinity();
  Eigen::Vector2d best_a = a0;
  Eigen::Vector2d best_b = b0;

  auto consider = [&](const Eigen::Vector2d& pa, const Eigen::Vector2d& pb) {
    const double d2 = (pa - pb).squaredNorm();
    if (d2 < best_d2) {
      best_d2 = d2;
      best_a = pa;
      best_b = pb;
    }
  };

  // 检查非平行线段是否存在内部交点/驻点 (s, t) in [0, 1]^2
  const double a_dot = u.dot(u);
  const double b_dot = u.dot(v);
  const double c_dot = v.dot(v);
  const double d_dot = u.dot(w);
  const double e_dot = v.dot(w);
  const double denom = a_dot * c_dot - b_dot * b_dot;
  if (denom > 1e-18) {
    const double s = (b_dot * e_dot - c_dot * d_dot) / denom;
    const double t = (a_dot * e_dot - b_dot * d_dot) / denom;
    if (s >= 0.0 && s <= 1.0 && t >= 0.0 && t <= 1.0) {
      consider(a0 + s * u, b0 + t * v);
    }
  }

  // 检查 4 条边界投影（完整覆盖平行、共线、退化零长线段）
  consider(a0, closestPointOnSegment(a0, b0, b1));
  consider(a1, closestPointOnSegment(a1, b0, b1));
  consider(closestPointOnSegment(b0, a0, a1), b0);
  consider(closestPointOnSegment(b1, a0, a1), b1);

  x_a_out = best_a;
  x_b_out = best_b;
  return std::sqrt(std::max(0.0, best_d2));
}

double ConvexPolygon2D::closestSegmentToPolygon(const Eigen::Vector2d& s0,
                                                const Eigen::Vector2d& s1,
                                                const ConvexPolygon2D& poly,
                                                Eigen::Vector2d& x_seg_out,
                                                Eigen::Vector2d& q_poly_out) {
  if (intersectsSegment(poly, s0, s1, 0.0)) {
    x_seg_out = 0.5 * (s0 + s1);
    q_poly_out = x_seg_out;
    return 0.0;
  }
  double best_dist = std::numeric_limits<double>::infinity();
  Eigen::Vector2d best_x = s0;
  Eigen::Vector2d best_q = poly.vertices.front();
  const size_t n = poly.vertices.size();
  for (size_t i = 0; i < n; ++i) {
    Eigen::Vector2d xa = Eigen::Vector2d::Zero();
    Eigen::Vector2d qb = Eigen::Vector2d::Zero();
    const double d =
        closestSegmentToSegment(s0, s1, poly.vertices[i], poly.vertices[(i + 1) % n], xa, qb);
    if (d < best_dist) {
      best_dist = d;
      best_x = xa;
      best_q = qb;
    }
  }
  x_seg_out = best_x;
  q_poly_out = best_q;
  return best_dist;
}

// ======================== HalfspacePolytope2D ========================

bool HalfspacePolytope2D::isValid() const {
  if (A.rows() == 0 || A.rows() != b.rows() || !isFiniteVec2(interior_seed)) {
    return false;
  }
  for (Eigen::Index r = 0; r < A.rows(); ++r) {
    if (!std::isfinite(b(r)) || !std::isfinite(A(r, 0)) || !std::isfinite(A(r, 1))) {
      return false;
    }
    if (A.row(r).squaredNorm() <= kZeroNormEps * kZeroNormEps) {
      return false;
    }
  }
  return true;
}

double HalfspacePolytope2D::maxViolation(const Eigen::Vector2d& p) const {
  if (!isValid() || !isFiniteVec2(p)) {
    return std::numeric_limits<double>::infinity();
  }
  double max_v = -std::numeric_limits<double>::infinity();
  for (Eigen::Index r = 0; r < A.rows(); ++r) {
    const double v = A.row(r).dot(p) - b(r);
    if (!std::isfinite(v)) {
      return std::numeric_limits<double>::infinity();
    }
    max_v = std::max(max_v, v);
  }
  return max_v;
}

bool HalfspacePolytope2D::contains(const Eigen::Vector2d& p, double tol) const {
  return maxViolation(p) <= tol;
}

double HalfspacePolytope2D::maxFootprintViolation(const ConvexPolygon2D& world_footprint) const {
  if (!isValid() || !world_footprint.isValid()) {
    return std::numeric_limits<double>::infinity();
  }
  double max_v = -std::numeric_limits<double>::infinity();
  for (const auto& v : world_footprint.vertices) {
    max_v = std::max(max_v, maxViolation(v));
  }
  return max_v;
}

bool HalfspacePolytope2D::isNonEmpty(Eigen::Vector2d* witness_out, double tol) const {
  if (!isValid()) {
    return false;
  }
  if (contains(interior_seed, tol)) {
    if (witness_out != nullptr) {
      *witness_out = interior_seed;
    }
    return true;
  }
  std::vector<std::array<double, 2>> A_norm;
  std::vector<double> b_norm;
  A_norm.reserve(static_cast<size_t>(A.rows()));
  b_norm.reserve(static_cast<size_t>(A.rows()));
  if (!appendNormalizedHalfspaces2D(*this, A_norm, b_norm)) {
    return false;
  }
  const std::array<double, 2> obj{1.0, 0.37};
  std::array<double, 2> sol{0.0, 0.0};
  if (!solveLowDimLP2D(2, A_norm, b_norm, obj, kLpBoxBound2D, sol, tol)) {
    return false;
  }
  const Eigen::Vector2d witness(sol[0], sol[1]);
  if (!contains(witness, 10.0 * tol)) {
    return false;
  }
  if (witness_out != nullptr) {
    *witness_out = witness;
  }
  return true;
}

bool HalfspacePolytope2D::intersects(const HalfspacePolytope2D& lhs,
                                     const HalfspacePolytope2D& rhs,
                                     Eigen::Vector2d* witness_out,
                                     double tol) {
  if (!lhs.isValid() || !rhs.isValid()) {
    return false;
  }
  const std::array<Eigen::Vector2d, 3> quick{
      lhs.interior_seed,
      rhs.interior_seed,
      0.5 * (lhs.interior_seed + rhs.interior_seed),
  };
  for (const auto& pt : quick) {
    if (lhs.contains(pt, tol) && rhs.contains(pt, tol)) {
      if (witness_out != nullptr) {
        *witness_out = pt;
      }
      return true;
    }
  }
  std::vector<std::array<double, 2>> A_comb;
  std::vector<double> b_comb;
  A_comb.reserve(static_cast<size_t>(lhs.A.rows() + rhs.A.rows()));
  b_comb.reserve(static_cast<size_t>(lhs.A.rows() + rhs.A.rows()));
  if (!appendNormalizedHalfspaces2D(lhs, A_comb, b_comb) ||
      !appendNormalizedHalfspaces2D(rhs, A_comb, b_comb)) {
    return false;
  }
  const std::array<double, 2> obj{1.0, 0.37};
  std::array<double, 2> sol{0.0, 0.0};
  if (!solveLowDimLP2D(2, A_comb, b_comb, obj, kLpBoxBound2D, sol, tol)) {
    return false;
  }
  const Eigen::Vector2d witness(sol[0], sol[1]);
  if (!lhs.contains(witness, 10.0 * tol) || !rhs.contains(witness, 10.0 * tol)) {
    return false;
  }
  if (witness_out != nullptr) {
    *witness_out = witness;
  }
  return true;
}

HalfspacePolytope2D HalfspacePolytope2D::erodeByFootprint(const ConvexPolygon2D& footprint_local,
                                                          double heading_min_rad,
                                                          double heading_max_rad) const {
  HalfspacePolytope2D empty_poly;
  if (!isValid() || !footprint_local.isValid() || !isFiniteScalar(heading_min_rad) ||
      !isFiniteScalar(heading_max_rad) || heading_max_rad < heading_min_rad) {
    return empty_poly;
  }

  HalfspacePolytope2D eroded;
  eroded.A.resize(A.rows(), 2);
  eroded.b.resize(b.rows());
  for (Eigen::Index r = 0; r < A.rows(); ++r) {
    const Eigen::Vector2d raw_n = A.row(r).transpose();
    const double nrm = raw_n.norm();
    const Eigen::Vector2d unit_n = raw_n / nrm;
    const double unit_b = b(r) / nrm;
    const double offset =
        exactHeadingIntervalSupportMax(footprint_local, unit_n, heading_min_rad, heading_max_rad);
    eroded.A.row(r) = unit_n.transpose();
    eroded.b(r) = unit_b - offset;
  }
  eroded.interior_seed = interior_seed;

  Eigen::Vector2d witness = interior_seed;
  if (!eroded.isNonEmpty(&witness)) {
    return empty_poly;
  }
  if (!eroded.contains(eroded.interior_seed, 1e-9)) {
    eroded.interior_seed = witness;
  }
  return eroded;
}

// ======================== ReferenceLine2D ========================

bool ReferenceLine2D::isValid() const {
  if (points.size() < 2) {
    return false;
  }
  for (size_t i = 0; i < points.size(); ++i) {
    const auto& pt = points[i];
    if (!isFiniteVec2(pt.pos) || !isFiniteScalar(pt.s) || !isFiniteScalar(pt.heading_rad) ||
        !isFiniteScalar(pt.curvature) || !isFiniteScalar(pt.left_width_m) ||
        !isFiniteScalar(pt.right_width_m) || pt.left_width_m <= 0.0 || pt.right_width_m <= 0.0) {
      return false;
    }
    if (i > 0 && pt.s <= points[i - 1].s) {
      return false;
    }
  }
  return true;
}

double ReferenceLine2D::totalLengthM() const {
  return points.empty() ? 0.0 : (points.back().s - points.front().s);
}

StatusCode ReferenceLine2D::fromWaypoints(const std::vector<Eigen::Vector2d>& waypoints,
                                          const std::vector<double>& left_widths_m,
                                          const std::vector<double>& right_widths_m,
                                          ReferenceLine2D& out_ref) {
  out_ref = ReferenceLine2D{};
  if (waypoints.size() < 2 || left_widths_m.size() != waypoints.size() ||
      right_widths_m.size() != waypoints.size()) {
    return StatusCode::kInvalidInput;
  }
  for (size_t i = 0; i < waypoints.size(); ++i) {
    if (!isFiniteVec2(waypoints[i]) || !isFiniteScalar(left_widths_m[i]) ||
        !isFiniteScalar(right_widths_m[i]) || left_widths_m[i] <= 0.0 ||
        right_widths_m[i] <= 0.0) {
      return StatusCode::kInvalidInput;
    }
    if (i > 0 && (waypoints[i] - waypoints[i - 1]).norm() <= kGeomEps) {
      return StatusCode::kInvalidInput;
    }
  }

  const size_t m = waypoints.size();
  out_ref.points.resize(m);
  double accum_s = 0.0;
  for (size_t i = 0; i < m; ++i) {
    if (i > 0) {
      accum_s += (waypoints[i] - waypoints[i - 1]).norm();
    }
    out_ref.points[i].pos = waypoints[i];
    out_ref.points[i].s = accum_s;
    out_ref.points[i].left_width_m = left_widths_m[i];
    out_ref.points[i].right_width_m = right_widths_m[i];
  }

  for (size_t i = 0; i < m; ++i) {
    Eigen::Vector2d tangent = Eigen::Vector2d::Zero();
    if (i == 0) {
      tangent = (waypoints[1] - waypoints[0]).normalized();
    } else if (i + 1 == m) {
      tangent = (waypoints[m - 1] - waypoints[m - 2]).normalized();
    } else {
      const Eigen::Vector2d t_prev = (waypoints[i] - waypoints[i - 1]).normalized();
      const Eigen::Vector2d t_next = (waypoints[i + 1] - waypoints[i]).normalized();
      const Eigen::Vector2d sum = t_prev + t_next;
      tangent = (sum.norm() > kGeomEps) ? sum.normalized() : t_next;
    }
    out_ref.points[i].heading_rad = std::atan2(tangent.y(), tangent.x());
  }

  for (size_t i = 0; i < m; ++i) {
    if (m < 3) {
      out_ref.points[i].curvature = 0.0;
    } else if (i == 0) {
      const double ds = out_ref.points[1].s - out_ref.points[0].s;
      out_ref.points[i].curvature =
          wrapAnglePi(out_ref.points[1].heading_rad - out_ref.points[0].heading_rad) / ds;
    } else if (i + 1 == m) {
      const double ds = out_ref.points[m - 1].s - out_ref.points[m - 2].s;
      out_ref.points[i].curvature =
          wrapAnglePi(out_ref.points[m - 1].heading_rad - out_ref.points[m - 2].heading_rad) / ds;
    } else {
      const double ds = out_ref.points[i + 1].s - out_ref.points[i - 1].s;
      out_ref.points[i].curvature =
          wrapAnglePi(out_ref.points[i + 1].heading_rad - out_ref.points[i - 1].heading_rad) / ds;
    }
  }

  return StatusCode::kOk;
}

FrenetPoint2D ReferenceLine2D::cartesianToFrenet(const Eigen::Vector2d& xy) const {
  FrenetPoint2D out;
  if (!isValid() || !isFiniteVec2(xy)) {
    return out;
  }

  double best_dist2 = std::numeric_limits<double>::infinity();
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    const Eigen::Vector2d p0 = points[i].pos;
    const Eigen::Vector2d p1 = points[i + 1].pos;
    const Eigen::Vector2d seg = p1 - p0;
    const double seg_len = seg.norm();
    const Eigen::Vector2d t_hat = seg / seg_len;
    const double proj = std::clamp((xy - p0).dot(t_hat), 0.0, seg_len);
    const Eigen::Vector2d foot = p0 + proj * t_hat;
    const double d2 = (xy - foot).squaredNorm();
    if (d2 < best_dist2) {
      best_dist2 = d2;
      const Eigen::Vector2d n_left(-t_hat.y(), t_hat.x());
      out.s = points[i].s + proj;
      out.l = (xy - foot).dot(n_left);
      out.heading_ref_rad = std::atan2(t_hat.y(), t_hat.x());
      out.valid = true;
    }
  }
  return out;
}

bool ReferenceLine2D::frenetToCartesian(double s,
                                        double l,
                                        Eigen::Vector2d& xy_out,
                                        double* heading_ref_out) const {
  if (!isValid() || !isFiniteScalar(s) || !isFiniteScalar(l)) {
    return false;
  }
  if (s < points.front().s - 1e-9 || s > points.back().s + 1e-9) {
    return false;
  }
  const double s_clamped = std::clamp(s, points.front().s, points.back().s);

  size_t seg_idx = 0;
  for (size_t i = 0; i + 1 < points.size(); ++i) {
    if (s_clamped <= points[i + 1].s || i + 2 == points.size()) {
      seg_idx = i;
      break;
    }
  }
  const Eigen::Vector2d p0 = points[seg_idx].pos;
  const Eigen::Vector2d p1 = points[seg_idx + 1].pos;
  const Eigen::Vector2d seg = p1 - p0;
  const double seg_len = seg.norm();
  const Eigen::Vector2d t_hat = seg / seg_len;
  const Eigen::Vector2d n_left(-t_hat.y(), t_hat.x());
  const double local_s = std::clamp(s_clamped - points[seg_idx].s, 0.0, seg_len);

  xy_out = p0 + local_s * t_hat + l * n_left;
  if (heading_ref_out != nullptr) {
    *heading_ref_out = std::atan2(t_hat.y(), t_hat.x());
  }
  return true;
}

std::vector<Eigen::Vector2d> ReferenceLine2D::leftBoundaryPolyline() const {
  std::vector<Eigen::Vector2d> out;
  out.reserve(points.size());
  for (const auto& pt : points) {
    const Eigen::Vector2d n_left(-std::sin(pt.heading_rad), std::cos(pt.heading_rad));
    out.push_back(pt.pos + pt.left_width_m * n_left);
  }
  return out;
}

std::vector<Eigen::Vector2d> ReferenceLine2D::rightBoundaryPolyline() const {
  std::vector<Eigen::Vector2d> out;
  out.reserve(points.size());
  for (const auto& pt : points) {
    const Eigen::Vector2d n_left(-std::sin(pt.heading_rad), std::cos(pt.heading_rad));
    out.push_back(pt.pos - pt.right_width_m * n_left);
  }
  return out;
}

// ======================== CubicSegment2D / PiecewiseCubicTrajectory2D ========================

bool CubicSegment2D::isValid() const {
  return isFiniteScalar(dt) && dt > 0.0 && isFiniteVec2(a) && isFiniteVec2(b) && isFiniteVec2(c) &&
         isFiniteVec2(d);
}

Eigen::Vector2d CubicSegment2D::pos(double tau) const {
  return ((a * tau + b) * tau + c) * tau + d;
}

Eigen::Vector2d CubicSegment2D::vel(double tau) const {
  return (3.0 * a * tau + 2.0 * b) * tau + c;
}

Eigen::Vector2d CubicSegment2D::acc(double tau) const { return 6.0 * a * tau + 2.0 * b; }

Eigen::Vector2d CubicSegment2D::jerk() const { return 6.0 * a; }

double CubicSegment2D::headingRad(double tau, double fallback_heading_rad) const {
  const Eigen::Vector2d v = vel(tau);
  if (v.squaredNorm() > 1e-12) {
    return std::atan2(v.y(), v.x());
  }
  return fallback_heading_rad;
}

Eigen::Matrix<double, 2, 4> CubicSegment2D::positionControlPoints(ControlPointBasis basis) const {
  const double dt2 = dt * dt;
  const double dt3 = dt2 * dt;
  Eigen::Matrix<double, 2, 4> P;
  P.col(0) = a * dt3;
  P.col(1) = b * dt2;
  P.col(2) = c * dt;
  P.col(3) = d;
  const auto& bm = BasisMatrices::instance();
  return (basis == ControlPointBasis::kMinvo) ? (P * bm.A_pos_minvo_inv) : (P * bm.A_pos_bezier_inv);
}

Eigen::Matrix<double, 2, 3> CubicSegment2D::velocityControlPoints(ControlPointBasis basis) const {
  const double dt2 = dt * dt;
  Eigen::Matrix<double, 2, 3> Pv;
  Pv.col(0) = 3.0 * a * dt2;
  Pv.col(1) = 2.0 * b * dt;
  Pv.col(2) = c;
  const auto& bm = BasisMatrices::instance();
  return (basis == ControlPointBasis::kMinvo) ? (Pv * bm.A_vel_minvo_inv) : (Pv * bm.A_vel_bezier_inv);
}

Eigen::Matrix<double, 2, 2> CubicSegment2D::accelControlPoints(ControlPointBasis /*basis*/) const {
  Eigen::Matrix<double, 2, 2> Pa;
  Pa.col(0) = 6.0 * a * dt;
  Pa.col(1) = 2.0 * b;
  return Pa * BasisMatrices::instance().A_acc_inv;
}

CubicSegment2D CubicSegment2D::fromHermite(double dt,
                                           const Eigen::Vector2d& p0,
                                           const Eigen::Vector2d& v0,
                                           const Eigen::Vector2d& p1,
                                           const Eigen::Vector2d& v1) {
  CubicSegment2D seg;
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

bool PiecewiseCubicTrajectory2D::isValid() const {
  if (!isFiniteScalar(t_start_sec) || !isFiniteScalar(initial_heading_rad) || segments.empty()) {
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

double PiecewiseCubicTrajectory2D::totalDurationSec() const {
  double total = 0.0;
  for (const auto& seg : segments) {
    total += seg.dt;
  }
  return total;
}

// ======================== RoadReachabilityEngine2D ========================

StatusCode RoadReachabilityEngine2D::computeLayerReachability(
    const std::vector<DynamicRoadObstacle2D>& obstacles,
    const TimeLayerGrid& grid,
    double max_stale_sec,
    std::vector<RoadReachabilitySet2D>& out_sets) const {
  out_sets.clear();
  if (!grid.isValid()) {
    return StatusCode::kInvalidInput;
  }
  if (!isFiniteScalar(max_stale_sec) || max_stale_sec < 0.0) {
    return StatusCode::kInvalidConfig;
  }

  for (const auto& obs : obstacles) {
    if (!obs.isValid()) {
      return StatusCode::kInvalidInput;
    }
    const double age = grid.t_ref_sec - obs.stamp_sec;
    if (age > max_stale_sec || obs.stamp_sec > grid.t_ref_sec + kFutureStampTolSec) {
      return StatusCode::kStalePrediction;
    }
  }

  const int num_layers = static_cast<int>(grid.layer_end_sec.size());
  out_sets.resize(static_cast<size_t>(num_layers));

  for (int n = 0; n < num_layers; ++n) {
    RoadReachabilitySet2D& layer = out_sets[static_cast<size_t>(n)];
    layer.layer_index = n;
    layer.t_start_sec = grid.layerStartSec(n);
    layer.t_end_sec = grid.layerEndSec(n);
    layer.obstacles.reserve(obstacles.size());

    for (const auto& obs : obstacles) {
      const double dt_horizon =
          std::max(0.0, layer.t_end_sec - obs.stamp_sec) + obs.uncertainty.totalDelaySec();
      const double half_l =
          obs.half_length_m + obs.uncertainty.pos_error_lon_m + obs.v_lon_max_mps * dt_horizon;
      const double half_w =
          obs.half_width_m + obs.uncertainty.pos_error_lat_m + obs.v_lat_max_mps * dt_horizon;

      StaticRoadObstacle2D poly_obs;
      poly_obs.id = obs.id;
      poly_obs.polygon =
          ConvexPolygon2D::fromOrientedBox(obs.center_m, obs.heading_rad, half_l, half_w);
      layer.obstacles.push_back(std::move(poly_obs));
    }

    std::sort(layer.obstacles.begin(), layer.obstacles.end(),
              [](const StaticRoadObstacle2D& lhs, const StaticRoadObstacle2D& rhs) {
                return lhs.id < rhs.id;
              });
  }

  return StatusCode::kOk;
}

// ======================== RoadCorridorBuilder2D ========================

StatusCode RoadCorridorBuilder2D::buildCorridor(
    const ReferenceLine2D& ref_line,
    const RoadTopologyBranch& branch,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
    const ConvexPolygon2D& ego_footprint_local,
    const TimeLayerGrid& time_grid,
    const RoadCorridorBuildConfig2D& cfg,
    TimeLayeredRoadCorridor2D& out_corridor) const {
  out_corridor = TimeLayeredRoadCorridor2D{};
  if (!cfg.isValid()) {
    return StatusCode::kInvalidConfig;
  }
  if (!ref_line.isValid() || !ego_footprint_local.isValid() || !time_grid.isValid() ||
      branch.waypoints.size() < 2) {
    return StatusCode::kInvalidInput;
  }
  for (const auto& wp : branch.waypoints) {
    if (!isFiniteVec2(wp)) {
      return StatusCode::kInvalidInput;
    }
  }
  for (const auto& obs : static_obstacles) {
    if (!obs.isValid()) {
      return StatusCode::kInvalidInput;
    }
  }
  for (const auto& rs : dynamic_sets) {
    for (const auto& obs : rs.obstacles) {
      if (!obs.isValid()) {
        return StatusCode::kInvalidInput;
      }
    }
  }

  const size_t num_spatial_segs = branch.waypoints.size() - 1;
  const size_t num_grid_layers = time_grid.layer_end_sec.size();
  if (cfg.mode == CorridorMode::kTimeLayeredDynamic && dynamic_sets.size() != num_grid_layers) {
    return StatusCode::kInvalidInput;
  }

  // 解析每段航向区间
  std::vector<double> h_min(num_spatial_segs, 0.0);
  std::vector<double> h_max(num_spatial_segs, 0.0);
  const bool explicit_headings =
      !branch.segment_heading_min_rad.empty() || !branch.segment_heading_max_rad.empty();
  if (explicit_headings) {
    if (branch.segment_heading_min_rad.size() != num_spatial_segs ||
        branch.segment_heading_max_rad.size() != num_spatial_segs) {
      return StatusCode::kInvalidInput;
    }
    for (size_t p = 0; p < num_spatial_segs; ++p) {
      if (!isFiniteScalar(branch.segment_heading_min_rad[p]) ||
          !isFiniteScalar(branch.segment_heading_max_rad[p]) ||
          branch.segment_heading_max_rad[p] < branch.segment_heading_min_rad[p]) {
        return StatusCode::kInvalidInput;
      }
      h_min[p] = branch.segment_heading_min_rad[p];
      h_max[p] = branch.segment_heading_max_rad[p];
    }
  } else {
    for (size_t p = 0; p < num_spatial_segs; ++p) {
      const Eigen::Vector2d d = branch.waypoints[p + 1] - branch.waypoints[p];
      const double psi = (d.squaredNorm() > 1e-20) ? std::atan2(d.y(), d.x()) : 0.0;
      h_min[p] = psi - cfg.default_heading_tol_rad;
      h_max[p] = psi + cfg.default_heading_tol_rad;
    }
  }

  // 提取左右路沿折线边
  auto curb_edges = extractPolylineEdges(ref_line.leftBoundaryPolyline());
  const auto right_edges = extractPolylineEdges(ref_line.rightBoundaryPolyline());
  curb_edges.insert(curb_edges.end(), right_edges.begin(), right_edges.end());

  out_corridor.branch_id = branch.branch_id;
  out_corridor.mode = cfg.mode;
  out_corridor.time_grid = time_grid;
  out_corridor.segment_heading_min_rad = h_min;
  out_corridor.segment_heading_max_rad = h_max;

  const size_t num_output_layers =
      (cfg.mode == CorridorMode::kTimeLayeredDynamic) ? num_grid_layers : 1;
  out_corridor.raw_layers.resize(num_output_layers);
  out_corridor.ego_ref_layers.resize(num_output_layers);

  bool any_layer_empty = false;
  for (size_t n = 0; n < num_output_layers; ++n) {
    std::vector<StaticRoadObstacle2D> layer_obstacles = static_obstacles;
    if (cfg.mode == CorridorMode::kTimeLayeredDynamic) {
      const auto& dyn = dynamic_sets[n].obstacles;
      layer_obstacles.insert(layer_obstacles.end(), dyn.begin(), dyn.end());
    } else if (cfg.mode == CorridorMode::kWorstCaseStatic) {
      for (const auto& rs : dynamic_sets) {
        layer_obstacles.insert(layer_obstacles.end(), rs.obstacles.begin(), rs.obstacles.end());
      }
    }

    out_corridor.raw_layers[n].resize(num_spatial_segs);
    out_corridor.ego_ref_layers[n].resize(num_spatial_segs);
    bool layer_has_valid_ego_poly = false;

    for (size_t p = 0; p < num_spatial_segs; ++p) {
      HalfspacePolytope2D raw_poly = buildRawRoadSegmentPolytope(
          branch.waypoints[p], branch.waypoints[p + 1], curb_edges, layer_obstacles, cfg);
      HalfspacePolytope2D ego_poly;
      if (raw_poly.isValid()) {
        ego_poly = raw_poly.erodeByFootprint(ego_footprint_local, h_min[p], h_max[p]);
      }
      if (ego_poly.isValid()) {
        layer_has_valid_ego_poly = true;
      }
      out_corridor.raw_layers[n][p] = std::move(raw_poly);
      out_corridor.ego_ref_layers[n][p] = std::move(ego_poly);
    }

    if (!layer_has_valid_ego_poly) {
      any_layer_empty = true;
    }
  }

  return any_layer_empty ? StatusCode::kEmptyCorridor : StatusCode::kOk;
}

StatusCode RoadCorridorBuilder2D::buildTopologyCorridors(
    const ReferenceLine2D& ref_line,
    const std::vector<RoadTopologyBranch>& branches,
    const std::vector<StaticRoadObstacle2D>& static_obstacles,
    const std::vector<RoadReachabilitySet2D>& dynamic_sets,
    const ConvexPolygon2D& ego_footprint_local,
    const TimeLayerGrid& time_grid,
    const RoadCorridorBuildConfig2D& cfg,
    std::vector<TimeLayeredRoadCorridor2D>& out_corridors,
    std::vector<StatusCode>& out_statuses) const {
  out_corridors.clear();
  out_statuses.clear();
  if (branches.empty()) {
    return StatusCode::kInvalidInput;
  }
  out_corridors.resize(branches.size());
  out_statuses.resize(branches.size(), StatusCode::kEmptyCorridor);

  bool any_feasible = false;
  for (size_t i = 0; i < branches.size(); ++i) {
    const StatusCode st = buildCorridor(ref_line, branches[i], static_obstacles, dynamic_sets,
                                        ego_footprint_local, time_grid, cfg, out_corridors[i]);
    out_statuses[i] = st;
    if (st == StatusCode::kInvalidConfig || st == StatusCode::kInvalidInput) {
      return st;
    }
    if (st == StatusCode::kOk) {
      any_feasible = true;
    }
  }
  return any_feasible ? StatusCode::kOk : StatusCode::kEmptyCorridor;
}

}  // namespace sando_core
