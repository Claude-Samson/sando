#pragma once

#include <Eigen/Core>
#include <cmath>
#include <string>
#include <vector>

#include "sando_core/polytope.hpp"
#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

constexpr double kPi = 3.14159265358979323846;

inline bool isFiniteVec2(const Eigen::Vector2d& v) {
  return std::isfinite(v.x()) && std::isfinite(v.y());
}

inline double wrapAnglePi(double angle_rad) {
  if (!std::isfinite(angle_rad)) {
    return angle_rad;
  }
  double a = std::fmod(angle_rad + kPi, 2.0 * kPi);
  if (a <= 0.0) {
    a += 2.0 * kPi;
  }
  return a - kPi;
}

inline Eigen::Matrix2d rotation2D(double heading_rad) {
  const double c = std::cos(heading_rad);
  const double s = std::sin(heading_rad);
  Eigen::Matrix2d R;
  R << c, -s, s, c;
  return R;
}

// 逆时针（CCW）有序 2D 凸多边形（>= 3 有限顶点、严格正面积）
struct ConvexPolygon2D {
  std::vector<Eigen::Vector2d> vertices;

  bool isValid() const;
  double signedArea() const;
  double supportMax(const Eigen::Vector2d& dir) const;
  double supportMin(const Eigen::Vector2d& dir) const;
  bool contains(const Eigen::Vector2d& p, double tol = 1e-9) const;
  ConvexPolygon2D transformed(const Eigen::Vector2d& pos, double heading_rad) const;

  static ConvexPolygon2D fromOrientedBox(const Eigen::Vector2d& center,
                                         double heading_rad,
                                         double half_length_m,
                                         double half_width_m);

  // 局部车体系非对称矩形包络（参考点为原点，+x 前向，+y 左向）
  static ConvexPolygon2D fromAsymmetricBox(double front_overhang_m,
                                           double rear_overhang_m,
                                           double half_width_m);

  // 精确分离轴定理（SAT）相交检测
  static bool intersects(const ConvexPolygon2D& a,
                         const ConvexPolygon2D& b,
                         double tol = 1e-9);

  // 精确线段与凸多边形相交检测
  static bool intersectsSegment(const ConvexPolygon2D& poly,
                                const Eigen::Vector2d& s0,
                                const Eigen::Vector2d& s1,
                                double tol = 1e-9);

  // 精确线段到线段最近点对与欧氏距离
  static double closestSegmentToSegment(const Eigen::Vector2d& a0,
                                        const Eigen::Vector2d& a1,
                                        const Eigen::Vector2d& b0,
                                        const Eigen::Vector2d& b1,
                                        Eigen::Vector2d& x_a_out,
                                        Eigen::Vector2d& x_b_out);

  // 精确线段到凸多边形最近点对与欧氏距离（相交时距离返回 0）
  static double closestSegmentToPolygon(const Eigen::Vector2d& s0,
                                        const Eigen::Vector2d& s1,
                                        const ConvexPolygon2D& poly,
                                        Eigen::Vector2d& x_seg_out,
                                        Eigen::Vector2d& q_poly_out);
};

// 2D 凸多面体：A * x <= b（每行法向量非零、无 NaN/Inf）
struct HalfspacePolytope2D {
  Eigen::Matrix<double, Eigen::Dynamic, 2> A;
  Eigen::VectorXd b;
  Eigen::Vector2d interior_seed{Eigen::Vector2d::Zero()};

  bool isValid() const;
  double maxViolation(const Eigen::Vector2d& p) const;
  bool contains(const Eigen::Vector2d& p, double tol = 1e-9) const;

  // 检查完整凸多边形包络对本多面体的最大违背量（<= 0 表示整车多边形 100% 位于走廊内）
  double maxFootprintViolation(const ConvexPolygon2D& world_footprint) const;

  // 确定性精确 2D Seidel LP 非空性与交集检测
  bool isNonEmpty(Eigen::Vector2d* witness_out = nullptr, double tol = 1e-9) const;
  static bool intersects(const HalfspacePolytope2D& lhs,
                         const HalfspacePolytope2D& rhs,
                         Eigen::Vector2d* witness_out = nullptr,
                         double tol = 1e-9);

  // 航向区间精确 Minkowski 内缩：
  // 返回参考点配置空间多面体，保证只要参考点 p 落入该多面体且航向 psi in [heading_min, heading_max]，
  // 则 p + R(psi) * footprint_local 必 100% 落入原始多面体内。
  HalfspacePolytope2D erodeByFootprint(const ConvexPolygon2D& footprint_local,
                                       double heading_min_rad,
                                       double heading_max_rad) const;
};

struct ReferenceLinePoint2D {
  Eigen::Vector2d pos{Eigen::Vector2d::Zero()};
  double s{0.0};
  double heading_rad{0.0};
  double curvature{0.0};
  double left_width_m{0.0};   // 参考线向左至左路沿/边界距离（> 0）
  double right_width_m{0.0};  // 参考线向右至右路沿/边界距离（> 0）
};

struct FrenetPoint2D {
  double s{0.0};
  double l{0.0};
  double heading_ref_rad{0.0};
  bool valid{false};
};

// 道路参考线：支持 Frenet <-> Cartesian 统一坐标映射与左右路沿折线提取
struct ReferenceLine2D {
  std::vector<ReferenceLinePoint2D> points;

  bool isValid() const;
  double totalLengthM() const;

  static StatusCode fromWaypoints(const std::vector<Eigen::Vector2d>& waypoints,
                                  const std::vector<double>& left_widths_m,
                                  const std::vector<double>& right_widths_m,
                                  ReferenceLine2D& out_ref);

  FrenetPoint2D cartesianToFrenet(const Eigen::Vector2d& xy) const;
  bool frenetToCartesian(double s,
                         double l,
                         Eigen::Vector2d& xy_out,
                         double* heading_ref_out = nullptr) const;

  std::vector<Eigen::Vector2d> leftBoundaryPolyline() const;
  std::vector<Eigen::Vector2d> rightBoundaryPolyline() const;
};

// 单个道路通行拓扑候选（如保持车道、左/右并线、路口转弯）
struct RoadTopologyBranch {
  int branch_id{0};
  std::string label{"keep_lane"};
  std::vector<Eigen::Vector2d> waypoints;           // P + 1 个空间路点
  std::vector<double> segment_heading_min_rad;      // 可选，长度 P；为空时按段切向 +/- default_heading_tol_rad 自动生成
  std::vector<double> segment_heading_max_rad;      // 可选，长度 P
};

struct UncertaintyBudget2D {
  double pos_error_lon_m{0.0};
  double pos_error_lat_m{0.0};
  double communication_delay_sec{0.0};
  double perception_delay_sec{0.0};

  bool isValid() const {
    return isFiniteScalar(pos_error_lon_m) && pos_error_lon_m >= 0.0 &&
           isFiniteScalar(pos_error_lat_m) && pos_error_lat_m >= 0.0 &&
           isFiniteScalar(communication_delay_sec) && communication_delay_sec >= 0.0 &&
           isFiniteScalar(perception_delay_sec) && perception_delay_sec >= 0.0;
  }

  double totalDelaySec() const { return communication_delay_sec + perception_delay_sec; }
};

struct StaticRoadObstacle2D {
  int id{0};
  ConvexPolygon2D polygon;

  bool isValid() const { return polygon.isValid(); }
};

// 2D 有向动态道路障碍物（采用航向对齐的纵/横向速度上界，取代 UAV 标量各向同性膨胀）
struct DynamicRoadObstacle2D {
  int id{0};
  double stamp_sec{0.0};
  Eigen::Vector2d center_m{Eigen::Vector2d::Zero()};
  double heading_rad{0.0};
  double half_length_m{0.0};
  double half_width_m{0.0};
  double v_lon_max_mps{0.0};  // 沿自身航向的纵向速度上界（>= 0）
  double v_lat_max_mps{0.0};  // 垂直自身航向的横向速度上界（>= 0）
  UncertaintyBudget2D uncertainty{};

  bool isValid() const {
    return isFiniteScalar(stamp_sec) && isFiniteVec2(center_m) && isFiniteScalar(heading_rad) &&
           isFiniteScalar(half_length_m) && half_length_m > 0.0 &&
           isFiniteScalar(half_width_m) && half_width_m > 0.0 &&
           isFiniteScalar(v_lon_max_mps) && v_lon_max_mps >= 0.0 &&
           isFiniteScalar(v_lat_max_mps) && v_lat_max_mps >= 0.0 && uncertainty.isValid();
  }
};

struct RoadReachabilitySet2D {
  int layer_index{0};
  double t_start_sec{0.0};
  double t_end_sec{0.0};
  std::vector<StaticRoadObstacle2D> obstacles;
};

struct TimeLayeredRoadCorridor2D {
  int branch_id{0};
  CorridorMode mode{CorridorMode::kTimeLayeredDynamic};
  TimeLayerGrid time_grid;
  std::vector<double> segment_heading_min_rad;  // 长度 P
  std::vector<double> segment_heading_max_rad;  // 长度 P
  // raw_layers[n][p]：未内缩的可通行自由空间（约束整车多边形包络）
  std::vector<std::vector<HalfspacePolytope2D>> raw_layers;
  // ego_ref_layers[n][p]：经航向区间精确 Minkowski 内缩后的参考点配置空间走廊
  std::vector<std::vector<HalfspacePolytope2D>> ego_ref_layers;

  int numTimeLayers() const { return static_cast<int>(raw_layers.size()); }

  int numSpatialSegments(int layer_idx) const {
    if (layer_idx < 0 || layer_idx >= numTimeLayers()) {
      return 0;
    }
    return static_cast<int>(raw_layers[static_cast<size_t>(layer_idx)].size());
  }

  int mappedLayerIndex(int seg_idx) const {
    return (mode == CorridorMode::kTimeLayeredDynamic) ? seg_idx : 0;
  }
};

// 单段 2D 三次多项式轨迹 p(tau) = a*tau^3 + b*tau^2 + c*tau + d, tau in [0, dt]
struct CubicSegment2D {
  double dt{0.0};
  Eigen::Vector2d a{Eigen::Vector2d::Zero()};
  Eigen::Vector2d b{Eigen::Vector2d::Zero()};
  Eigen::Vector2d c{Eigen::Vector2d::Zero()};
  Eigen::Vector2d d{Eigen::Vector2d::Zero()};

  bool isValid() const;
  Eigen::Vector2d pos(double tau) const;
  Eigen::Vector2d vel(double tau) const;
  Eigen::Vector2d acc(double tau) const;
  Eigen::Vector2d jerk() const;
  double headingRad(double tau, double fallback_heading_rad) const;

  Eigen::Matrix<double, 2, 4> positionControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 2, 3> velocityControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 2, 2> accelControlPoints(ControlPointBasis basis) const;

  static CubicSegment2D fromHermite(double dt,
                                    const Eigen::Vector2d& p0,
                                    const Eigen::Vector2d& v0,
                                    const Eigen::Vector2d& p1,
                                    const Eigen::Vector2d& v1);
};

struct PiecewiseCubicTrajectory2D {
  double t_start_sec{0.0};
  double initial_heading_rad{0.0};  // 零速采样时的航向回退
  std::vector<CubicSegment2D> segments;
  std::vector<int> assigned_polytope_indices;

  bool isValid() const;
  double totalDurationSec() const;
};

}  // namespace sando_core
