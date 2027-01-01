#include "sando_core/corridor_builder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace sando_core {
namespace {

constexpr double kGeomEps = 1e-9;

Eigen::Vector3d clampToBox(const Eigen::Vector3d& p,
                           const Eigen::Vector3d& bmin,
                           const Eigen::Vector3d& bmax) {
  return p.cwiseMax(bmin).cwiseMin(bmax);
}

// AABB 支撑函数 min_{q in box} n^T q，O(1) 精确判断障碍物盒是否已被半空间 n^T x <= b 完整排除
double boxMinSupport(const Eigen::Vector3d& n,
                     const Eigen::Vector3d& bmin,
                     const Eigen::Vector3d& bmax) {
  double s = 0.0;
  for (int i = 0; i < 3; ++i) {
    s += (n(i) >= 0.0) ? (n(i) * bmin(i)) : (n(i) * bmax(i));
  }
  return s;
}

// 线段 [p0, p1] 到 AABB [bmin, bmax] 的精确最近点对 (x_seg, q_box)。
// 距离平方函数 f(lambda) 在 [0,1] 上为分段凸二次函数，至多 6 个断点，解析闭式求全局最优。
double closestSegmentToBox(const Eigen::Vector3d& p0,
                           const Eigen::Vector3d& p1,
                           const Eigen::Vector3d& bmin,
                           const Eigen::Vector3d& bmax,
                           Eigen::Vector3d& x_seg_out,
                           Eigen::Vector3d& q_box_out) {
  const Eigen::Vector3d dir = p1 - p0;
  if (dir.squaredNorm() <= 1e-24) {
    x_seg_out = p0;
    q_box_out = clampToBox(p0, bmin, bmax);
    return (q_box_out - x_seg_out).norm();
  }

  std::array<double, 8> breaks{};
  size_t n_breaks = 0;
  breaks[n_breaks++] = 0.0;
  breaks[n_breaks++] = 1.0;

  for (int i = 0; i < 3; ++i) {
    if (std::abs(dir(i)) > 1e-12) {
      const double t_lo = (bmin(i) - p0(i)) / dir(i);
      const double t_hi = (bmax(i) - p0(i)) / dir(i);
      if (t_lo > 0.0 && t_lo < 1.0) breaks[n_breaks++] = t_lo;
      if (t_hi > 0.0 && t_hi < 1.0) breaks[n_breaks++] = t_hi;
    }
  }

  std::sort(breaks.begin(), breaks.begin() + static_cast<std::ptrdiff_t>(n_breaks));

  double best_dist_sq = std::numeric_limits<double>::infinity();
  Eigen::Vector3d best_x = p0;
  Eigen::Vector3d best_q = clampToBox(p0, bmin, bmax);

  auto evalCandidate = [&](double lam) {
    const Eigen::Vector3d x = p0 + lam * dir;
    const Eigen::Vector3d q = clampToBox(x, bmin, bmax);
    const double d2 = (q - x).squaredNorm();
    if (d2 < best_dist_sq) {
      best_dist_sq = d2;
      best_x = x;
      best_q = q;
    }
  };

  evalCandidate(0.0);
  evalCandidate(1.0);

  for (size_t k = 0; k + 1 < n_breaks; ++k) {
    const double la = breaks[k];
    const double lb = breaks[k + 1];
    if (lb - la <= 1e-15) continue;

    const double lm = 0.5 * (la + lb);
    const Eigen::Vector3d xm = p0 + lm * dir;

    // 在开区间 (la, lb) 内，各坐标的活跃钳位边界恒定
    double denom = 0.0;
    double numer = 0.0;
    for (int i = 0; i < 3; ++i) {
      if (xm(i) < bmin(i)) {
        denom += dir(i) * dir(i);
        numer -= (p0(i) - bmin(i)) * dir(i);
      } else if (xm(i) > bmax(i)) {
        denom += dir(i) * dir(i);
        numer -= (p0(i) - bmax(i)) * dir(i);
      }
    }

    if (denom > 1e-18) {
      const double l_star = std::clamp(numer / denom, la, lb);
      evalCandidate(l_star);
    } else {
      evalCandidate(lm);
    }
  }

  x_seg_out = best_x;
  q_box_out = best_q;
  return std::sqrt(std::max(0.0, best_dist_sq));
}

struct Halfspace {
  Eigen::Vector3d n;
  double b;
};

struct RankedObstacle {
  double dist;
  int id;
  Eigen::Vector3d bmin;
  Eigen::Vector3d bmax;
  Eigen::Vector3d x_seg;
  Eigen::Vector3d q_box;
};

}  // namespace

HalfspacePolytope3D CorridorBuilder::buildSegmentPolytope(
    const Eigen::Vector3d& seg_start,
    const Eigen::Vector3d& seg_end,
    const std::vector<InflatedObstacleBox>& obstacles,
    const CorridorBuildConfig& cfg) const {
  HalfspacePolytope3D empty_poly;
  if (!cfg.isValid() || !isFiniteVec3(seg_start) || !isFiniteVec3(seg_end)) {
    return empty_poly;
  }

  // 局部规划窗与全局地图边界求交
  const Eigen::Vector3d seg_min = seg_start.cwiseMin(seg_end) - cfg.local_bbox_half_extents_m;
  const Eigen::Vector3d seg_max = seg_start.cwiseMax(seg_end) + cfg.local_bbox_half_extents_m;
  const Eigen::Vector3d win_min = seg_min.cwiseMax(cfg.map_min_m);
  const Eigen::Vector3d win_max = seg_max.cwiseMin(cfg.map_max_m);

  if ((win_max - win_min).minCoeff() <= kGeomEps) {
    return empty_poly;
  }

  const Eigen::Vector3d midpoint = 0.5 * (seg_start + seg_end);
  // 初始 6 个轴对齐边界半空间
  std::vector<Halfspace> planes;
  planes.reserve(6 + obstacles.size());
  planes.push_back({Eigen::Vector3d(1.0, 0.0, 0.0), win_max.x()});
  planes.push_back({Eigen::Vector3d(-1.0, 0.0, 0.0), -win_min.x()});
  planes.push_back({Eigen::Vector3d(0.0, 1.0, 0.0), win_max.y()});
  planes.push_back({Eigen::Vector3d(0.0, -1.0, 0.0), -win_min.y()});
  planes.push_back({Eigen::Vector3d(0.0, 0.0, 1.0), win_max.z()});
  planes.push_back({Eigen::Vector3d(0.0, 0.0, -1.0), -win_min.z()});

  const Eigen::Vector3d margin_vec = Eigen::Vector3d::Constant(cfg.safety_margin_m);
  std::vector<RankedObstacle> ranked;
  ranked.reserve(obstacles.size());

  for (const auto& obs : obstacles) {
    if (!obs.isValid()) {
      return empty_poly;
    }
    const Eigen::Vector3d bmin = obs.min_corner_m - margin_vec;
    const Eigen::Vector3d bmax = obs.max_corner_m + margin_vec;

    // 快速跳过与局部窗完全不相交的障碍物
    if (bmax.x() < win_min.x() - kGeomEps || bmin.x() > win_max.x() + kGeomEps ||
        bmax.y() < win_min.y() - kGeomEps || bmin.y() > win_max.y() + kGeomEps ||
        bmax.z() < win_min.z() - kGeomEps || bmin.z() > win_max.z() + kGeomEps) {
      continue;
    }

    Eigen::Vector3d x_seg = Eigen::Vector3d::Zero();
    Eigen::Vector3d q_box = Eigen::Vector3d::Zero();
    const double d = closestSegmentToBox(seg_start, seg_end, bmin, bmax, x_seg, q_box);
    ranked.push_back({d, obs.obstacle_id, bmin, bmax, x_seg, q_box});
  }

  // 确定性排序：优先由近及远裁剪，确保同输入 100% 产生同输出
  std::sort(ranked.begin(), ranked.end(), [](const RankedObstacle& lhs, const RankedObstacle& rhs) {
    if (std::abs(lhs.dist - rhs.dist) > 1e-12) {
      return lhs.dist < rhs.dist;
    }
    if (lhs.id != rhs.id) {
      return lhs.id < rhs.id;
    }
    for (int i = 0; i < 3; ++i) {
      if (lhs.bmin(i) != rhs.bmin(i)) {
        return lhs.bmin(i) < rhs.bmin(i);
      }
    }
    return false;
  });

  for (const auto& ro : ranked) {
    // 若障碍物盒已被任一已有半空间完整排除，则无需添加冗余面
    bool already_separated = false;
    for (const auto& hp : planes) {
      if (boxMinSupport(hp.n, ro.bmin, ro.bmax) >= hp.b - 1e-12) {
        already_separated = true;
        break;
      }
    }
    if (already_separated) {
      continue;
    }

    if (ro.dist > kGeomEps) {
      // 线段与障碍物严格分离：精确支撑分离超平面，100% 包含整段且 100% 排除障碍物盒
      const Eigen::Vector3d n = (ro.q_box - ro.x_seg) / ro.dist;
      const double b = n.dot(ro.q_box);
      planes.push_back({n, b});
    } else {
      // 线段穿透障碍物：若中点亦在障碍物内，无法构造包含参考种子的安全走廊，返回空多面体
      const Eigen::Vector3d q_mid = clampToBox(midpoint, ro.bmin, ro.bmax);
      const Eigen::Vector3d diff = q_mid - midpoint;
      const double d_mid = diff.norm();
      if (d_mid <= kGeomEps) {
        return empty_poly;
      }
      const Eigen::Vector3d n = diff / d_mid;
      const double b = n.dot(q_mid);
      planes.push_back({n, b});
    }
  }

  HalfspacePolytope3D poly;
  poly.A.resize(static_cast<Eigen::Index>(planes.size()), 3);
  poly.b.resize(static_cast<Eigen::Index>(planes.size()));
  for (size_t i = 0; i < planes.size(); ++i) {
    poly.A.row(static_cast<Eigen::Index>(i)) = planes[i].n.transpose();
    poly.b(static_cast<Eigen::Index>(i)) = planes[i].b;
  }
  poly.interior_seed = midpoint;

  Eigen::Vector3d witness = midpoint;
  if (!poly.isNonEmpty(&witness)) {
    return empty_poly;
  }
  if (!poly.contains(poly.interior_seed, 1e-9)) {
    poly.interior_seed = witness;
  }
  return poly;
}

StatusCode CorridorBuilder::buildCorridor(const std::vector<Eigen::Vector3d>& path_waypoints,
                                          const std::vector<InflatedObstacleBox>& static_obstacles,
                                          const std::vector<ReachabilitySet>& dynamic_sets,
                                          const TimeLayerGrid& time_grid,
                                          const CorridorBuildConfig& cfg,
                                          TimeLayeredCorridor& out_corridor) const {
  out_corridor = TimeLayeredCorridor{};
  if (!cfg.isValid()) {
    return StatusCode::kInvalidConfig;
  }
  if (!time_grid.isValid() || path_waypoints.size() < 2) {
    return StatusCode::kInvalidInput;
  }
  for (const auto& wp : path_waypoints) {
    if (!isFiniteVec3(wp)) {
      return StatusCode::kInvalidInput;
    }
  }
  for (const auto& box : static_obstacles) {
    if (!box.isValid()) {
      return StatusCode::kInvalidInput;
    }
  }
  for (const auto& rs : dynamic_sets) {
    for (const auto& box : rs.obstacle_boxes) {
      if (!box.isValid()) {
        return StatusCode::kInvalidInput;
      }
    }
  }

  const size_t num_time_layers_grid = time_grid.layer_end_sec.size();
  const size_t num_spatial_segs = path_waypoints.size() - 1;

  if (cfg.mode == CorridorMode::kTimeLayeredDynamic &&
      dynamic_sets.size() != num_time_layers_grid) {
    return StatusCode::kInvalidInput;
  }

  out_corridor.mode = cfg.mode;
  out_corridor.time_grid = time_grid;

  const size_t num_output_layers =
      (cfg.mode == CorridorMode::kTimeLayeredDynamic) ? num_time_layers_grid : 1;
  out_corridor.layers.resize(num_output_layers);

  bool any_layer_empty = false;
  for (size_t n = 0; n < num_output_layers; ++n) {
    std::vector<InflatedObstacleBox> layer_obstacles = static_obstacles;
    if (cfg.mode == CorridorMode::kTimeLayeredDynamic) {
      const auto& dyn_boxes = dynamic_sets[n].obstacle_boxes;
      layer_obstacles.insert(layer_obstacles.end(), dyn_boxes.begin(), dyn_boxes.end());
    } else if (cfg.mode == CorridorMode::kWorstCaseStatic) {
      for (const auto& rs : dynamic_sets) {
        layer_obstacles.insert(layer_obstacles.end(), rs.obstacle_boxes.begin(),
                               rs.obstacle_boxes.end());
      }
    }
    // CorridorMode::kStaticOnly 严格不合入 dynamic_sets（根治原版 static 模式偷偷膨胀动态障碍）

    out_corridor.layers[n].resize(num_spatial_segs);
    bool layer_has_valid_poly = false;
    for (size_t p = 0; p < num_spatial_segs; ++p) {
      HalfspacePolytope3D poly =
          buildSegmentPolytope(path_waypoints[p], path_waypoints[p + 1], layer_obstacles, cfg);
      if (poly.isValid()) {
        layer_has_valid_poly = true;
      }
      out_corridor.layers[n][p] = std::move(poly);
    }
    if (!layer_has_valid_poly) {
      any_layer_empty = true;
    }
  }

  return any_layer_empty ? StatusCode::kEmptyCorridor : StatusCode::kOk;
}

}  // namespace sando_core
