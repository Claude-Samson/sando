#pragma once

#include <Eigen/Core>
#include <vector>

#include "sando_core/types.hpp"

namespace sando_core {

// 凸多面体：A * x <= b（每行法向量非零、无 NaN/Inf）
struct HalfspacePolytope3D {
  Eigen::Matrix<double, Eigen::Dynamic, 3> A;
  Eigen::VectorXd b;
  Eigen::Vector3d interior_seed{Eigen::Vector3d::Zero()};

  bool isValid() const;
  bool isNonEmpty(Eigen::Vector3d* witness_out = nullptr, double tol = 1e-9) const;
  double maxViolation(const Eigen::Vector3d& p) const;
  bool contains(const Eigen::Vector3d& p, double tol = 1e-9) const;

  // 精确检测两个凸多面体是否存在非空交集（内置确定性 3D Seidel LP）
  static bool intersects(const HalfspacePolytope3D& lhs,
                         const HalfspacePolytope3D& rhs,
                         Eigen::Vector3d* witness_out = nullptr,
                         double tol = 1e-9);
};

enum class CorridorMode : int {
  kStaticOnly = 0,          // 仅静态障碍（绝不膨胀动态障碍）
  kWorstCaseStatic = 1,     // 按总时域最坏可达集构造 1 组空间走廊 [P]
  kTimeLayeredDynamic = 2,  // 按时间层构造二维走廊 C[n][p]，n in [0,N), p in [0,P)
};

struct TimeLayeredCorridor {
  CorridorMode mode{CorridorMode::kTimeLayeredDynamic};
  TimeLayerGrid time_grid;
  // layers[n][p]：当 mode != kTimeLayeredDynamic 时 layers.size() == 1
  std::vector<std::vector<HalfspacePolytope3D>> layers;

  int numTimeLayers() const { return static_cast<int>(layers.size()); }

  int numSpatialSegments(int layer_idx) const {
    if (layer_idx < 0 || layer_idx >= numTimeLayers()) {
      return 0;
    }
    return static_cast<int>(layers[static_cast<size_t>(layer_idx)].size());
  }

  int mappedLayerIndex(int seg_idx) const {
    return (mode == CorridorMode::kTimeLayeredDynamic) ? seg_idx : 0;
  }

  const HalfspacePolytope3D& at(int seg_idx, int poly_idx) const {
    const int layer_idx = mappedLayerIndex(seg_idx);
    return layers[static_cast<size_t>(layer_idx)][static_cast<size_t>(poly_idx)];
  }
};

}  // namespace sando_core
