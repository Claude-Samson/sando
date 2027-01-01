#include "sando_core/polytope.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <vector>

namespace sando_core {
namespace {

constexpr double kZeroNormEps = 1e-12;
constexpr double kLpBoxBound = 1e6;

// 确定性低维精确线性规划（Seidel 1991，dim in {1, 2, 3}）：
// 求解 min obj^T x  s.t.  A[i] * x <= b[i], x in [-box_bound, box_bound]^dim
bool solveLowDimLP(int dim,
                   const std::vector<std::array<double, 3>>& A,
                   const std::vector<double>& b,
                   const std::array<double, 3>& obj,
                   double box_bound,
                   std::array<double, 3>& x_out,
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

  std::array<double, 3> x{0.0, 0.0, 0.0};
  for (int j = 0; j < dim; ++j) {
    x[static_cast<size_t>(j)] = (obj[static_cast<size_t>(j)] >= 0.0) ? -box_bound : box_bound;
  }

  for (size_t i = 0; i < A.size(); ++i) {
    double lhs = 0.0;
    for (int j = 0; j < dim; ++j) {
      lhs += A[i][static_cast<size_t>(j)] * x[static_cast<size_t>(j)];
    }
    if (lhs <= b[i] + tol) {
      continue;
    }

    // 选择绝对值最大的主元坐标 k，沿超平面 A[i] * x = b[i] 降维
    int pivot = 0;
    double max_abs = std::abs(A[i][0]);
    for (int j = 1; j < dim; ++j) {
      const double v = std::abs(A[i][static_cast<size_t>(j)]);
      if (v > max_abs) {
        max_abs = v;
        pivot = j;
      }
    }
    if (max_abs <= kZeroNormEps) {
      if (b[i] < -tol) {
        return false;
      }
      continue;
    }

    const double ak = A[i][static_cast<size_t>(pivot)];
    const double alpha0 = b[i] / ak;

    std::array<int, 2> map_idx{0, 0};
    std::array<double, 2> alpha{0.0, 0.0};
    int sub_dim = 0;
    for (int j = 0; j < dim; ++j) {
      if (j == pivot) continue;
      map_idx[static_cast<size_t>(sub_dim)] = j;
      alpha[static_cast<size_t>(sub_dim)] = A[i][static_cast<size_t>(j)] / ak;
      ++sub_dim;
    }

    std::array<double, 3> obj_sub{0.0, 0.0, 0.0};
    for (int r = 0; r < sub_dim; ++r) {
      obj_sub[static_cast<size_t>(r)] =
          obj[static_cast<size_t>(map_idx[static_cast<size_t>(r)])] -
          obj[static_cast<size_t>(pivot)] * alpha[static_cast<size_t>(r)];
    }

    std::vector<std::array<double, 3>> A_sub;
    std::vector<double> b_sub;
    A_sub.reserve(i + 2);
    b_sub.reserve(i + 2);

    // 投影已有约束 0..i-1
    for (size_t p = 0; p < i; ++p) {
      const double apk = A[p][static_cast<size_t>(pivot)];
      std::array<double, 3> row{0.0, 0.0, 0.0};
      for (int r = 0; r < sub_dim; ++r) {
        row[static_cast<size_t>(r)] =
            A[p][static_cast<size_t>(map_idx[static_cast<size_t>(r)])] -
            apk * alpha[static_cast<size_t>(r)];
      }
      A_sub.push_back(row);
      b_sub.push_back(b[p] - apk * alpha0);
    }

    // 投影被消元坐标的盒界 -box_bound <= x_k <= box_bound
    {
      std::array<double, 3> row_hi{0.0, 0.0, 0.0};
      std::array<double, 3> row_lo{0.0, 0.0, 0.0};
      for (int r = 0; r < sub_dim; ++r) {
        row_hi[static_cast<size_t>(r)] = -alpha[static_cast<size_t>(r)];
        row_lo[static_cast<size_t>(r)] = alpha[static_cast<size_t>(r)];
      }
      A_sub.push_back(row_hi);
      b_sub.push_back(box_bound - alpha0);
      A_sub.push_back(row_lo);
      b_sub.push_back(box_bound + alpha0);
    }

    std::array<double, 3> y_sub{0.0, 0.0, 0.0};
    if (!solveLowDimLP(sub_dim, A_sub, b_sub, obj_sub, box_bound, y_sub, tol)) {
      return false;
    }

    double xk = alpha0;
    for (int r = 0; r < sub_dim; ++r) {
      const double yr = y_sub[static_cast<size_t>(r)];
      x[static_cast<size_t>(map_idx[static_cast<size_t>(r)])] = yr;
      xk -= alpha[static_cast<size_t>(r)] * yr;
    }
    x[static_cast<size_t>(pivot)] = xk;
  }

  // 最终复核所有约束（抑制病态消元带来的数值漂移）
  for (size_t i = 0; i < A.size(); ++i) {
    double lhs = 0.0;
    for (int j = 0; j < dim; ++j) {
      lhs += A[i][static_cast<size_t>(j)] * x[static_cast<size_t>(j)];
    }
    if (!std::isfinite(lhs) || lhs > b[i] + 10.0 * tol) {
      return false;
    }
  }

  x_out = x;
  return true;
}

bool appendNormalizedHalfspaces(const HalfspacePolytope3D& poly,
                                std::vector<std::array<double, 3>>& A_out,
                                std::vector<double>& b_out) {
  if (!poly.isValid()) {
    return false;
  }
  for (Eigen::Index r = 0; r < poly.A.rows(); ++r) {
    const Eigen::RowVector3d row = poly.A.row(r);
    const double nrm = row.norm();
    if (!std::isfinite(nrm) || nrm <= kZeroNormEps) {
      return false;
    }
    A_out.push_back({row(0) / nrm, row(1) / nrm, row(2) / nrm});
    b_out.push_back(poly.b(r) / nrm);
  }
  return true;
}

}  // namespace

bool HalfspacePolytope3D::isValid() const {
  if (A.rows() == 0 || A.rows() != b.rows()) {
    return false;
  }
  if (!isFiniteVec3(interior_seed)) {
    return false;
  }
  for (Eigen::Index r = 0; r < A.rows(); ++r) {
    if (!std::isfinite(b(r))) {
      return false;
    }
    double norm_sq = 0.0;
    for (int c = 0; c < 3; ++c) {
      const double v = A(r, c);
      if (!std::isfinite(v)) {
        return false;
      }
      norm_sq += v * v;
    }
    if (norm_sq <= kZeroNormEps * kZeroNormEps) {
      return false;
    }
  }
  return true;
}

double HalfspacePolytope3D::maxViolation(const Eigen::Vector3d& p) const {
  if (!isValid() || !isFiniteVec3(p)) {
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

bool HalfspacePolytope3D::contains(const Eigen::Vector3d& p, double tol) const {
  return maxViolation(p) <= tol;
}

bool HalfspacePolytope3D::isNonEmpty(Eigen::Vector3d* witness_out, double tol) const {
  if (!isValid()) {
    return false;
  }
  if (contains(interior_seed, tol)) {
    if (witness_out != nullptr) {
      *witness_out = interior_seed;
    }
    return true;
  }

  std::vector<std::array<double, 3>> A_norm;
  std::vector<double> b_norm;
  A_norm.reserve(static_cast<size_t>(A.rows()));
  b_norm.reserve(static_cast<size_t>(A.rows()));
  if (!appendNormalizedHalfspaces(*this, A_norm, b_norm)) {
    return false;
  }

  // 使用确定性非退化线性目标求解可行见证点
  const std::array<double, 3> obj{1.0, 0.37, 0.19};
  std::array<double, 3> sol{0.0, 0.0, 0.0};
  if (!solveLowDimLP(3, A_norm, b_norm, obj, kLpBoxBound, sol, tol)) {
    return false;
  }
  const Eigen::Vector3d witness(sol[0], sol[1], sol[2]);
  if (!contains(witness, 10.0 * tol)) {
    return false;
  }
  if (witness_out != nullptr) {
    *witness_out = witness;
  }
  return true;
}

bool HalfspacePolytope3D::intersects(const HalfspacePolytope3D& lhs,
                                     const HalfspacePolytope3D& rhs,
                                     Eigen::Vector3d* witness_out,
                                     double tol) {
  if (!lhs.isValid() || !rhs.isValid()) {
    return false;
  }

  // 快路径：先检查两端内点与中点
  const std::array<Eigen::Vector3d, 3> quick_candidates{
      lhs.interior_seed,
      rhs.interior_seed,
      0.5 * (lhs.interior_seed + rhs.interior_seed),
  };
  for (const auto& pt : quick_candidates) {
    if (lhs.contains(pt, tol) && rhs.contains(pt, tol)) {
      if (witness_out != nullptr) {
        *witness_out = pt;
      }
      return true;
    }
  }

  std::vector<std::array<double, 3>> A_comb;
  std::vector<double> b_comb;
  A_comb.reserve(static_cast<size_t>(lhs.A.rows() + rhs.A.rows()));
  b_comb.reserve(static_cast<size_t>(lhs.A.rows() + rhs.A.rows()));
  if (!appendNormalizedHalfspaces(lhs, A_comb, b_comb) ||
      !appendNormalizedHalfspaces(rhs, A_comb, b_comb)) {
    return false;
  }

  const std::array<double, 3> obj{1.0, 0.37, 0.19};
  std::array<double, 3> sol{0.0, 0.0, 0.0};
  if (!solveLowDimLP(3, A_comb, b_comb, obj, kLpBoxBound, sol, tol)) {
    return false;
  }
  const Eigen::Vector3d witness(sol[0], sol[1], sol[2]);
  if (!lhs.contains(witness, 10.0 * tol) || !rhs.contains(witness, 10.0 * tol)) {
    return false;
  }
  if (witness_out != nullptr) {
    *witness_out = witness;
  }
  return true;
}

}  // namespace sando_core
