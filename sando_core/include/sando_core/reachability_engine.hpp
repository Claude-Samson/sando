#pragma once

#include <vector>

#include "sando_core/types.hpp"

namespace sando_core {

// 确定性动态障碍物可达集计算引擎（无可变共享状态，线程安全）
class ReachabilityEngine {
 public:
  // 按统一时间网格 TimeLayerGrid 计算每个时间层的最坏情况保守外包络 ReachabilitySet。
  // 核心不变量：
  // 1. 若输入含 NaN/Inf、负尺寸、非法时间网格或负 max_stale_sec，返回 kInvalidInput/kInvalidConfig；
  // 2. 若任意障碍物 (grid.t_ref_sec - obs.stamp_sec) > max_stale_sec 或 stamp_sec > grid.t_ref_sec + future_tol_sec，
  //    返回 kStalePrediction；
  // 3. 即使速度上界与位置误差均为 0，仍保留 obstacle.half_extents_m + ego.half_extents_m 本体（修复原版 r==0 漏洞）；
  // 4. 自车尺寸 ego.half_extents_m 仅叠加一次（杜绝原版双重膨胀）；
  // 5. 前瞻外推时长显式计入 (layer_end_sec - obs.stamp_sec) + uncertainty.totalDelaySec()，覆盖 A_time 偏移与通信/感知延迟。
  StatusCode computeLayerReachability(const std::vector<DynamicObstacle>& obstacles,
                                      const EgoEnvelope3D& ego,
                                      const TimeLayerGrid& grid,
                                      double max_stale_sec,
                                      std::vector<ReachabilitySet>& out_sets) const;

  // 将多个时间层合并为单个总时域最坏情况可达集（对应 CorridorMode::kWorstCaseStatic）
  StatusCode computeWorstCaseReachability(const std::vector<DynamicObstacle>& obstacles,
                                          const EgoEnvelope3D& ego,
                                          const TimeLayerGrid& grid,
                                          double max_stale_sec,
                                          ReachabilitySet& out_set) const;
};

}  // namespace sando_core
