#pragma once

#include <atomic>
#include <string>
#include <vector>

#include "sando_core/contingency_types.hpp"

namespace sando_core {

// 零 ROS / 零 Gurobi 依赖的 49 t 牵引半挂轨迹优化后端纯虚接口。
// 用于解耦接入 Dynamic MINCO、OT-MPC 或内置运动学参考后端。
// 线程安全契约：同一实例不允许并发调用 plan()；requestAbort()/resetAbort() 必须线程安全。
class ITruckTrajectoryBackend {
 public:
  virtual ~ITruckTrajectoryBackend() = default;

  virtual std::string name() const = 0;
  virtual StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) = 0;
  virtual void requestAbort() = 0;
  virtual void resetAbort() = 0;
  virtual bool isAbortRequested() const = 0;
};

struct KinematicBackendConfig {
  double lookahead_base_m{8.0};         // [m] 牵引车路径跟踪基础前视距离
  double lookahead_time_sec{0.8};       // [s] 车速相关前视时间常数
  double min_lookahead_m{5.0};          // [m] 最小前视距离
  double max_lookahead_m{28.0};         // [m] 最大前视距离
  double dynamic_safety_factor{0.92};   // [-] 相对物理极限的内收安全系数，留出数值与连续扫掠裕度
  double mrm_decel_mps2{3.0};           // [m/s^2] MRM 默认受控减速度幅值

  bool isValid() const {
    return isFiniteScalar(lookahead_base_m) && lookahead_base_m > 0.0 &&
           isFiniteScalar(lookahead_time_sec) && lookahead_time_sec >= 0.0 &&
           isFiniteScalar(min_lookahead_m) && min_lookahead_m > 0.0 &&
           isFiniteScalar(max_lookahead_m) && max_lookahead_m >= min_lookahead_m &&
           isFiniteScalar(dynamic_safety_factor) && dynamic_safety_factor > 0.1 &&
           dynamic_safety_factor <= 1.0 && isFiniteScalar(mrm_decel_mps2) && mrm_decel_mps2 > 0.0;
  }
};

// 确定性纯 C++ 49 t 牵引半挂运动学参考后端（支持全离散策略与 MRM 受控停车）。
// 所有输出轨迹均由 TruckKinematicModel::rollout 生成，严格满足单节铰接半挂运动学、
// 气压制动滞后、jerk/转向角加速度约束与 Kamm 轮胎附着椭圆。
class KinematicTruckReferenceBackend final : public ITruckTrajectoryBackend {
 public:
  explicit KinematicTruckReferenceBackend(KinematicBackendConfig cfg = KinematicBackendConfig{});

  std::string name() const override { return "kinematic_truck_reference"; }
  StatusCode plan(const TruckPlanRequest& request, TruckPlanResult& out_result) override;
  void requestAbort() override { abort_requested_.store(true, std::memory_order_release); }
  void resetAbort() override { abort_requested_.store(false, std::memory_order_release); }
  bool isAbortRequested() const override { return abort_requested_.load(std::memory_order_acquire); }

  // 独立确定性 MRM 受控停车轨迹生成器（不依赖外部优化后端，供规划器兜底或运行时安全门禁直接调用）
  static StatusCode generateMrmStopTrajectory(const TruckState2D& initial_state,
                                              const TruckControl2D& initial_control,
                                              const TruckParameters& params,
                                              const TruckDynamicLimits& limits,
                                              const ReferenceLine2D& ref_line,
                                              const RoadTopologyBranch* primary_branch,
                                              const TimeLayerGrid& time_grid,
                                              double dt_sec,
                                              double mrm_decel_mps2,
                                              bool respect_brake_lag,
                                              TruckTrajectory2D& out_traj,
                                              const KinematicBackendConfig& cfg = KinematicBackendConfig{});

 private:
  KinematicBackendConfig cfg_;
  std::atomic<bool> abort_requested_{false};
};

// 面向 49 t 牵引半挂卡车的有限 Contingency 安全规划器（无状态、可复现）。
// 职责：
// 1. 按拓扑分支构建多模态鲁棒并集硬安全走廊（及可选模式条件软风险障碍集）；
// 2. 枚举有限离散策略候选并调用注入的 ITruckTrajectoryBackend；
// 3. 对每个候选强制执行 TruckSafetyValidator 独立全量安全校验（禁止软权重绕过）；
// 4. 在硬安全候选内按软效率/舒适/模式风险代价择优；
// 5. 无安全候选或感知状态过期时确定性触发 MRM 受控停车，绝不沿用失效旧轨迹。
class ContingencyPlanner {
 public:
  // 基于拓扑分支集合与巡航速度生成标准有限 Contingency 候选集
  static std::vector<ContingencyCandidateSpec> buildDefaultCandidates(
      const std::vector<RoadTopologyBranch>& branches,
      double cruise_speed_mps,
      const TruckDynamicLimits& limits,
      int primary_branch_index = 0);

  // 执行单周期有限 Contingency 规划与独立安全门禁裁决
  ContingencyPlanResult plan(const ContingencyPlanRequest& request,
                             ITruckTrajectoryBackend& backend,
                             const ContingencyPlannerConfig& cfg) const;
};

}  // namespace sando_core
