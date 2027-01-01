# Phase 4 架构骨架：`sando_core/` 多模态预测接入与 Reachability Corridor

> **阶段定位**：`architect` 阶段轻量设计骨架（把神经网络多模态预测转化为可验证的时空占据约束与安全走廊，而非直接用预测均值或未校准概率替代安全层；为 Phase 5 Contingency 决策提供 `kModeWise` 与 `kRobustUnion` 双模式走廊）。  
> **核心原则**：
> 1. **原版 SANDO 零侵入**，`sando_core/` 保持零 ROS 2 / 零 Gurobi / 零 `-ffast-math`；
> 2. **时间轴严格对齐**：所有预测点时间戳与 `TimeLayerGrid` 统一到同一时钟参考，显式计入通信延迟与感知/预测流水线延迟；
> 3. **协方差准入红线**：未校准协方差（`covariance_calibrated == false`）绝不直接进入硬安全边界；仅经校准且半正定（PSD）的协方差可按卡方缩放系数转换为确定性半轴，否则回退显式误差界或动力学可达集；
> 4. **预测失效自动退化兜底**：模式缺失、过期、低置信度、遮挡/丢轨、预测时域不足或未校准无误差界时，按障碍物/时间层自动退化为物理有界的动力学保守可达集，并记录可审计的 `FallbackReason`。

---

## 1. 核心输入契约与分项误差预算

### 1.1 `ActorPredictionSet` 输入契约（`prediction_types.hpp`）

| 结构 | 关键字段 | 约束与语义 |
|---|---|---|
| `ActorClass` | `kVehicle`, `kTruck`, `kCyclist`, `kPedestrian`, `kUnknown` | 用于确定退化动力学上界与是否允许双向/全向运动 |
| `PredictionErrorBudget2D` | `localization_error_m`, `prediction_floor_error_m`, `ego_tracking_error_m`, `communication_delay_sec`, `perception_delay_sec` | 四类误差显式分离建模，所有分量有限且 $\ge 0$ |
| `PredictedWaypoint2D` | `t_sec`, `pos`, `heading_rad`, `cov_2x2`, `explicit_error_lon_m`, `explicit_error_lat_m` | 单时刻预测位姿 + 可选 2×2 位置协方差 + 显式确定性误差界 |
| `PredictedMode2D` | `mode_id`, `label`, `probability`, `covariance_calibrated`, `chi2_scale_sigma`, `waypoints` | 单个行为模式；`waypoints` 必须时间戳严格递增 |
| `ActorPrediction2D` | `track_id`, `actor_class`, `state_stamp_sec`, `prediction_stamp_sec`, `center_m`, `heading_rad`, `vel_mps`, `half_length_m`, `half_width_m`, `confidence`, `track_age_sec`, `is_occluded`, `is_track_lost`, `fallback_v_lon_max_mps`, `fallback_v_lat_max_mps`, `fallback_a_lon_max_mps2`, `fallback_a_lat_max_mps2`, `modes`, `error_budget` | 单个交通参与者的完整状态、多模态预测与退化动力学上界 |
| `ActorPredictionSet` | `t_ref_sec`, `actors` | 规划周期统一多智能体预测输入包 |

### 1.2 自动退化判定状态机（`FallbackReason`）

```cpp
enum class FallbackReason : int {
  kNone = 0,                   // 预测有效，使用校准后的模式 Occupancy Tube
  kMissingModes = 1,           // 无可用模式或无超过硬安全下限的可信模式
  kStalePrediction = 2,        // 预测时间戳过期或超前于 t_ref
  kLowConfidence = 3,          // actor.confidence < min_prediction_confidence
  kOccludedOrTrackLost = 4,    // is_occluded || is_track_lost || track_age < min_track_age
  kInsufficientHorizon = 5,    // 该时间层超出预测有效覆盖时域（支持早层预测 + 晚层自动退化）
  kUncalibratedCovariance = 6, // 未校准协方差且未提供显式确定性误差界
};
```

---

## 2. 数学转换与双走廊模式

1. **校准协方差 → 确定性误差半轴**：
   - 对 2×2 对称矩阵 $\Sigma$ 检验对称性（$|\Sigma_{01}-\Sigma_{10}| \le 10^{-9}$）与半正定性（$\operatorname{tr}(\Sigma)\ge 0, \det(\Sigma)\ge -10^{-12}$）；
   - 取最大特征值 $\lambda_{\max} = \frac{\operatorname{tr}(\Sigma) + \sqrt{\max(0, (\Sigma_{00}-\Sigma_{11})^2 + 4\Sigma_{01}^2)}}{2}$，确定性协方差半径 $r_{\text{cov}} = \operatorname{clip}(k_\sigma \sqrt{\lambda_{\max}}, 0, r_{\max})$；
   - 总误差半轴：$e_{\text{lon}} = \text{loc} + \text{track} + \max(\text{floor}, e_{\text{explicit,lon}}, r_{\text{cov}})$（横向同理），并在时间窗两端按 $\Delta t_{\text{delay}} = t_{\text{comm}} + t_{\text{perc}}$ 扩展采样区间。
2. **模式 Occupancy Tube（连续时间层覆盖）**：
   - 对时间层 $[t_{\text{start},n}, t_{\text{end},n}]$，在 $[t_{\text{start},n} - \Delta t_{\text{delay}},\, t_{\text{end},n} + \Delta t_{\text{delay}}]$ 内精确插值起点、终点及所有落入区间内的轨迹点，对每点构造膨胀后的有向矩形，取全部顶点的精确 2D 凸包作为 $\mathcal{T}_{k,m,n}$。
3. **退化动力学可达集（物理有界非对称纵向包络）**：
   - 将当前速度投影到障碍物自身航向系 $(v_{0,\text{lon}}, v_{0,\text{lat}})$，在 $[t_{\text{start},n}, t_{\text{end},n}]$ 结合速度饱和与加速度极限闭式计算纵向位移区间 $[d_{\text{lon,min}}, d_{\text{lon,max}}]$ 与横向区间 $[d_{\text{lat,min}}, d_{\text{lat,max}}]$（车辆/卡车默认禁止高速倒车 $v_{\text{lon,min}} = 0$；行人/未知/遮挡或丢轨采用全向对称包络），构造单层有向保守矩形。
4. **双走廊构造模式（`PredictionCorridorMode`）**：
   - `kRobustUnion`：所有障碍物的全部可信模式（$p_m \ge p_{\min,\text{hard}}$，默认 `0.01`）Occupancy Tube 与退化可达集取并集，构造单条对全部可信模式同时安全的硬安全时空走廊；
   - `kModeWise`：围绕指定交互主体（或按模式索引）为每个可信模式分别构造条件时空走廊 `ModeConditionedCorridor2D`（其余障碍物保持鲁棒并集），输出原始模式概率仅供软决策层排序，硬安全层零妥协。

---

## 3. 文件落点

```text
sando_core/
├── CMakeLists.txt                           # 新增 prediction_reachability.cpp
├── include/sando_core/
│   ├── prediction_types.hpp                 # ActorPredictionSet, PredictedMode2D, PredictionErrorBudget2D, FallbackReason, ModeConditionedCorridor2D
│   └── prediction_reachability.hpp          # PredictionReachabilityEngine, PredictionCorridorBuilder
├── src/
│   └── prediction_reachability.cpp
└── tests/
    ├── CMakeLists.txt                       # 自动注册 test_prediction_reachability, test_prediction_corridor
    ├── test_prediction_reachability.cpp     # 时间对齐、协方差校准门禁、6 类自动退化兜底、非对称动力学可达集、多模式并集
    └── test_prediction_corridor.cpp         # kRobustUnion vs kModeWise 双模式对比、49 t 牵引半挂结合多模态预测切入/直行走廊安全校验闭环
```
