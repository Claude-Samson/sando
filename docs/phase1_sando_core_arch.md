# Phase 1 架构骨架：`sando_core/` 纯 C++ 安全走廊与可达集核心库

> **阶段定位**：`architect` 阶段轻量设计骨架（仅定义核心数据形状、状态机、模块边界与文件落点；**不包含业务实现代码**，待 PM 审批 Phase 0 后进入 Wave 2 编码）。  
> **设计原则**（已由 PM 拍板确认）：
> 1. **零侵入原版**：原版 `include/`、`src/`、`config/`、`CMakeLists.txt` 保持只读不动；
> 2. **独立子目录构建**：新增 `sando_core/`（自带独立 `CMakeLists.txt` + CTest/自研轻量测试或 GTest），仅依赖 **C++17 + Eigen3**，**零 ROS 2 / 零 Gurobi / 零 PCL 依赖**；
> 3. **先几何与校验、后求解器**：Phase 1 聚焦确定性几何引擎（`ReachabilitySet`、`TimeLayeredCorridor`、多面体与多项式/控制点安全校验器、抽象 `ITrajectorySolver` 接口），不引入重型求解器依赖，且**禁止 `-ffast-math`**。

---

## 1. 核心数据形状与错误状态机

### 1.1 显式状态码与边界不变量（消除静默失败与 UB）

```cpp
namespace sando_core {

enum class StatusCode : int {
  kOk = 0,
  kInvalidInput = 1,          // NaN / Inf / 负尺寸 / 空点集 / 非单调时间轴
  kInvalidConfig = 2,         // 非法参数（如 num_segments == 0 或 dt <= 0）
  kEmptyCorridor = 3,         // 至少一个时间层无任何非空可行多面体
  kDisconnectedCorridor = 4,  // 相邻时间层走廊不存在非空交集
  kTrajectoryViolation = 5,   // 轨迹违反走廊半空间或动力学边界
  kStalePrediction = 6,       // 障碍物输入超过最大容忍过期时间
  kSolverTimeout = 7,
  kSolverInfeasible = 8,
  kNotImplemented = 9,
};

struct ValidationReport {
  StatusCode status{StatusCode::kOk};
  double max_corridor_violation{0.0};   // <= 0 表示满足 Ax <= b
  double max_velocity_violation{0.0};   // <= 0 表示满足速度界
  double max_accel_violation{0.0};      // <= 0 表示满足加速度界
  double max_jerk_violation{0.0};       // <= 0 表示满足加加速度界
  int worst_segment_index{-1};
  double worst_time_sec{0.0};
  std::string diagnostic;
};

}  // namespace sando_core
```

### 1.2 统一时间轴与不确定性预算（根治 Phase 0 发现的 P0-3 / P0-4 / P0-5 / P1-2）

```cpp
namespace sando_core {

// 唯一时间真值源：走廊生成、可达集外推与轨迹求解器共享同一时间网格
struct TimeLayerGrid {
  double t_ref_sec{0.0};               // 规划参考时刻 t_now
  double t_start_sec{0.0};             // 轨迹实际起点时刻 A_time (>= t_ref_sec)
  std::vector<double> layer_end_sec;   // 严格递增，size == N，layer_end_sec[n] > t_start_sec
  // 第 n 层相对参考时刻的外推上界：horizon_n = (layer_end_sec[n] - t_ref_sec) + delay_sec
};

// 显式分项不确定性预算（禁止默认全 0 静默跳过或混入未校准协方差）
struct UncertaintyBudget {
  Eigen::Vector3d localization_error_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d tracking_error_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d prediction_error_m{Eigen::Vector3d::Zero()};
  double communication_delay_sec{0.0};
  double perception_delay_sec{0.0};
  // 校验约束：所有分量有限且 >= 0
};

// 各向异性速度上界（兼容论文 per-axis 假设，并为 Phase 2/3 纵横向速度界留口）
struct VelocityBound3D {
  Eigen::Vector3d max_abs_vel_mps{Eigen::Vector3d::Zero()};  // per-axis |v_i| <= max_abs_vel_mps[i]
  bool use_l2_ball{false};  // false: L_inf 盒（与 per-axis 严格一致）；true: L_2 球（统一范数）
};

struct DynamicObstacle {
  int id{0};
  double stamp_sec{0.0};
  Eigen::Vector3d position_m{Eigen::Vector3d::Zero()};
  Eigen::Vector3d half_extents_m{Eigen::Vector3d::Zero()};  // 仅障碍物自身半尺寸，绝不混入自车尺寸
  VelocityBound3D vel_bound{};
  UncertaintyBudget uncertainty{};
};

struct EgoEnvelope3D {
  Eigen::Vector3d half_extents_m{Eigen::Vector3d::Zero()};  // 自车半尺寸（Phase 3 扩展为双刚体姿态包络）
};

// 保守连续外包络：给定时间层 n 的最坏情况障碍物 AABB（保证 r == 0 仍保留障碍物本体！）
struct InflatedObstacleBox {
  int obstacle_id{0};
  Eigen::Vector3d min_corner_m;
  Eigen::Vector3d max_corner_m;
};

struct ReachabilitySet {
  int layer_index{0};
  double t_start_sec{0.0};
  double t_end_sec{0.0};
  std::vector<InflatedObstacleBox> obstacle_boxes;
  // 后续 Phase 2/4 可扩展为多边形/模式并集，保持按时间层索引不变
};

}  // namespace sando_core
```

### 1.3 半空间多面体与时间分层安全走廊（STSFC）

```cpp
namespace sando_core {

// 凸多面体：A * x <= b（每行法向量归一化或记录缩放，严禁含 NaN/Inf）
struct HalfspacePolytope3D {
  Eigen::Matrix<double, Eigen::Dynamic, 3> A;
  Eigen::VectorXd b;
  Eigen::Vector3d interior_seed{Eigen::Vector3d::Zero()};  // 构造时的内点参考

  bool isValid() const;                  // 非空、行数匹配、全部有限
  double maxViolation(const Eigen::Vector3d& p) const;  // max_i (A_i p - b_i)
  bool contains(const Eigen::Vector3d& p, double tol = 1e-9) const;
};

enum class CorridorMode : int {
  kStaticOnly = 0,          // 仅静态障碍（绝不偷偷膨胀动态障碍）
  kWorstCaseStatic = 1,     // 按总时域最坏可达集构造 1 组空间走廊 [P]
  kTimeLayeredDynamic = 2,  // 按时间层构造二维走廊 C[n][p]，n in [0,N), p in [0,P)
};

struct TimeLayeredCorridor {
  CorridorMode mode{CorridorMode::kTimeLayeredDynamic};
  TimeLayerGrid time_grid;
  // layers[n][p]：当 mode != kTimeLayeredDynamic 时 layers.size() == 1
  std::vector<std::vector<HalfspacePolytope3D>> layers;

  int numTimeLayers() const;
  int numSpatialSegments(int layer_idx) const;
  const HalfspacePolytope3D& at(int seg_idx, int poly_idx) const;
};

}  // namespace sando_core
```

### 1.4 轨迹表示与控制点基（根治 P0-1 MINVO vs Bézier 混淆）

```cpp
namespace sando_core {

enum class ControlPointBasis : int {
  kBezier = 0,
  kMinvo = 1,
};

// 单段三次多项式 p(tau) = a*tau^3 + b*tau^2 + c*tau + d, tau in [0, dt]
struct CubicSegment3D {
  double dt{0.0};
  Eigen::Vector3d a{Eigen::Vector3d::Zero()};
  Eigen::Vector3d b{Eigen::Vector3d::Zero()};
  Eigen::Vector3d c{Eigen::Vector3d::Zero()};
  Eigen::Vector3d d{Eigen::Vector3d::Zero()};

  Eigen::Vector3d pos(double tau) const;
  Eigen::Vector3d vel(double tau) const;
  Eigen::Vector3d acc(double tau) const;
  Eigen::Vector3d jerk() const;
  // 显式返回 4 个位置控制点（3x4）、3 个速度控制点（3x3）、2 个加速度控制点（3x2）
  Eigen::Matrix<double, 3, 4> positionControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 3, 3> velocityControlPoints(ControlPointBasis basis) const;
  Eigen::Matrix<double, 3, 2> accelControlPoints(ControlPointBasis basis) const;
};

struct PiecewiseCubicTrajectory3D {
  double t_start_sec{0.0};
  std::vector<CubicSegment3D> segments;
  std::vector<int> assigned_polytope_indices;  // 可选：每段分配的走廊索引 p_n
};

}  // namespace sando_core
```

---

## 2. 模块边界与公共 API 签名

| 模块 | 职责（纯逻辑，零 ROS / 零 Gurobi） | 核心公共签名 |
|---|---|---|
| **`ReachabilityEngine`** | 由 `DynamicObstacle` + `EgoEnvelope3D` + `TimeLayerGrid` 生成每时间层的保守可达包络 `ReachabilitySet`（强制校验过期时间戳、有限性、`r == 0` 保留本体、单一明确范数、避免自车双重膨胀） | `StatusCode computeLayerReachability(const std::vector<DynamicObstacle>& obstacles, const EgoEnvelope3D& ego, const TimeLayerGrid& grid, double max_stale_sec, std::vector<ReachabilitySet>& out_sets) const;` |
| **`CorridorBuilder`** | 基于参考路径分段 + 静态障碍盒/点集 + `ReachabilitySet` + 地图边界生成确定性 `TimeLayeredCorridor`（Phase 1 内置轻量确定性多面体构造器：边界/分离超平面裁剪；后续可外挂 `DecompUtil` 适配器） | `StatusCode buildCorridor(const std::vector<Eigen::Vector3d>& path_waypoints, const std::vector<InflatedObstacleBox>& static_obstacles, const std::vector<ReachabilitySet>& dynamic_sets, const CorridorBuildConfig& cfg, TimeLayeredCorridor& out_corridor) const;` |
| **`SafetyValidator`** | 独立校验：1) 走廊本身合法性（非空、内点有效、相邻层交集检查）；2) 轨迹段控制点（Bézier/MINVO 凸包证书）+ 密集采样双重走廊包含校验；3) 动力学界（`Linf`/`L1`/`L2`）与段间 $C^2$ 连续性校验；4) 障碍物可达盒零侵入校验 | `ValidationReport validateCorridor(const TimeLayeredCorridor& corridor) const;`<br>`ValidationReport validateTrajectory(const PiecewiseCubicTrajectory3D& traj, const TimeLayeredCorridor& corridor, const std::vector<ReachabilitySet>& reach_sets, const DynamicLimits3D& limits, ControlPointBasis basis, double sample_dt) const;` |
| **`ITrajectorySolver`** | 纯虚求解器接口（无任何 `GRB*` 类型），供未来挂接 Gurobi reference backend、Dynamic MINCO 或 OT-MPC | `virtual StatusCode initialize(const SolverConfig& cfg) = 0;`<br>`virtual StatusCode solve(const SolveRequest& req, SolveResult& out) = 0;`<br>`virtual void requestAbort() = 0;`<br>`virtual void resetAbort() = 0;` |
| **`PlanningSnapshot`** | 确定性可审计记录：序列化输入时间戳、参数版本、走廊摘要、校验状态与失败码（纯 JSON/struct，零 ROS 依赖） | `std::string toDiagnosticJson(const PlanningSnapshot& snap);` |

---

## 3. 文件落点与构建/测试布局（Wave 2 预览）

### 3.1 新增目录与文件（原版仓库零改动）

```text
sando_core/
├── CMakeLists.txt                       # 独立 CMake (C++17, Eigen3, CTest, 显式禁用 -ffast-math)
├── include/sando_core/
│   ├── types.hpp                        # StatusCode, TimeLayerGrid, UncertaintyBudget, DynamicObstacle, EgoEnvelope3D
│   ├── polytope.hpp                     # HalfspacePolytope3D, TimeLayeredCorridor
│   ├── trajectory.hpp                   # CubicSegment3D, PiecewiseCubicTrajectory3D, BasisMatrices (Bezier/MINVO)
│   ├── reachability_engine.hpp          # ReachabilityEngine
│   ├── corridor_builder.hpp             # CorridorBuilder (确定性分离超平面凸走廊构造)
│   ├── safety_validator.hpp             # SafetyValidator (走廊合法性 + 轨迹凸包/采样/动力学/可达盒校验)
│   ├── solver_interface.hpp             # SolverConfig, SolveRequest, SolveResult, ITrajectorySolver
│   └── snapshot.hpp                     # PlanningSnapshot 诊断记录
├── src/
│   ├── polytope.cpp
│   ├── trajectory.cpp
│   ├── reachability_engine.cpp
│   ├── corridor_builder.cpp
│   ├── safety_validator.cpp
│   └── snapshot.cpp
└── tests/
    ├── test_reachability.cpp            # 含 r==0 保留本体、per-axis 速度、通信延迟、过期/NaN 拦截
    ├── test_corridor.cpp                # 含确定性一致性、空多面体/不可行场景、时间层单调性
    ├── test_trajectory_basis.cpp        # Bézier vs MINVO 矩阵恒等校验、凸包包含与 C^2 连续性
    ├── test_safety_validator.cpp        # 控制点证书 vs 密集采样一致、Linf/L1/L2 越界拦截、可达盒侵入检测
    └── test_solver_interface.cpp        # MockSolver 端到端契约与 Abort 线程安全验证
```

### 3.2 明确不修改/不删除清单（Phase 1）
- 原版 `include/`、`src/`、`config/`、`CMakeLists.txt`、`launch/`、`benchmarking/`：**严格只读不改**，确保原版 ROS 2/Gurobi 基线零回退。
- 编译选项红线：`sando_core/CMakeLists.txt` 使用 `-Wall -Wextra -Wpedantic -O2`（或 `-O3`），**严禁 `-ffast-math`**，确保 `std::isfinite` / NaN 边界防御测试在 Release 下真实生效。

---

## 4. 状态与并发安全边界

- `ReachabilityEngine`、`CorridorBuilder`、`SafetyValidator` 均为**无可变共享状态的纯计算类（`const` 方法线程安全）**，天然支持多候选拓扑 / 多 `factor` 并发调用而无需加锁。
- `ITrajectorySolver` 仅 `requestAbort()` / `resetAbort()` 允许跨线程调用，内部必须以 `std::atomic<bool>` 实现；同一实例不允许并发调用 `solve()`（多 `factor` 并发须一线程一实例）。

---

## 5. Wave 2（Phase 1 编码）建议验收命令预览

待 PM 批准进入 Phase 1 后，将在 Ubuntu 宿主机原生环境（`g++ 13.3 + cmake 3.28 + Eigen 3.4`）以零 ROS / 零 Gurobi 依赖一键构建与验证：
```bash
cmake -S sando_core -B build_sando_core -DCMAKE_BUILD_TYPE=Release
cmake --build build_sando_core -j$(nproc)
ctest --test-dir build_sando_core --output-on-failure
```
