# Phase 2 架构骨架：`sando_core/` 2D 道路时空安全走廊

> **阶段定位**：`architect` 阶段轻量设计骨架（承接 Phase 1 `sando_core/`，为 Phase 3 49 t 牵引半挂双刚体扫掠包络预留完整几何接口）。  
> **核心原则**：
> 1. **原版 SANDO 零侵入**：继续保持 `include/`、`src/`、`config/`、根 `CMakeLists.txt` 只读不动；
> 2. **零外部依赖、禁 `-ffast-math`**：全部 2D 几何、Frenet 映射、精确 2D Seidel LP 与整车包络内缩均基于 C++17 + Eigen3；
> 3. **面向整车包络而非单参考点**：同时输出原始可行域走廊 `raw_layers[n][p]` 与基于**航向区间解析支撑函数引理**构造的参考点配置空间走廊 `ego_ref_layers[n][p]`，并由独立 `RoadSafetyValidator2D` 对控制点凸包证书与整车多边形密集采样执行双重一致性检验。

---

## 1. 核心数据形状

| 类型 | 位置 | 语义与不变量 |
|---|---|---|
| `ConvexPolygon2D` | `road_types.hpp` | 逆时针（CCW）有序凸多边形（$\ge 3$ 有限顶点、面积 $>0$）；支持 `fromOrientedBox(center, heading, half_l, half_w)`、精确支撑函数 $h(\mathbf{d})$、SAT 相交检测、点/线段到凸多边形精确最近点 |
| `HalfspacePolytope2D` | `road_types.hpp` | 2D 凸多面体 $A x \le b$（$A \in \mathbb{R}^{m\times 2}$ 单位法向非零、无 NaN）；内置确定性精确 2D Seidel LP（`isNonEmpty`、`intersects`）与精确航向区间 Minkowski 内缩 `erodeByFootprint(footprint_local, heading_min, heading_max)` |
| `VehicleFootprint2D` | `road_types.hpp` | 自车本体局部坐标系下的凸多边形包络（以参考点为原点，支持非对称前后悬；Phase 3 将复用为牵引车 + 挂车双刚体） |
| `ReferenceLine2D` | `road_types.hpp` | 道路参考折线（预计算累计弧长 $s_k$、切向量、左法向量、航向 $\psi_k$、离散曲率 $\kappa_k$ 及每点左右可通行路沿宽度 $w_{\text{left},k}, w_{\text{right},k}$），提供 `cartesianToFrenet`、`frenetToCartesian` 及左右边界折线提取 |
| `RoadTopologyBranch` | `road_types.hpp` | 单个道路通行拓扑候选（如保持车道、左/右并线、路口转弯），包含空间路径路点 `waypoints` 及每段允许的航向区间 `[heading_min_rad, heading_max_rad]` |
| `DynamicRoadObstacle2D` | `road_types.hpp` | 2D 有向动态障碍物（中心、航向、半长/半宽、航向对齐的纵/横向速度上界 `v_lon_max_mps`/`v_lat_max_mps` 与 2D 分项不确定性预算），彻底取代标量 UAV 膨胀 |
| `RoadReachabilitySet2D` | `road_types.hpp` | 第 $n$ 时间层的 2D 有向凸多边形障碍物可达集（`r == 0` 仍保留障碍物本体） |
| `TimeLayeredRoadCorridor2D` | `road_types.hpp` | 2D 时空安全走廊：同时持有 `raw_layers[n][p]`（整车可行域）与 `ego_ref_layers[n][p]`（配置空间参考点可行域），支持 `kStaticOnly` / `kWorstCaseStatic` / `kTimeLayeredDynamic` |
| `CubicSegment2D` / `PiecewiseCubicTrajectory2D` | `road_types.hpp` | 2D 分段三次轨迹，复用 `BasisMatrices` 提供显式 Bézier / MINVO 控制点，并支持给定或切向诱导航向求值 |

---

## 2. 关键数学不变量（航向区间精确 Minkowski 内缩引理）

设自车局部包络顶点为 $\{v_k\}_{k=1}^K$（极坐标 $\|v_k\|_2 = \rho_k, \arg(v_k) = \phi_k$），单位法向量 $a_i = (\cos\theta_i, \sin\theta_i)^T$，车辆航向在闭区间 $\psi \in [\psi_{\min}, \psi_{\max}]$（中心 $\psi_0 = \frac{\psi_{\min}+\psi_{\max}}{2}$，半宽 $\delta = \frac{\psi_{\max}-\psi_{\min}}{2} \in [0, \pi]$）内变化。则：
$$\sup_{\psi \in [\psi_{\min}, \psi_{\max}]} \max_{k} \; a_i^T R(\psi) v_k = \max_{k} \left( \rho_k \sup_{\alpha \in [\alpha_{k,0}-\delta, \alpha_{k,0}+\delta]} \cos\alpha \right)$$
其中 $\alpha_{k,0} = \operatorname{wrap}_{[-\pi,\pi]}(\psi_0 + \phi_k - \theta_i)$：若 $|\alpha_{k,0}| \le \delta$ 则取 $\rho_k$，否则取 $\rho_k \max(\cos(\alpha_{k,0}-\delta), \cos(\alpha_{k,0}+\delta))$。

**安全定理**：将 `raw_layers[n][p]` 中每条单位法向半空间 $a_i^T x \le b_i$ 内缩为 $a_i^T x \le b_i - \sup_{\psi \in [\psi_{\min,p},\psi_{\max,p}]} h_{F(\psi)}(a_i)$ 后，只要参考点 $p(t)$ 位于 `ego_ref_layers[n][p]` 内且 $\psi(t) \in [\psi_{\min,p}, \psi_{\max,p}]$，则整车有向多边形 $p(t) \oplus R(\psi(t)) F$ **必 100% 包含于 `raw_layers[n][p]` 内且与所有路沿和障碍物多边形零穿越**。

---

## 3. 文件落点（增量扩展 `sando_core/`）

```text
sando_core/
├── CMakeLists.txt                           # 新增 road_corridor_2d.cpp, road_validator_2d.cpp
├── include/sando_core/
│   ├── road_types.hpp                       # 2D 凸多边形、2D 半空间多面体、参考线、拓扑分支、2D 障碍与走廊、2D 轨迹
│   ├── road_corridor_2d.hpp                 # RoadReachabilityEngine2D, RoadCorridorBuilder2D
│   └── road_validator_2d.hpp                # RoadSafetyValidator2D (双层校验：控制点证书 + 整车多边形密集采样)
├── src/
│   ├── road_corridor_2d.cpp
│   └── road_validator_2d.cpp
└── tests/
    ├── CMakeLists.txt                       # 注册 test_road_geometry_2d, test_road_corridor_2d, test_road_validator_2d
    ├── test_road_geometry_2d.cpp            # 2D Seidel LP、SAT、Frenet/Cartesian、航向区间精确内缩定理
    ├── test_road_corridor_2d.cpp            # 弯道、十字路口转弯、窄路（车宽拦截）、并线多拓扑、动态 OBB 分层收缩
    └── test_road_validator_2d.cpp           # 控制点证书与独立整车采样一致性、静态路沿/障碍穿越拦截、动力学与 C^2
```
