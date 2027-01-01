# Phase 3 架构骨架：`sando_core/` 49 t 牵引半挂整车包络与动力学

> **阶段定位**：`architect` 阶段轻量设计骨架（直接复用 Phase 2 `ConvexPolygon2D`、`ReferenceLine2D`、`TimeLayeredRoadCorridor2D` 与 `RoadReachabilitySet2D`，为 Phase 5 Dynamic MINCO / OT-MPC 后端提供独立双刚体安全校验与扫掠包络能力）。  
> **核心原则**：
> 1. 原版 SANDO 文件零侵入，`sando_core/` 保持零 ROS 2 / 零 Gurobi / 零 `-ffast-math`；
> 2. 严禁假设三次位置多项式在牵引半挂上微分平坦，显式建模单节铰接非完整运动学、牵引销偏移 $x_{\text{hitch}}$ 与 49 t 重卡不对称制动/侧倾/轮胎附着约束；
> 3. 所有道路边界、静态/动态障碍与时空走廊约束均对 **牵引车 + 半挂车双刚体扫掠包络** 成立，而非仅对牵引车参考点成立。

---

## 1. 坐标系、几何尺寸与符号约定

- **牵引车参考点** $(x, y)$：牵引车后轴（双联后桥）中点，航向 $\psi$（CCW 为正），前轮转角 $\delta$（左转为正）。
- **牵引销（第五轮）偏移** $x_{\text{hitch}}$：在牵引车后轴局部坐标系下的有符号纵向坐标（$+x$ 向前，$-x$ 向后）：
  $$\mathbf{p}_{\text{hitch}} = \mathbf{p}_{\text{tractor}} + x_{\text{hitch}}\begin{bmatrix}\cos\psi \\ \sin\psi\end{bmatrix}$$
- **半挂车后轴位置**（挂车航向 $\psi_t$，牵引销至挂车后轴距 $L_2 > 0$）：
  $$\mathbf{p}_{\text{trailer}} = \mathbf{p}_{\text{hitch}} - L_2\begin{bmatrix}\cos\psi_t \\ \sin\psi_t\end{bmatrix}$$
- **铰接角（折头角）**：$\beta = \operatorname{wrap}_{[-\pi,\pi]}(\psi - \psi_t)$（左转稳态时 $\psi > \psi_t \implies \beta > 0$）。

### 49 t 默认参数配置（`TruckParameters::default49tSemiTrailer()`）

| 参数 | 符号 | 默认值 | 单位 | 说明 |
|---|---|---:|---|---|
| 满载总质量 | $m$ | `49000.0` | kg | 49 t 满载列车总重（GCW） |
| 牵引车轴距 | $L_1$ | `4.2` | m | 后轴中点至前转向轴 |
| 牵引车前/后悬（相对后轴） | $L_{1f} / L_{1r}$ | `5.8 / 1.7` | m | 牵引车总长 `7.5 m` |
| 牵引车半宽 | $W_1/2$ | `1.275` | m | 车宽 `2.55 m` |
| 牵引销纵向偏移 | $x_{\text{hitch}}$ | `-0.3` | m | 位于后轴中点后方 `0.3 m`（支持任意正/零/负值） |
| 挂车轴距（牵引销至挂车后轴） | $L_2$ | `9.0` | m | 决定挂车内轮差（off-tracking） |
| 挂车牵引销前悬 / 后轴后悬 | $L_{2,\text{fk}} / L_{2r}$ | `1.5 / 2.5` | m | 挂车总长 `13.0 m`（直线含搭接实长 `17.8 m`，车体之和 `20.5 m`） |
| 挂车半宽 | $W_2/2$ | `1.275` | m | 挂车宽 `2.55 m` |
| 目标最高车速 | $v_{\max}$ | `22.22` | m/s | 80 km/h（运行域 60–80 km/h） |
| 最大纵向加速 / 制动减速度 | $a_{\text{acc}} / a_{\text{brk}}$ | `1.2 / 4.0` | m/s² | 49 t 不对称动力/制动能力 |
| 气压制动响应滞后 | $t_{\text{lag}}$ | `0.4` | s | 计入最小制动距离 $d_{\text{stop}} = v t_{\text{lag}} + \frac{v^2}{2 a_{\text{brk}}}$ |
| 最大纵向 Jerk | $j_{\max}$ | `2.5` | m/s³ | 平顺与防货载冲击 |
| 最大前轮转角 / 转向速率 / 转向角加速度 | $\delta_{\max} / \omega_{\delta,\max} / \alpha_{\delta,\max}$ | `0.60 / 0.45 / 1.5` | rad, rad/s, rad/s² | 约 ±34.4° |
| 最大横向加速度（防侧翻） | $a_{y,\max}$ | `2.5` | m/s² | 80 km/h 时最小转弯半径约 `197.5 m` |
| 轮胎纵横附着合成极限 | $a_{\text{comb},\max}$ | `4.2` | m/s² | Kamm 附着椭圆与合成上限 |
| 最大铰接角 / 铰接角速率 | $\beta_{\max} / \dot\beta_{\max}$ | `1.15 / 0.60` | rad, rad/s | 防折头（jackknife，约 ±66°） |

---

## 2. 精确非完整运动学方程与稳态解析真值

状态 $\mathbf{x} = [x, y, \psi, v, \delta, \psi_t]^T$，控制 $\mathbf{u} = [a, \omega_\delta]^T$：
$$\dot x = v\cos\psi,\quad \dot y = v\sin\psi,\quad \dot\psi = \frac{v}{L_1}\tan\delta,\quad \dot v = a,\quad \dot\delta = \omega_\delta$$
$$\dot\psi_t = \frac{v}{L_2}\left(\sin(\psi - \psi_t) + \frac{x_{\text{hitch}}}{L_1}\tan\delta\cos(\psi - \psi_t)\right)$$

**稳态圆周转弯解析真值**（牵引车后轴转弯半径 $R_1 = L_1 / \tan\delta > 0$，用于单元测试精确对表）：
- 稳态铰接角：$\beta^* = \arcsin\!\left(\frac{L_2}{\sqrt{R_1^2 + x_{\text{hitch}}^2}}\right) - \arctan\!\left(\frac{x_{\text{hitch}}}{R_1}\right)$
- 挂车后轴转弯半径：$R_2 = \sqrt{R_1^2 + x_{\text{hitch}}^2 - L_2^2}$
- 稳态挂车内轮差（off-tracking）：$\Delta R_{\text{off}} = R_1 - R_2$
- 挂车尾部外摆半径：$R_{\text{tail}} = \sqrt{(R_2 + W_2/2)^2 + L_{2r}^2}$

---

## 3. 模块边界与文件落点

```text
sando_core/
├── CMakeLists.txt                       # 新增 truck_model.cpp, truck_validator.cpp
├── include/sando_core/
│   ├── truck_model.hpp                  # TruckParameters, TruckDynamicLimits, TruckState2D, TruckControl2D,
│   │                                    # TruckFootprints2D, TruckSweptEnvelope2D, TruckKinematicModel (RK4 + 解析指标)
│   └── truck_validator.hpp              # TruckValidationReport, TruckSafetyValidator (动力学 + 运动学一致 + 双刚体扫掠走廊/路沿/障碍校验)
├── src/
│   ├── truck_model.cpp
│   └── truck_validator.cpp
└── tests/
    ├── CMakeLists.txt                   # 自动注册 test_truck_model, test_truck_validator
    ├── test_truck_model.cpp             # RK4 vs 稳态圆周解析 off-tracking/铰接角/尾摆对表、60-80 km/h 制动距离与曲率边界、双刚体包络与扫掠凸包
    └── test_truck_validator.cpp         # 90° 路口转弯/连续 S 弯挂车内轮差切弯拦截、侧翻/附着椭圆/折头角拦截、双刚体时空走廊与动/静态障碍防碰撞
```
