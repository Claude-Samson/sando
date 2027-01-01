#pragma once

#include <Eigen/Core>
#include <cmath>
#include <vector>

#include "sando_core/road_types.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

// 49 t 牵引车 + 单半挂车几何参数（所有字段显式标注单位与参考系）
struct TruckParameters {
  double mass_kg{49000.0};                         // [kg] 满载列车总质量（GCW）
  double tractor_wheelbase_m{4.2};                 // [m] 牵引车后轴中点至前转向轴距 L_1
  double tractor_front_overhang_m{5.8};            // [m] 牵引车后轴至前保险杠距离 L_{1f}
  double tractor_rear_overhang_m{1.7};             // [m] 牵引车后轴至车尾距离 L_{1r}（7.5 m 牵引车）
  double tractor_half_width_m{1.275};              // [m] 牵引车半宽（车宽 2.55 m）
  double hitch_offset_m{-0.3};                     // [m] 第五轮牵引销在牵引车后轴系的纵向坐标 x_hitch（+向前/-向后）
  double trailer_wheelbase_m{9.0};                 // [m] 牵引销至挂车后轴距 L_2
  double trailer_front_overhang_from_kingpin_m{1.5};  // [m] 挂车牵引销前悬
  double trailer_rear_overhang_m{2.5};             // [m] 挂车后轴至挂车尾端距离 L_{2r}（13.0 m 挂车）
  double trailer_half_width_m{1.275};              // [m] 半挂车半宽（车宽 2.55 m）

  static TruckParameters default49tSemiTrailer() { return TruckParameters{}; }

  bool isValid() const;
  double tractorLengthM() const { return tractor_front_overhang_m + tractor_rear_overhang_m; }
  double trailerLengthM() const {
    return trailer_front_overhang_from_kingpin_m + trailer_wheelbase_m + trailer_rear_overhang_m;
  }
  double totalStraightLengthM() const;

  // 牵引车局部系（原点在牵引车后轴中点）包络
  ConvexPolygon2D tractorLocalFootprint() const;
  // 半挂车局部系（原点在挂车后轴中点）包络
  ConvexPolygon2D trailerLocalFootprint() const;
};

// 49 t 牵引半挂动力学与安全约束上限（面向 60-80 km/h 运行域）
struct TruckDynamicLimits {
  double min_speed_mps{0.0};                 // [m/s] 最低前向速度（>= 0 禁止倒车，可设负值允许低速倒车）
  double max_speed_mps{22.22};               // [m/s] 最高设计速度（80 km/h）
  double max_accel_mps2{1.2};                // [m/s^2] 满载最大纵向加速度
  double max_brake_mps2{4.0};                // [m/s^2] 满载最大制动减速度（正数表示减速幅值）
  double brake_actuation_lag_sec{0.4};       // [s] 重卡气压制动系统建压滞后时间
  double max_jerk_mps3{2.5};                 // [m/s^3] 最大纵向加加速度
  double max_steer_rad{0.60};                // [rad] 前轮最大转向角（约 34.4 deg）
  double max_steer_rate_radps{0.45};         // [rad/s] 最大前轮转向角速率
  double max_steer_accel_radps2{1.5};        // [rad/s^2] 最大前轮转向角加速度
  double max_curvature_inv_m{0.17};          // [1/m] 最大牵引车路径曲率
  double max_yaw_rate_radps{0.50};           // [rad/s] 最大牵引车横摆角速率
  double max_lateral_accel_mps2{2.5};        // [m/s^2] 最大横向加速度（49 t 高质心防侧翻门限）
  double max_combined_accel_mps2{4.2};       // [m/s^2] 轮胎合成加速度极限（Kamm 圆）
  double max_articulation_rad{1.15};         // [rad] 最大铰接角（约 66 deg，防折头 jackknife）
  double max_articulation_rate_radps{0.60};  // [rad/s] 最大铰接角速率

  static TruckDynamicLimits default49tHighwayUrban() { return TruckDynamicLimits{}; }

  bool isValid() const;

  // 在给定车速下的最小允许转弯半径（综合几何转向、曲率、横摆角速度与横向加速度侧翻上限）
  double minTurningRadiusAtSpeedM(double speed_mps, const TruckParameters& params) const;
  double maxCurvatureAtSpeedInvM(double speed_mps, const TruckParameters& params) const;
  // 计入气压制动滞后的最小安全停车距离 d_stop = |v| * t_lag + v^2 / (2 * a_brake)
  double minStoppingDistanceM(double speed_mps) const;
};

// 单节铰接牵引半挂 6 维状态：x = [x, y, psi, v, delta, psi_t]^T
struct TruckState2D {
  double x{0.0};       // [m] 牵引车后轴中点 x
  double y{0.0};       // [m] 牵引车后轴中点 y
  double psi{0.0};     // [rad] 牵引车航向
  double v{0.0};       // [m/s] 牵引车纵向速度
  double delta{0.0};   // [rad] 牵引车前轮转角
  double psi_t{0.0};   // [rad] 半挂车航向

  bool isValid() const {
    return isFiniteScalar(x) && isFiniteScalar(y) && isFiniteScalar(psi) && isFiniteScalar(v) &&
           isFiniteScalar(delta) && isFiniteScalar(psi_t);
  }

  Eigen::Vector2d tractorPos() const { return Eigen::Vector2d(x, y); }
  double articulationRad() const { return wrapAnglePi(psi - psi_t); }
  double tractorCurvature(const TruckParameters& params) const {
    return std::tan(delta) / params.tractor_wheelbase_m;
  }
  double tractorYawRate(const TruckParameters& params) const {
    return v * tractorCurvature(params);
  }
  double trailerYawRate(const TruckParameters& params) const;
  double articulationRate(const TruckParameters& params) const {
    return tractorYawRate(params) - trailerYawRate(params);
  }
  double lateralAccel(const TruckParameters& params) const {
    return v * v * tractorCurvature(params);
  }
};

struct TruckControl2D {
  double accel_mps2{0.0};        // [m/s^2] 纵向加速度（制动为负）
  double steer_rate_radps{0.0};  // [rad/s] 前轮转向角速度

  bool isValid() const { return isFiniteScalar(accel_mps2) && isFiniteScalar(steer_rate_radps); }
};

struct TruckTrajectoryPoint2D {
  double t_sec{0.0};
  TruckState2D state{};
  TruckControl2D control{};

  bool isValid() const { return isFiniteScalar(t_sec) && state.isValid() && control.isValid(); }
};

struct TruckTrajectory2D {
  std::vector<TruckTrajectoryPoint2D> points;

  bool isValid() const;
  double totalDurationSec() const;
};

struct TruckFootprints2D {
  ConvexPolygon2D tractor;
  ConvexPolygon2D trailer;
  Eigen::Vector2d hitch_pos{Eigen::Vector2d::Zero()};
  Eigen::Vector2d trailer_rear_axle_pos{Eigen::Vector2d::Zero()};

  bool isValid() const {
    return tractor.isValid() && trailer.isValid() && isFiniteVec2(hitch_pos) &&
           isFiniteVec2(trailer_rear_axle_pos);
  }
};

// 整车双刚体沿轨迹的扫掠包络与挂车内轮差/外摆统计
struct TruckSweptEnvelope2D {
  std::vector<TruckFootprints2D> footprints;          // 长度 M
  std::vector<ConvexPolygon2D> tractor_step_hulls;    // 长度 M-1：相邻步 [k, k+1] 牵引车扫掠凸包
  std::vector<ConvexPolygon2D> trailer_step_hulls;    // 长度 M-1：相邻步 [k, k+1] 挂车扫掠凸包
  double max_off_tracking_m{0.0};                     // 最大挂车相对牵引车横向内轮差（提供参考线时）
  double max_outer_excursion_m{0.0};                  // 整车任意顶点相对参考线的最大横向外摆距离
};

// 稳态圆周转弯解析真值指标（用于运动学数值积分对表与几何校验）
struct SteadyTurnMetrics {
  double tractor_turn_radius_m{0.0};
  double trailer_turn_radius_m{0.0};
  double steady_articulation_rad{0.0};
  double off_tracking_m{0.0};
  double trailer_tail_outer_radius_m{0.0};
  double tractor_front_outer_radius_m{0.0};
  double swept_path_width_m{0.0};
};

// 单节铰接牵引半挂运动学传播与双刚体扫掠包络计算器（无状态、线程安全）
class TruckKinematicModel {
 public:
  // 4 阶龙格-库塔（RK4）单步精确运动学传播
  static StatusCode stepRK4(const TruckState2D& state,
                            const TruckControl2D& control,
                            double dt_sec,
                            const TruckParameters& params,
                            TruckState2D& out_next);

  // 给定初始状态与定步长控制序列，生成完整运动学可行轨迹
  static StatusCode rollout(const TruckState2D& initial_state,
                            const std::vector<TruckControl2D>& controls,
                            double dt_sec,
                            double t_start_sec,
                            const TruckParameters& params,
                            TruckTrajectory2D& out_traj);

  // 计算单时刻牵引车 + 半挂车世界坐标系有向多边形包络
  static TruckFootprints2D computeFootprints(const TruckState2D& state,
                                             const TruckParameters& params);

  // 计算 2D 点集的精确 CCW 凸包（Andrew 单调链，用于相邻步扫掠包络）
  static ConvexPolygon2D computeConvexHull(const std::vector<Eigen::Vector2d>& points);

  // 计算整条轨迹的双刚体扫掠包络、内轮差与外摆（ref_line 可为 nullptr）
  static StatusCode computeSweptEnvelope(const TruckTrajectory2D& traj,
                                         const TruckParameters& params,
                                         const ReferenceLine2D* ref_line,
                                         TruckSweptEnvelope2D& out_envelope);

  // 稳态圆周转弯解析真值计算（要求 R_1 > 0 且 R_1^2 + x_hitch^2 > L_2^2）
  static StatusCode computeSteadyTurnMetrics(double tractor_turn_radius_m,
                                             const TruckParameters& params,
                                             SteadyTurnMetrics& out_metrics);
};

}  // namespace sando_core
