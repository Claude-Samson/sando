#pragma once

#include <string>

#include "sando_core/polytope.hpp"
#include "sando_core/solver_interface.hpp"
#include "sando_core/types.hpp"

namespace sando_core {

// 规划周期可审计诊断快照（纯结构体 + 零第三方库 JSON 序列化）
struct PlanningSnapshot {
  std::string schema_version{"sando_core.snapshot.v1"};
  std::string param_version{"phase1.default"};
  double t_ref_sec{0.0};
  double t_start_sec{0.0};
  int num_dynamic_obstacles{0};
  int num_static_obstacles{0};
  int num_time_layers{0};
  int num_spatial_segments{0};
  CorridorMode corridor_mode{CorridorMode::kTimeLayeredDynamic};
  StatusCode reachability_status{StatusCode::kOk};
  StatusCode corridor_status{StatusCode::kOk};
  StatusCode solver_status{StatusCode::kNotImplemented};
  ValidationReport validation_report{};
  double solve_total_ms{0.0};
};

// 将快照序列化为确定性紧凑 JSON（自动转义字符串、处理非有限浮点为 null）
std::string toDiagnosticJson(const PlanningSnapshot& snap);

}  // namespace sando_core
