#include "sando_core/snapshot.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

namespace sando_core {
namespace {

std::string escapeJsonString(const std::string& input) {
  std::ostringstream oss;
  for (char c : input) {
    switch (c) {
      case '"':
        oss << "\\\"";
        break;
      case '\\':
        oss << "\\\\";
        break;
      case '\n':
        oss << "\\n";
        break;
      case '\r':
        oss << "\\r";
        break;
      case '\t':
        oss << "\\t";
        break;
      default:
        oss << c;
        break;
    }
  }
  return oss.str();
}

void writeJsonNumber(std::ostringstream& oss, double value) {
  if (!std::isfinite(value)) {
    oss << "null";
    return;
  }
  oss << std::setprecision(9) << value;
}

const char* corridorModeToString(CorridorMode mode) {
  switch (mode) {
    case CorridorMode::kStaticOnly:
      return "kStaticOnly";
    case CorridorMode::kWorstCaseStatic:
      return "kWorstCaseStatic";
    case CorridorMode::kTimeLayeredDynamic:
      return "kTimeLayeredDynamic";
  }
  return "kUnknown";
}

}  // namespace

std::string toDiagnosticJson(const PlanningSnapshot& snap) {
  std::ostringstream oss;
  oss << "{"
      << "\"schema_version\":\"" << escapeJsonString(snap.schema_version) << "\","
      << "\"param_version\":\"" << escapeJsonString(snap.param_version) << "\","
      << "\"t_ref_sec\":";
  writeJsonNumber(oss, snap.t_ref_sec);
  oss << ",\"t_start_sec\":";
  writeJsonNumber(oss, snap.t_start_sec);
  oss << ",\"num_dynamic_obstacles\":" << snap.num_dynamic_obstacles
      << ",\"num_static_obstacles\":" << snap.num_static_obstacles
      << ",\"num_time_layers\":" << snap.num_time_layers
      << ",\"num_spatial_segments\":" << snap.num_spatial_segments
      << ",\"corridor_mode\":\"" << corridorModeToString(snap.corridor_mode) << "\""
      << ",\"reachability_status\":\"" << statusCodeToString(snap.reachability_status) << "\""
      << ",\"corridor_status\":\"" << statusCodeToString(snap.corridor_status) << "\""
      << ",\"solver_status\":\"" << statusCodeToString(snap.solver_status) << "\""
      << ",\"solve_total_ms\":";
  writeJsonNumber(oss, snap.solve_total_ms);
  oss << ",\"validation\":{"
      << "\"status\":\"" << statusCodeToString(snap.validation_report.status) << "\","
      << "\"max_corridor_violation\":";
  writeJsonNumber(oss, snap.validation_report.max_corridor_violation);
  oss << ",\"max_velocity_violation\":";
  writeJsonNumber(oss, snap.validation_report.max_velocity_violation);
  oss << ",\"max_accel_violation\":";
  writeJsonNumber(oss, snap.validation_report.max_accel_violation);
  oss << ",\"max_jerk_violation\":";
  writeJsonNumber(oss, snap.validation_report.max_jerk_violation);
  oss << ",\"max_continuity_violation\":";
  writeJsonNumber(oss, snap.validation_report.max_continuity_violation);
  oss << ",\"max_obstacle_intrusion\":";
  writeJsonNumber(oss, snap.validation_report.max_obstacle_intrusion);
  oss << ",\"worst_segment_index\":" << snap.validation_report.worst_segment_index
      << ",\"worst_time_sec\":";
  writeJsonNumber(oss, snap.validation_report.worst_time_sec);
  oss << ",\"diagnostic\":\"" << escapeJsonString(snap.validation_report.diagnostic) << "\""
      << "}}";
  return oss.str();
}

}  // namespace sando_core
