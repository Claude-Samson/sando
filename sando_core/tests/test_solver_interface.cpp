#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstddef>
#include <cstdlib>
#include <limits>
#include <map>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "sando_core/snapshot.hpp"
#include "sando_core/solver_interface.hpp"
#include "sando_core/trajectory.hpp"
#include "sando_core/types.hpp"
#include "test_common.hpp"

namespace {

using sando_core::CubicSegment3D;
using sando_core::ITrajectorySolver;
using sando_core::SolveRequest;
using sando_core::SolveResult;
using sando_core::SolverConfig;
using sando_core::StatusCode;
using sando_core::TimeLayerGrid;

// 线程安全可中断 mock 求解器：requestAbort() 必须在 solve() 执行期间跨线程生效。
class MockTrajectorySolver : public ITrajectorySolver {
 public:
  StatusCode initialize(const SolverConfig& cfg) override {
    config_ = cfg;
    initialized_ = cfg.isValid();
    return initialized_ ? StatusCode::kOk : StatusCode::kInvalidConfig;
  }

  StatusCode solve(const SolveRequest& req, SolveResult& out) override {
    out = SolveResult{};
    if (!initialized_) {
      out.status = StatusCode::kInvalidConfig;
      out.message = "solver not initialized";
      return out.status;
    }
    if (!req.isValid()) {
      out.status = StatusCode::kInvalidInput;
      out.message = "invalid solve request";
      return out.status;
    }

    const auto begin = std::chrono::steady_clock::now();
    while (true) {
      if (abort_requested_.load(std::memory_order_acquire)) {
        out.status = StatusCode::kSolverTimeout;
        out.message = "aborted";
        return out.status;
      }
      const double elapsed_sec =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
      if (elapsed_sec >= work_duration_sec_) {
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }

    out.status = StatusCode::kOk;
    out.trajectory.t_start_sec = req.corridor.time_grid.t_start_sec;
    out.trajectory.segments.clear();
    double previous_sec = req.corridor.time_grid.t_start_sec;
    for (double layer_end_sec : req.corridor.time_grid.layer_end_sec) {
      CubicSegment3D segment;
      segment.dt = layer_end_sec - previous_sec;
      previous_sec = layer_end_sec;
      out.trajectory.segments.push_back(segment);
    }
    out.message = "mock solve";
    return out.status;
  }

  void requestAbort() override { abort_requested_.store(true, std::memory_order_release); }

  void resetAbort() override { abort_requested_.store(false, std::memory_order_release); }

  bool isAbortRequested() const override {
    return abort_requested_.load(std::memory_order_acquire);
  }

  void setWorkDurationSec(double seconds) { work_duration_sec_ = seconds; }

 private:
  SolverConfig config_{};
  bool initialized_{false};
  double work_duration_sec_{0.0};
  std::atomic<bool> abort_requested_{false};
};

SolveRequest makeSolveRequest() {
  SolveRequest req;
  TimeLayerGrid grid;
  grid.t_ref_sec = 0.0;
  grid.t_start_sec = 0.0;
  grid.layer_end_sec = {0.4, 1.0};
  req.corridor.time_grid = grid;
  return req;
}

// 最小递归下降 JSON 解析器：仅用于验证 toDiagnosticJson 输出合法且结构正确。
struct JsonValue {
  enum class Type { kNull, kBool, kNumber, kString, kObject, kArray };
  Type type{Type::kNull};
  bool boolean{false};
  double number{0.0};
  std::string text;
  std::map<std::string, JsonValue> members;
  std::vector<JsonValue> elements;

  const JsonValue* find(const std::string& key) const {
    const auto it = members.find(key);
    return (it == members.end()) ? nullptr : &it->second;
  }
};

class JsonParser {
 public:
  explicit JsonParser(const std::string& text) : text_(text) {}

  bool parse(JsonValue& out) {
    pos_ = 0;
    error_.clear();
    if (!parseValue(out)) {
      return false;
    }
    skipWhitespace();
    if (pos_ != text_.size()) {
      return fail("trailing characters");
    }
    return true;
  }

  const std::string& error() const { return error_; }

 private:
  bool fail(const std::string& message) {
    if (error_.empty()) {
      error_ = message + " at offset " + std::to_string(pos_);
    }
    return false;
  }

  void skipWhitespace() {
    while (pos_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[pos_])) != 0) {
      ++pos_;
    }
  }

  bool consume(char expected) {
    skipWhitespace();
    if (pos_ >= text_.size() || text_[pos_] != expected) {
      return fail(std::string("expected '") + expected + "'");
    }
    ++pos_;
    return true;
  }

  bool parseValue(JsonValue& out) {
    skipWhitespace();
    if (pos_ >= text_.size()) {
      return fail("unexpected end of input");
    }
    const char c = text_[pos_];
    if (c == '{') {
      return parseObject(out);
    }
    if (c == '[') {
      return parseArray(out);
    }
    if (c == '"') {
      out.type = JsonValue::Type::kString;
      return parseString(out.text);
    }
    if (c == 't' || c == 'f') {
      const bool value = (c == 't');
      const std::string literal = value ? "true" : "false";
      if (text_.compare(pos_, literal.size(), literal) != 0) {
        return fail("invalid literal");
      }
      pos_ += literal.size();
      out.type = JsonValue::Type::kBool;
      out.boolean = value;
      return true;
    }
    if (c == 'n') {
      if (text_.compare(pos_, 4, "null") != 0) {
        return fail("invalid literal");
      }
      pos_ += 4;
      out.type = JsonValue::Type::kNull;
      return true;
    }
    return parseNumber(out);
  }

  bool parseObject(JsonValue& out) {
    out.type = JsonValue::Type::kObject;
    if (!consume('{')) {
      return false;
    }
    skipWhitespace();
    if (pos_ < text_.size() && text_[pos_] == '}') {
      ++pos_;
      return true;
    }
    while (true) {
      std::string key;
      if (!parseString(key)) {
        return false;
      }
      if (!consume(':')) {
        return false;
      }
      JsonValue value;
      if (!parseValue(value)) {
        return false;
      }
      out.members[key] = std::move(value);
      skipWhitespace();
      if (pos_ < text_.size() && text_[pos_] == ',') {
        ++pos_;
        continue;
      }
      return consume('}');
    }
  }

  bool parseArray(JsonValue& out) {
    out.type = JsonValue::Type::kArray;
    if (!consume('[')) {
      return false;
    }
    skipWhitespace();
    if (pos_ < text_.size() && text_[pos_] == ']') {
      ++pos_;
      return true;
    }
    while (true) {
      JsonValue value;
      if (!parseValue(value)) {
        return false;
      }
      out.elements.push_back(std::move(value));
      skipWhitespace();
      if (pos_ < text_.size() && text_[pos_] == ',') {
        ++pos_;
        continue;
      }
      return consume(']');
    }
  }

  bool parseString(std::string& out) {
    if (!consume('"')) {
      return false;
    }
    out.clear();
    while (true) {
      if (pos_ >= text_.size()) {
        return fail("unterminated string");
      }
      const char c = text_[pos_++];
      if (c == '"') {
        return true;
      }
      if (static_cast<unsigned char>(c) < 0x20U) {
        return fail("raw control character in string");
      }
      if (c != '\\') {
        out.push_back(c);
        continue;
      }
      if (pos_ >= text_.size()) {
        return fail("unterminated escape");
      }
      const char escape = text_[pos_++];
      switch (escape) {
        case '"':
          out.push_back('"');
          break;
        case '\\':
          out.push_back('\\');
          break;
        case '/':
          out.push_back('/');
          break;
        case 'n':
          out.push_back('\n');
          break;
        case 'r':
          out.push_back('\r');
          break;
        case 't':
          out.push_back('\t');
          break;
        default:
          return fail("unsupported escape");
      }
    }
  }

  bool parseNumber(JsonValue& out) {
    const char first = text_[pos_];
    if (first != '-' && std::isdigit(static_cast<unsigned char>(first)) == 0) {
      return fail("unexpected token");
    }
    const char* begin = text_.c_str() + pos_;
    char* end = nullptr;
    const double value = std::strtod(begin, &end);
    if (end == begin) {
      return fail("invalid number");
    }
    pos_ += static_cast<std::size_t>(end - begin);
    out.type = JsonValue::Type::kNumber;
    out.number = value;
    return true;
  }

  const std::string& text_;
  std::size_t pos_{0};
  std::string error_;
};

}  // namespace

SANDO_TEST(solver_interface, initialize_and_solve_happy_path) {
  MockTrajectorySolver solver;
  SANDO_CHECK_STATUS(solver.initialize(SolverConfig{}), StatusCode::kOk);
  SANDO_CHECK(!solver.isAbortRequested());

  const SolveRequest req = makeSolveRequest();
  SolveResult result;
  SANDO_CHECK_STATUS(solver.solve(req, result), StatusCode::kOk);
  SANDO_CHECK_STATUS(result.status, StatusCode::kOk);
  SANDO_CHECK(result.trajectory.isValid());
  SANDO_CHECK_EQ(result.trajectory.segments.size(), std::size_t{2});
  SANDO_CHECK_NEAR(result.trajectory.totalDurationSec(), 1.0, 1e-12);
  SANDO_CHECK_EQ(result.message, std::string("mock solve"));

  // 非法配置 -> kInvalidConfig（initialize 与 solve 均拒绝）
  MockTrajectorySolver bad_solver;
  SolverConfig bad_config;
  bad_config.num_segments = 0;
  SANDO_CHECK_STATUS(bad_solver.initialize(bad_config), StatusCode::kInvalidConfig);
  SolveResult bad_result;
  SANDO_CHECK_STATUS(bad_solver.solve(req, bad_result), StatusCode::kInvalidConfig);

  // 非法请求（TimeLayerGrid 非法）-> kInvalidInput
  SolveRequest bad_request{};
  SolveResult bad_request_result;
  SANDO_CHECK_STATUS(solver.solve(bad_request, bad_request_result), StatusCode::kInvalidInput);
}

SANDO_TEST(solver_interface, abort_interrupts_solve_and_reset_allows_retry) {
  MockTrajectorySolver solver;
  SANDO_CHECK_STATUS(solver.initialize(SolverConfig{}), StatusCode::kOk);
  const SolveRequest req = makeSolveRequest();

  solver.setWorkDurationSec(5.0);
  SolveResult result;
  std::thread worker([&solver, &req, &result]() { solver.solve(req, result); });
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  solver.requestAbort();
  worker.join();

  SANDO_CHECK_STATUS(result.status, StatusCode::kSolverTimeout);
  SANDO_CHECK_EQ(result.message, std::string("aborted"));
  SANDO_CHECK(solver.isAbortRequested());

  solver.resetAbort();
  SANDO_CHECK(!solver.isAbortRequested());
  solver.setWorkDurationSec(0.0);
  SolveResult retry;
  SANDO_CHECK_STATUS(solver.solve(req, retry), StatusCode::kOk);
}

SANDO_TEST(snapshot, diagnostic_json_is_valid_and_structured) {
  sando_core::PlanningSnapshot snapshot;
  snapshot.t_ref_sec = 1.25;
  snapshot.t_start_sec = 1.5;
  snapshot.num_dynamic_obstacles = 3;
  snapshot.num_static_obstacles = 2;
  snapshot.num_time_layers = 4;
  snapshot.num_spatial_segments = 3;
  snapshot.corridor_mode = sando_core::CorridorMode::kTimeLayeredDynamic;
  snapshot.reachability_status = StatusCode::kOk;
  snapshot.corridor_status = StatusCode::kOk;
  snapshot.solver_status = StatusCode::kSolverTimeout;
  snapshot.solve_total_ms = 2.5;
  snapshot.validation_report.status = StatusCode::kTrajectoryViolation;
  snapshot.validation_report.max_corridor_violation = 0.125;
  snapshot.param_version = "a\"b\\c\nd\te\r";

  const std::string json = sando_core::toDiagnosticJson(snapshot);
  JsonValue root;
  JsonParser parser(json);
  if (!parser.parse(root)) {
    SANDO_FAIL("invalid diagnostic JSON: " + parser.error() + "\n" + json);
  }
  SANDO_CHECK(root.type == JsonValue::Type::kObject);

  const JsonValue* schema = root.find("schema_version");
  SANDO_CHECK(schema != nullptr);
  SANDO_CHECK(schema->type == JsonValue::Type::kString);
  SANDO_CHECK_EQ(schema->text, std::string("sando_core.snapshot.v1"));

  const JsonValue* param_version = root.find("param_version");
  SANDO_CHECK(param_version != nullptr);
  SANDO_CHECK_EQ(param_version->text, snapshot.param_version);

  const JsonValue* t_ref = root.find("t_ref_sec");
  SANDO_CHECK(t_ref != nullptr);
  SANDO_CHECK_NEAR(t_ref->number, 1.25, 1e-15);

  const JsonValue* num_dynamic = root.find("num_dynamic_obstacles");
  SANDO_CHECK(num_dynamic != nullptr);
  SANDO_CHECK_NEAR(num_dynamic->number, 3.0, 0.0);

  const JsonValue* solver_status = root.find("solver_status");
  SANDO_CHECK(solver_status != nullptr);
  SANDO_CHECK_EQ(solver_status->text, std::string("kSolverTimeout"));

  const JsonValue* validation = root.find("validation");
  SANDO_CHECK(validation != nullptr);
  SANDO_CHECK(validation->type == JsonValue::Type::kObject);
  const JsonValue* validation_status = validation->find("status");
  SANDO_CHECK(validation_status != nullptr);
  SANDO_CHECK_EQ(validation_status->text, std::string("kTrajectoryViolation"));
  const JsonValue* corridor_violation = validation->find("max_corridor_violation");
  SANDO_CHECK(corridor_violation != nullptr);
  SANDO_CHECK_NEAR(corridor_violation->number, 0.125, 1e-15);

  // 特殊字符转义：序列化后再解析必须逐字符还原
  SANDO_CHECK(json.find("\\\"") != std::string::npos);
  SANDO_CHECK(json.find("\\n") != std::string::npos);
  SANDO_CHECK(json.find("\\t") != std::string::npos);

  // NaN / +Inf / -Inf 必须序列化为 null，且输出中不得出现 nan/inf 字面量
  snapshot.t_ref_sec = std::numeric_limits<double>::quiet_NaN();
  snapshot.solve_total_ms = std::numeric_limits<double>::infinity();
  snapshot.validation_report.max_accel_violation = -std::numeric_limits<double>::infinity();
  const std::string non_finite_json = sando_core::toDiagnosticJson(snapshot);
  JsonValue non_finite_root;
  JsonParser non_finite_parser(non_finite_json);
  if (!non_finite_parser.parse(non_finite_root)) {
    SANDO_FAIL("invalid JSON for non-finite snapshot: " + non_finite_parser.error());
  }
  const JsonValue* nan_field = non_finite_root.find("t_ref_sec");
  SANDO_CHECK(nan_field != nullptr && nan_field->type == JsonValue::Type::kNull);
  const JsonValue* inf_field = non_finite_root.find("solve_total_ms");
  SANDO_CHECK(inf_field != nullptr && inf_field->type == JsonValue::Type::kNull);
  const JsonValue* non_finite_validation = non_finite_root.find("validation");
  SANDO_CHECK(non_finite_validation != nullptr);
  const JsonValue* neg_inf_field = non_finite_validation->find("max_accel_violation");
  SANDO_CHECK(neg_inf_field != nullptr && neg_inf_field->type == JsonValue::Type::kNull);

  std::string lowered = non_finite_json;
  std::transform(lowered.begin(), lowered.end(), lowered.begin(), [](unsigned char ch) {
    return static_cast<char>(std::tolower(ch));
  });
  SANDO_CHECK(lowered.find("nan") == std::string::npos);
  SANDO_CHECK(lowered.find("inf") == std::string::npos);
}

SANDO_TEST_MAIN()
