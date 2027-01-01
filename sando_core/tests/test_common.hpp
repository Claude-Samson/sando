#pragma once

#include <Eigen/Core>

#include <cmath>
#include <cstdio>
#include <exception>
#include <functional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "sando_core/types.hpp"

// 零第三方依赖的轻量测试注册器与断言宏（仅 C++17 标准库）。
// 每个用例独立捕获断言异常，失败打印 file:line 与上下文后继续执行其余用例。

namespace sando_test {

class AssertionFailure : public std::exception {
 public:
  explicit AssertionFailure(std::string message) : message_(std::move(message)) {}

  const char* what() const noexcept override { return message_.c_str(); }

 private:
  std::string message_;
};

struct TestCase {
  std::string suite;
  std::string name;
  std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
  static std::vector<TestCase> tests;
  return tests;
}

struct Registrar {
  Registrar(const char* suite, const char* name, void (*fn)()) {
    registry().push_back(TestCase{suite, name, fn});
  }
};

template <typename T>
std::string stringify(const T& value) {
  std::ostringstream oss;
  oss.precision(17);
  oss << value;
  return oss.str();
}

inline std::string stringify(sando_core::StatusCode code) {
  return sando_core::statusCodeToString(code);
}

[[noreturn]] inline void failAt(const char* file, int line, const std::string& detail) {
  throw AssertionFailure(std::string(file) + ":" + std::to_string(line) + ": " + detail);
}

inline void checkTrueAt(const char* file, int line, bool condition, const char* expression) {
  if (!condition) {
    failAt(file, line, std::string("expected true: ") + expression);
  }
}

inline void checkStatusAt(const char* file, int line, sando_core::StatusCode actual,
                          sando_core::StatusCode expected, const char* expression) {
  if (actual != expected) {
    failAt(file, line, std::string(expression) + " returned " +
                           sando_core::statusCodeToString(actual) + ", expected " +
                           sando_core::statusCodeToString(expected));
  }
}

inline void checkNearAt(const char* file, int line, double actual, double expected, double tol,
                        const char* expression) {
  if (!(std::abs(actual - expected) <= tol)) {
    std::ostringstream oss;
    oss.precision(17);
    oss << expression << " mismatch: actual " << actual << ", expected " << expected
        << ", tol " << tol;
    failAt(file, line, oss.str());
  }
}

template <typename DerivedA, typename DerivedB>
void checkMatrixNearAt(const char* file, int line, const Eigen::MatrixBase<DerivedA>& actual,
                       const Eigen::MatrixBase<DerivedB>& expected, double tol,
                       const char* expression) {
  const Eigen::MatrixXd lhs = actual;
  const Eigen::MatrixXd rhs = expected;
  if (lhs.rows() != rhs.rows() || lhs.cols() != rhs.cols()) {
    failAt(file, line, std::string(expression) + ": matrix shape mismatch");
  }
  const double max_abs_diff = (lhs.rows() == 0) ? 0.0 : (lhs - rhs).cwiseAbs().maxCoeff();
  if (!(max_abs_diff <= tol)) {
    std::ostringstream oss;
    oss.precision(17);
    oss << expression << ": max abs diff " << max_abs_diff << " > tol " << tol << "\nactual:\n"
        << lhs << "\nexpected:\n"
        << rhs;
    failAt(file, line, oss.str());
  }
}

inline int runAll() {
  int failed = 0;
  for (const auto& test : registry()) {
    try {
      test.fn();
      std::printf("[ PASS ] %s.%s\n", test.suite.c_str(), test.name.c_str());
    } catch (const AssertionFailure& e) {
      ++failed;
      std::printf("[ FAIL ] %s.%s\n         %s\n", test.suite.c_str(), test.name.c_str(), e.what());
    } catch (const std::exception& e) {
      ++failed;
      std::printf("[ FAIL ] %s.%s\n         unexpected exception: %s\n", test.suite.c_str(),
                  test.name.c_str(), e.what());
    } catch (...) {
      ++failed;
      std::printf("[ FAIL ] %s.%s\n         unknown exception\n", test.suite.c_str(),
                  test.name.c_str());
    }
    std::fflush(stdout);
  }
  const int total = static_cast<int>(registry().size());
  std::printf("%d/%d test cases passed\n", total - failed, total);
  std::fflush(stdout);
  return (failed == 0) ? 0 : 1;
}

}  // namespace sando_test

#define SANDO_TEST(suite_name, test_name)                                          \
  static void sando_test_##suite_name##_##test_name();                             \
  static const ::sando_test::Registrar sando_test_registrar_##suite_name##_##test_name( \
      #suite_name, #test_name, &sando_test_##suite_name##_##test_name);            \
  static void sando_test_##suite_name##_##test_name()

#define SANDO_CHECK(condition) \
  ::sando_test::checkTrueAt(__FILE__, __LINE__, (condition), #condition)

#define SANDO_CHECK_EQ(actual, expected)                                       \
  do {                                                                         \
    const auto& sando_test_a_ = (actual);                                      \
    const auto& sando_test_e_ = (expected);                                    \
    if (!(sando_test_a_ == sando_test_e_)) {                                   \
      ::sando_test::failAt(__FILE__, __LINE__,                                 \
                           std::string(#actual " == " #expected " failed: ") +  \
                               ::sando_test::stringify(sando_test_a_) + " vs " + \
                               ::sando_test::stringify(sando_test_e_));         \
    }                                                                          \
  } while (false)

#define SANDO_CHECK_NEAR(actual, expected, tol) \
  ::sando_test::checkNearAt(__FILE__, __LINE__, (actual), (expected), (tol), \
                            #actual " ~= " #expected)

#define SANDO_CHECK_STATUS(actual, expected) \
  ::sando_test::checkStatusAt(__FILE__, __LINE__, (actual), (expected), #actual)

#define SANDO_CHECK_MATRIX_NEAR(actual, expected, tol) \
  ::sando_test::checkMatrixNearAt(__FILE__, __LINE__, (actual), (expected), (tol), \
                                  #actual " ~= " #expected)

#define SANDO_FAIL(message) ::sando_test::failAt(__FILE__, __LINE__, (message))

#define SANDO_TEST_MAIN() \
  int main() { return ::sando_test::runAll(); }
