# sando_core 回归测试（零第三方测试框架依赖，仅 C++17 标准库 + Eigen）
find_package(Threads REQUIRED)

set(SANDO_CORE_TEST_TARGETS
  test_reachability
  test_corridor
  test_trajectory_basis
  test_safety_validator
  test_solver_interface
)

foreach(test_target IN LISTS SANDO_CORE_TEST_TARGETS)
  add_executable(${test_target} ${test_target}.cpp)
  target_link_libraries(${test_target} PRIVATE sando_core)
  target_include_directories(${test_target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${test_target} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math)
  endif()
  add_test(NAME ${test_target} COMMAND ${test_target})
endforeach()

# 求解器接口测试需要 std::thread 并发 requestAbort()
target_link_libraries(test_solver_interface PRIVATE Threads::Threads)

# Phase 2, Phase 3, Phase 4, Phase 5 & Phase 7 回归测试（按文件存在自动注册，便于多 worktree 并行开发）
set(SANDO_CORE_ROAD_2D_TEST_TARGETS
  test_road_geometry_2d
  test_road_corridor_2d
  test_road_validator_2d
  test_truck_model
  test_truck_validator
  test_prediction_reachability
  test_prediction_corridor
  test_truck_backend_mrm
  test_contingency_planner
  test_runtime_safety_gate
  test_fault_injection_latency
)

foreach(test_target IN LISTS SANDO_CORE_ROAD_2D_TEST_TARGETS)
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${test_target}.cpp")
    add_executable(${test_target} ${test_target}.cpp)
    target_link_libraries(${test_target} PRIVATE sando_core)
    target_include_directories(${test_target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
      target_compile_options(${test_target} PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math)
    endif()
    add_test(NAME ${test_target} COMMAND ${test_target})
  endif()
endforeach()
