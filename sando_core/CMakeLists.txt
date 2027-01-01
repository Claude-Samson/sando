cmake_minimum_required(VERSION 3.16)
project(sando_core VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 严禁启用 -ffast-math：保证 std::isfinite / NaN 边界防御在 Release 模式下真实生效
add_library(sando_core STATIC
  src/polytope.cpp
  src/trajectory.cpp
  src/reachability_engine.cpp
  src/corridor_builder.cpp
  src/safety_validator.cpp
  src/snapshot.cpp
  src/road_corridor_2d.cpp
  src/road_validator_2d.cpp
  src/truck_model.cpp
  src/truck_validator.cpp
  src/prediction_reachability.cpp
  src/contingency_planner.cpp
)

find_package(Eigen3 REQUIRED NO_MODULE)

target_include_directories(sando_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(sando_core PUBLIC Eigen3::Eigen)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(sando_core PRIVATE -Wall -Wextra -Wpedantic -fno-fast-math)
endif()

option(SANDO_CORE_BUILD_TESTS "Build sando_core unit tests" ON)
if(SANDO_CORE_BUILD_TESTS)
  enable_testing()
  if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/tests/CMakeLists.txt")
    add_subdirectory(tests)
  endif()
endif()
