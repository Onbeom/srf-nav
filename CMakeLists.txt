cmake_minimum_required(VERSION 3.25)
project(srf_nav VERSION 0.0.1 LANGUAGES CXX)

# A parent's SRF_BUILD_TESTS (e.g. an app that turns tests off before add_subdirectory) decides the default.
set(_srf_nav_tests_default ${PROJECT_IS_TOP_LEVEL})
if(NOT PROJECT_IS_TOP_LEVEL AND DEFINED SRF_BUILD_TESTS)
  set(_srf_nav_tests_default ${SRF_BUILD_TESTS})
endif()

# srf::core comes from the parent project, or from a srf-engine checkout (default: next to this repo).
if(NOT TARGET srf::core)
  set(SRF_ENGINE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../srf-engine" CACHE PATH "srf-engine checkout")
  if(NOT EXISTS "${SRF_ENGINE_DIR}/CMakeLists.txt")
    message(FATAL_ERROR "srf_nav needs srf-engine: clone https://github.com/dooboostore-robotics/srf-engine next to this repo, or pass -DSRF_ENGINE_DIR=/path/to/srf-engine")
  endif()
  set(CMAKE_CXX_STANDARD 20)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
  set(SRF_BUILD_TESTS OFF)
  set(SRF_BUILD_BENCH OFF)
  add_subdirectory(${SRF_ENGINE_DIR} srf_engine_build)
endif()

option(SRF_NAV_BUILD_TESTS "Build srf_nav tests" ${_srf_nav_tests_default})

# Nav2-style stack (costmaps, planner / controller / behavior / BT navigator servers and their plugins)
# and the standalone driving nodes (navigator, velocity_smoother, collision_monitor).
add_library(srf_nav STATIC
  src/nodes/collision_monitor.cpp
  src/nodes/velocity_smoother.cpp
  src/nodes/navigator.cpp
  src/nodes/nav2/behavior_server.cpp
  src/nodes/nav2/bt_navigator.cpp
  src/nodes/nav2/controllers/controller_plugins.cpp
  src/nodes/nav2/controller_server.cpp
  src/nodes/nav2/controllers/dwb_local_planner.cpp
  src/nodes/nav2/controllers/mppi_controller.cpp
  src/nodes/nav2/controllers/regulated_pure_pursuit_controller.cpp
  src/nodes/nav2/controllers/rotation_shim_controller.cpp
  src/nodes/nav2/costmap/costmap.cpp
  src/nodes/nav2/costmap/costmap_2d_ros.cpp
  src/nodes/nav2/planners/navfn_planner.cpp
  src/nodes/nav2/planners/planner_plugins.cpp
  src/nodes/nav2/planner_server.cpp
  src/nodes/nav2/planners/smac_planner_2d.cpp
  src/nodes/nav2/planners/smac_planner_hybrid.cpp
  src/nodes/nav2/planners/theta_star_planner.cpp
)
add_library(srf::nav ALIAS srf_nav)
target_include_directories(srf_nav PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_nav PUBLIC srf::core)
target_compile_options(srf_nav PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_NAV_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_core SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_nav_tests
    tests/test_nav2.cpp
    tests/test_nav2_concurrency.cpp
    tests/test_costmap_filters.cpp
    ${SRF_ENGINE_SOURCE_DIR}/tests/test_main.cpp)
  target_include_directories(srf_nav_tests PRIVATE ${SRF_ENGINE_SOURCE_DIR}/tests)
  target_link_libraries(srf_nav_tests PRIVATE srf::nav)
  target_compile_options(srf_nav_tests PRIVATE -Wall -Wextra -Wpedantic)
  add_test(NAME srf_nav_tests COMMAND srf_nav_tests)
endif()

if(PROJECT_IS_TOP_LEVEL)
  # Standalone performance of the planners and controllers.
  add_executable(srf_nav2_bench benchmarks/nav2_bench.cpp)
  target_link_libraries(srf_nav2_bench PRIVATE srf::nav)
endif()
