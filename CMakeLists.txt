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

# Nav2-style stack (costmaps, planner / controller / behavior / BT navigator servers and their plugins),
# the standalone driving nodes (navigator, velocity_smoother, collision_monitor), the map nodes
# (map_server, map_saver, map_catalog), frontier exploration and the wire codecs of the nav2 messages.
add_library(srf_nav STATIC
  src/codecs.cpp
  src/collision_monitor.cpp
  src/velocity_smoother.cpp
  src/navigator.cpp
  src/behavior_server.cpp
  src/bt_navigator.cpp
  src/controllers/controller_plugins.cpp
  src/controller_server.cpp
  src/controllers/dwb_local_planner.cpp
  src/controllers/mppi_controller.cpp
  src/controllers/regulated_pure_pursuit_controller.cpp
  src/controllers/rotation_shim_controller.cpp
  src/costmap/costmap.cpp
  src/costmap/costmap_2d_ros.cpp
  src/planners/navfn_planner.cpp
  src/planners/planner_plugins.cpp
  src/planner_server.cpp
  src/planners/smac_planner_2d.cpp
  src/planners/smac_planner_hybrid.cpp
  src/planners/theta_star_planner.cpp
  src/map_server.cpp
  src/map_saver.cpp
  src/map_catalog.cpp
  src/explore/frontier_explorer.cpp
)
add_library(srf::nav ALIAS srf_nav)
target_include_directories(srf_nav PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(srf_nav PUBLIC srf::core)
# The codecs reuse srf-engine's field helpers (src/msgs/codec_util.hpp, header-only) so the bytes match the engine's.
get_target_property(_srf_nav_engine_dir srf_core SOURCE_DIR)
target_include_directories(srf_nav PRIVATE ${_srf_nav_engine_dir}/src/msgs)
target_compile_options(srf_nav PRIVATE -Wall -Wextra -Wpedantic)

if(SRF_NAV_BUILD_TESTS)
  get_target_property(SRF_ENGINE_SOURCE_DIR srf_core SOURCE_DIR)  # the engine's test framework (srf-engine/tests)
  enable_testing()
  add_executable(srf_nav_tests
    tests/test_nav2.cpp
    tests/test_nav2_concurrency.cpp
    tests/test_costmap_filters.cpp
    tests/test_nav_codecs.cpp
    tests/test_map_nodes.cpp
    tests/test_map_catalog_markers.cpp
    tests/test_explore.cpp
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

# Viewer plugins (optional): built only when the srf-viz targets exist (srf-viz added before srf-nav).
# App viewers built elsewhere add viz/ themselves — see README "Viewer plugins".
add_subdirectory(viz)
