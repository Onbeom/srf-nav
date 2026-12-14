# Viewer plugins (Qt · web). Each library is built only where its srf-viz target and srf::nav exist, so this folder
# can be added from srf-nav's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-nav>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
if(TARGET srf::viz AND TARGET srf::nav AND NOT TARGET srf_nav_viz_qt)
  add_library(srf_nav_viz_qt STATIC qt/navigation_plugin.cpp qt/slam_plugin.cpp)
  add_library(srf::nav_viz_qt ALIAS srf_nav_viz_qt)
  set_target_properties(srf_nav_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_nav_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_nav_viz_qt PUBLIC srf::viz srf::nav)
  target_compile_options(srf_nav_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf::viz_web AND TARGET srf::nav AND NOT TARGET srf_nav_viz_web)
  add_library(srf_nav_viz_web STATIC web/srf_nav_web_plugins.cpp)
  add_library(srf::nav_viz_web ALIAS srf_nav_viz_web)
  target_include_directories(srf_nav_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(srf_nav_viz_web PUBLIC srf::viz_web srf::nav)
  target_compile_definitions(srf_nav_viz_web PRIVATE SRF_NAV_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
  target_compile_options(srf_nav_viz_web PRIVATE -Wall -Wextra -Wpedantic)
endif()
