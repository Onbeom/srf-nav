# Viewer plugins (Qt · web). Each library is built only where its srf-viz target and srf_nav::srf_nav exist, so this folder
# can be added from srf-nav's own CMakeLists (after srf-viz) or straight from an app viewer:
#   add_subdirectory(<srf-nav>/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
# Adding it twice is safe (the targets are defined once). See README "Viewer plugins".
if(TARGET srf_viz::qt AND TARGET srf_nav::srf_nav AND NOT TARGET srf_nav_viz_qt)
  add_library(srf_nav_viz_qt STATIC qt/navigation_plugin.cpp qt/slam_plugin.cpp)
  add_library(srf_nav::viz_qt ALIAS srf_nav_viz_qt)
  set_target_properties(srf_nav_viz_qt PROPERTIES AUTOMOC ON)
  target_include_directories(srf_nav_viz_qt PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/qt)
  target_link_libraries(srf_nav_viz_qt PUBLIC srf_viz::qt srf_nav::srf_nav)
  target_compile_options(srf_nav_viz_qt PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(TARGET srf_viz::web AND TARGET srf_nav::srf_nav AND NOT TARGET srf_nav_viz_web)
  add_library(srf_nav_viz_web STATIC web/srf_nav_web_plugins.cpp)
  add_library(srf_nav::viz_web ALIAS srf_nav_viz_web)
  target_include_directories(srf_nav_viz_web PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/web)
  target_link_libraries(srf_nav_viz_web PUBLIC srf_viz::web srf_nav::srf_nav)
  target_compile_definitions(srf_nav_viz_web PRIVATE SRF_NAV_VIZ_WEB_WWW="${CMAKE_CURRENT_SOURCE_DIR}/web/www")
  target_compile_options(srf_nav_viz_web PRIVATE -Wall -Wextra -Wpedantic)
endif()
