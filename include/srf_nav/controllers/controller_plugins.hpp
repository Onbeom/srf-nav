#pragma once

// 편의 umbrella: 컨트롤러 플러그인은 각각 한 파일 세트를 가진다.
#include "srf_nav/controllers/controller.hpp"
#include "srf_nav/controllers/dwb_local_planner.hpp"
#include "srf_nav/controllers/mppi_controller.hpp"
#include "srf_nav/controllers/regulated_pure_pursuit_controller.hpp"

namespace srf_nav {

ControllerRegistry builtin_controllers();

}  // namespace srf_nav
