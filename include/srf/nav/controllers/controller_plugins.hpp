#pragma once

// 편의 umbrella: 컨트롤러 플러그인은 각각 한 파일 세트를 가진다.
#include "srf/nav/controllers/controller.hpp"
#include "srf/nav/controllers/dwb_local_planner.hpp"
#include "srf/nav/controllers/mppi_controller.hpp"
#include "srf/nav/controllers/regulated_pure_pursuit_controller.hpp"

namespace srf::nav {

ControllerRegistry builtin_controllers();

}  // namespace srf::nav
