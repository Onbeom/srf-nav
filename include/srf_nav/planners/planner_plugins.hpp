#pragma once

// 편의 umbrella: 플래너 플러그인은 각각 한 파일 세트를 가진다.
#include "srf_nav/planners/global_planner.hpp"
#include "srf_nav/planners/navfn_planner.hpp"
#include "srf_nav/planners/smac_planner_2d.hpp"
#include "srf_nav/planners/smac_planner_hybrid.hpp"
#include "srf_nav/planners/theta_star_planner.hpp"

namespace srf_nav {

PlannerRegistry builtin_planners();

}  // namespace srf_nav
