#include "srf/nav/planners/planner_plugins.hpp"

#include <memory>

#include "srf/nav/planners/navfn_planner.hpp"
#include "srf/nav/planners/smac_planner_2d.hpp"
#include "srf/nav/planners/smac_planner_hybrid.hpp"
#include "srf/nav/planners/theta_star_planner.hpp"

namespace srf::nav {

PlannerRegistry builtin_planners() {
  PlannerRegistry registry;
  registry.add("nav2_navfn_planner::NavfnPlanner", [] { return std::make_unique<NavfnPlanner>(); });
  registry.add("nav2_theta_star_planner::ThetaStarPlanner", [] { return std::make_unique<ThetaStarPlanner>(); });
  registry.add("nav2_smac_planner::SmacPlanner2D", [] { return std::make_unique<SmacPlanner2D>(); });
  registry.add("nav2_smac_planner::SmacPlannerHybrid", [] { return std::make_unique<SmacPlannerHybrid>(); });
  return registry;
}

}  // namespace srf::nav
