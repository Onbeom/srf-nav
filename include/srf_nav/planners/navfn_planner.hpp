#pragma once

#include "srf_nav/planners/global_planner.hpp"

namespace srf_nav {

class NavfnPlanner final : public NavPlannerPlugin {
 public:
  void configure(srf_engine::Node& node, const std::string& name) override;
  std::vector<std::pair<double, double>> create_plan(const Costmap& costmap, const Pose2& start,
                                                     const Pose2& goal) override;
  [[nodiscard]] std::string type() const override { return "nav2_navfn_planner::NavfnPlanner"; }
  [[nodiscard]] int expanded() const { return expanded_; }

 private:
  srf_engine::Parameter<double> tolerance_;
  srf_engine::Parameter<bool> use_astar_;
  srf_engine::Parameter<bool> allow_unknown_;
  int expanded_ = 0;
};

}  // namespace srf_nav
