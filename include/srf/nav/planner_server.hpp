#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <optional>
#include <stdexcept>

#include "srf/action.hpp"
#include "srf/nav/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

#include "srf/nav/costmap/costmap_2d_ros.hpp"
#include "srf/nav/planners/global_planner.hpp"

namespace srf::nav {

// nav2 planner_server 흉내: compute_path_to_pose 액션을 받아 NavPlannerPlugin 플러그인으로 계획하고
// plan(nav_msgs/Path)을 latch로 낸다. costmap은 별도 Costmap2DROS 노드에서 읽는다.
class PlannerServer final : public Node {
 public:
  explicit PlannerServer(Context& context, Costmap2DROS& global_costmap,
                         std::string name = "planner_server",
                         std::map<std::string, ParamValue> parameters = {},
                         PlannerRegistry registry = builtin_planners());
  ~PlannerServer() override;

  PlannerServer(const PlannerServer&) = delete;
  PlannerServer& operator=(const PlannerServer&) = delete;

  [[nodiscard]] nav::ComputePathToPoseResult compute_path(
      const nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] nav::ComputePathThroughPosesResult compute_path_through_poses(
      const nav::ComputePathThroughPosesGoal& goal);
  [[nodiscard]] std::vector<std::string> planner_ids() const;

 private:
  [[nodiscard]] nav::ComputePathToPoseResult plan_path(
      const nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] std::optional<Pose2> pose_in_frame(const msgs::PoseStamped& pose, const std::string& frame) const;

  Costmap2DROS& costmap_;
  PlannerRegistry registry_;
  std::map<std::string, std::unique_ptr<NavPlannerPlugin>> planners_;
  Parameter<std::vector<std::string>> planner_plugins_;
  Parameter<std::string> plan_topic_;
  Buffer buffer_;
  std::unique_ptr<TransformListener> listener_;
  std::unique_ptr<ActionServer<nav::ComputePathToPoseGoal, nav::ComputePathToPoseFeedback,
                               nav::ComputePathToPoseResult>>
      action_;
  std::unique_ptr<ActionServer<nav::ComputePathThroughPosesGoal,
                               nav::ComputePathThroughPosesFeedback,
                               nav::ComputePathThroughPosesResult>>
      through_action_;
};

}  // namespace srf::nav
