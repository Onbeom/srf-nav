#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>
#include <optional>
#include <stdexcept>

#include "srf_engine/action.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/tf/tf.hpp"
#include "srf_engine/tf/tf_ros.hpp"

#include "srf_nav/costmap/costmap_2d_ros.hpp"
#include "srf_nav/planners/global_planner.hpp"

namespace srf_nav {

// nav2 planner_server 흉내: compute_path_to_pose 액션을 받아 NavPlannerPlugin 플러그인으로 계획하고
// plan(nav_msgs/Path)을 latch로 낸다. costmap은 별도 Costmap2DROS 노드에서 읽는다.
class PlannerServer final : public srf_engine::Node {
 public:
  explicit PlannerServer(srf_engine::Context& context, Costmap2DROS& global_costmap,
                         std::string name = "planner_server",
                         std::map<std::string, srf_engine::ParamValue> parameters = {},
                         PlannerRegistry registry = builtin_planners());
  ~PlannerServer() override;

  PlannerServer(const PlannerServer&) = delete;
  PlannerServer& operator=(const PlannerServer&) = delete;

  [[nodiscard]] srf_nav::ComputePathToPoseResult compute_path(
      const srf_nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] srf_nav::ComputePathThroughPosesResult compute_path_through_poses(
      const srf_nav::ComputePathThroughPosesGoal& goal);
  [[nodiscard]] std::vector<std::string> planner_ids() const;

 private:
  [[nodiscard]] srf_nav::ComputePathToPoseResult plan_path(
      const srf_nav::ComputePathToPoseGoal& goal);
  [[nodiscard]] std::optional<Pose2> pose_in_frame(const srf_engine::msgs::PoseStamped& pose, const std::string& frame) const;

  Costmap2DROS& costmap_;
  PlannerRegistry registry_;
  std::map<std::string, std::unique_ptr<NavPlannerPlugin>> planners_;
  srf_engine::Parameter<std::vector<std::string>> planner_plugins_;
  srf_engine::Parameter<std::string> plan_topic_;
  srf_engine::Buffer buffer_;
  std::unique_ptr<srf_engine::TransformListener> listener_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback,
                               srf_nav::ComputePathToPoseResult>>
      action_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::ComputePathThroughPosesGoal,
                               srf_nav::ComputePathThroughPosesFeedback,
                               srf_nav::ComputePathThroughPosesResult>>
      through_action_;
};

}  // namespace srf_nav
