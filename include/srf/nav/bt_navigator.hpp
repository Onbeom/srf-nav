#pragma once

#include <atomic>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "srf/action.hpp"
#include "srf/nav/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"
#include "srf/tf/tf_ros.hpp"

namespace srf::nav {

// nav2 bt_navigator 흉내: navigate_to_pose / navigate_through_poses 액션을 받아
// planner_server로 계획하고 controller_server로 따라가게 한다. 두 액션 모두 nav2 표준 인터페이스다.
// nav2 기본 BT(navigate_to_pose_w_replanning_and_recovery)의 흐름을 코드로 고정했다:
// replanning_period마다 다시 계획해 새 경로를 보내고, controller가 실패하면 number_of_recoveries번까지
// behavior_server(spin → backup → wait)로 회복한 뒤 다시 계획한다. 새 goal이 오면 지금 goal은 물러난다.
class BtNavigator final : public Node {
 public:
  explicit BtNavigator(Context& context, std::string name = "bt_navigator",
                       std::map<std::string, ParamValue> parameters = {});
  ~BtNavigator() override;

  BtNavigator(const BtNavigator&) = delete;
  BtNavigator& operator=(const BtNavigator&) = delete;

 private:
  using NavigateHandle = ServerGoalHandle<nav::NavigateToPoseGoal,
                                          nav::NavigateToPoseFeedback>;
  using ThroughHandle = ServerGoalHandle<nav::NavigateThroughPosesGoal,
                                         nav::NavigateThroughPosesFeedback>;
  using PlannerClient =
      ActionClient<nav::ComputePathToPoseGoal, nav::ComputePathToPoseFeedback,
                   nav::ComputePathToPoseResult>;
  using ControllerClient = ActionClient<nav::FollowPathGoal, nav::FollowPathFeedback,
                                        nav::FollowPathResult>;
  using SpinClient =
      ActionClient<nav::SpinGoal, nav::SpinFeedback, nav::SpinResult>;
  using BackUpClient =
      ActionClient<nav::BackUpGoal, nav::BackUpFeedback, nav::BackUpResult>;
  using WaitClient =
      ActionClient<nav::WaitGoal, nav::WaitFeedback, nav::WaitResult>;
  using FollowHandle = ClientGoalHandle<nav::FollowPathGoal,
                                        nav::FollowPathFeedback,
                                        nav::FollowPathResult>;

  [[nodiscard]] nav::ComputePathToPoseResult plan_segment(const msgs::PoseStamped& start,
                                                                 const msgs::PoseStamped& goal);
  [[nodiscard]] nav::ComputePathToPoseResult plan_goal(const msgs::PoseStamped& goal);
  [[nodiscard]] std::optional<msgs::Path> plan_through(const std::vector<msgs::PoseStamped>& goals);
  [[nodiscard]] nav::NavigateToPoseResult execute(NavigateHandle& handle);
  [[nodiscard]] nav::NavigateThroughPosesResult execute_through(ThroughHandle& handle);
  void recover();
  void publish_status(const std::string& text);
  void publish_empty_plan();
  [[nodiscard]] std::optional<msgs::PoseStamped> robot_pose() const;
  [[nodiscard]] nav::NavigateToPoseFeedback feedback(const msgs::PoseStamped& goal,
                                                            double began,
                                                            int recoveries) const;
  [[nodiscard]] nav::NavigateThroughPosesFeedback through_feedback(
      const msgs::PoseStamped& goal, double began, int recoveries, std::uint32_t waypoint,
      const msgs::PoseStamped& current,
      const std::optional<msgs::PoseStamped>& robot) const;
  [[nodiscard]] std::shared_ptr<FollowHandle> current_follow() const;
  void set_follow(std::shared_ptr<FollowHandle> follow);

  Parameter<double> replanning_period_;
  Parameter<std::int64_t> number_of_recoveries_;
  Parameter<bool> recovery_backup_;
  Parameter<std::string> global_frame_;
  Parameter<std::string> robot_base_frame_;
  Parameter<std::string> status_topic_;

  Buffer buffer_;
  std::unique_ptr<TransformListener> listener_;
  std::unique_ptr<PlannerClient> planner_;
  std::unique_ptr<ControllerClient> controller_;
  std::unique_ptr<SpinClient> spin_;
  std::unique_ptr<BackUpClient> backup_;
  std::unique_ptr<WaitClient> wait_;
  std::unique_ptr<ActionServer<nav::NavigateToPoseGoal, nav::NavigateToPoseFeedback,
                               nav::NavigateToPoseResult>>
      action_;
  std::unique_ptr<ActionServer<nav::NavigateThroughPosesGoal,
                               nav::NavigateThroughPosesFeedback,
                               nav::NavigateThroughPosesResult>>
      through_action_;

  std::atomic<bool> preempt_{false};
  std::atomic<bool> cancel_requested_{false};
  // navigate_to_pose와 navigate_through_poses는 BT 하나를 공유한다. 동시에 실행되지 않게 직렬화한다.
  std::mutex execute_mutex_;
  mutable std::mutex follow_mutex_;
  std::shared_ptr<FollowHandle> follow_handle_;
  mutable std::mutex status_mutex_;
  std::string last_status_;
};

}  // namespace srf::nav
