#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/action.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"
#include "srf_engine/time/timer.hpp"

#include "srf_nav/controllers/controller.hpp"
#include "srf_nav/nodes/costmap_node.hpp"

namespace srf_nav {

// nav2 controller_server 흉내: follow_path 액션으로 경로를 받아 controller_frequency마다 cmd_vel을 낸다.
// local_costmap(CostmapNode)은 별도 노드에서 받는다. 경로가 새로 오면 진행 중인 goal은 물러난다.
class ControllerServerNode final : public srf_engine::Node {
 public:
  explicit ControllerServerNode(srf_engine::Context& context, CostmapNode& local_costmap,
                            std::string name = "controller_server",
                            std::map<std::string, srf_engine::ParamValue> parameters = {},
                            ControllerRegistry registry = builtin_controllers());
  ~ControllerServerNode() override;

  ControllerServerNode(const ControllerServerNode&) = delete;
  ControllerServerNode& operator=(const ControllerServerNode&) = delete;

  [[nodiscard]] srf_nav::FollowPathResult follow_path(const srf_nav::FollowPathGoal& goal);

 private:
  struct ProgressChecker {
    // 서비스로 바꾸면 바로 (check 마다 읽는다)
    srf_engine::Parameter<double> required_movement_radius;
    srf_engine::Parameter<double> movement_time_allowance;
    srf_engine::Parameter<double> required_angle;
    std::optional<std::pair<Pose2, double>> baseline;

    void reset() { baseline.reset(); }
    [[nodiscard]] bool check(const Pose2& pose, double now);
  };

  [[nodiscard]] srf_nav::FollowPathResult run(
      const srf_nav::FollowPathGoal& goal,
      srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle);
  void on_tick();
  void on_odom(const srf_engine::msgs::Odometry& odom);
  void stop();
  void publish_command(double linear, double angular, const std::vector<Pose2>& local_plan,
                       double distance, const std::string& frame,
                       srf_engine::ServerGoalHandle<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback>* handle,
                       std::int64_t tick);
  [[nodiscard]] std::vector<Pose2> transform_path(const std::vector<Pose2>& path,
                                                  const std::string& source,
                                                  const std::string& target) const;
  [[nodiscard]] srf_nav::FollowPathResult fail(int code, const std::string& message);

  CostmapNode& costmap_;
  ControllerRegistry registry_;
  std::map<std::string, std::unique_ptr<NavControllerPlugin>> controllers_;
  srf_engine::Parameter<std::vector<std::string>> controller_plugins_;
  srf_engine::Parameter<double> controller_frequency_;
  srf_engine::Parameter<std::string> odom_topic_;
  srf_engine::Parameter<std::string> cmd_vel_topic_;
  srf_engine::Parameter<std::string> local_plan_topic_;
  srf_engine::Parameter<double> final_rotation_gain_;
  srf_engine::Parameter<double> final_rotation_speed_;
  srf_engine::Parameter<double> max_linear_accel_;
  srf_engine::Parameter<double> max_angular_accel_;
  srf_engine::Parameter<double> xy_goal_tolerance_;
  srf_engine::Parameter<double> yaw_goal_tolerance_;
  srf_engine::Parameter<double> startup_wait_;

  ProgressChecker progress_checker_;
  mutable std::mutex velocity_mutex_;
  Velocity velocity_;
  Velocity last_command_;
  std::atomic<bool> preempt_{false};
  std::mutex tick_mutex_;
  std::condition_variable tick_cv_;
  std::uint64_t tick_seq_ = 0;
  srf_engine::Subscription<srf_engine::msgs::Odometry> odom_subscription_;
  srf_engine::Subscription<srf_nav::SpeedLimit> speed_limit_subscription_;
  std::atomic<double> speed_limit_{0.0};
  std::atomic<bool> speed_limit_percentage_{false};
  srf_engine::Timer tick_timer_;
  std::unique_ptr<srf_engine::ActionServer<srf_nav::FollowPathGoal, srf_nav::FollowPathFeedback,
                               srf_nav::FollowPathResult>>
      action_;
  bool path_update_ = false;  // 지난 경로가 새 경로로 바뀌며 끝났다 → 다음 시작은 같은 목표의 경로 갱신
};

}  // namespace srf_nav
