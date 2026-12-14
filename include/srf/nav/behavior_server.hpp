#pragma once

#include <map>
#include <memory>
#include <mutex>
#include <string>

#include "srf/action.hpp"
#include "srf/nav/msgs.hpp"
#include "srf/node.hpp"
#include "srf/tf/tf.hpp"

#include "srf/nav/costmap/costmap_2d_ros.hpp"

namespace srf::nav {

// nav2 behavior_server 흉내: spin(제자리 회전) · backup(후진) · wait(대기).
// cmd_vel 토픽에 직접 속도를 내고 odom으로 진행을 확인한다. bt_navigator가 controller 실패 시 부른다.
// local_costmap 을 주고 거기 footprint 가 있으면 (nav2 처럼) simulate_ahead_time 앞까지 돌/물러날 자세의 몸이
// 벽에 닿는지 보고, 닿으면 멈추고 실패한다 (spin COLLISION_AHEAD, backup COLLISION).
class BehaviorServer final : public Node {
 public:
  explicit BehaviorServer(Context& context, std::string name = "behavior_server",
                          std::map<std::string, ParamValue> parameters = {});
  BehaviorServer(Context& context, Costmap2DROS& local_costmap, std::string name = "behavior_server",
                 std::map<std::string, ParamValue> parameters = {});
  ~BehaviorServer() override;

  BehaviorServer(const BehaviorServer&) = delete;
  BehaviorServer& operator=(const BehaviorServer&) = delete;

 private:
  using SpinHandle = ServerGoalHandle<nav::SpinGoal, nav::SpinFeedback>;
  using BackUpHandle = ServerGoalHandle<nav::BackUpGoal, nav::BackUpFeedback>;
  using WaitHandle = ServerGoalHandle<nav::WaitGoal, nav::WaitFeedback>;

  nav::SpinResult execute_spin(SpinHandle& handle);
  nav::BackUpResult execute_backup(BackUpHandle& handle);
  nav::WaitResult execute_wait(WaitHandle& handle);
  void on_odom(const msgs::Odometry& odom);
  void publish_velocity(double linear, double angular);
  void stop();
  [[nodiscard]] bool collision_ahead(double linear, double angular, double remaining) const;

  Parameter<std::string> cmd_vel_topic_;
  Parameter<std::string> odom_topic_;
  Parameter<double> max_ang_;
  Parameter<double> max_lin_;
  Parameter<double> simulate_ahead_time_;
  Costmap2DROS* local_costmap_ = nullptr;

  mutable std::mutex odom_mutex_;
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_yaw_ = 0.0;
  bool has_odom_ = false;

  Subscription<msgs::Odometry> odom_subscription_;
  std::unique_ptr<ActionServer<nav::SpinGoal, nav::SpinFeedback, nav::SpinResult>>
      spin_action_;
  std::unique_ptr<ActionServer<nav::BackUpGoal, nav::BackUpFeedback,
                               nav::BackUpResult>>
      backup_action_;
  std::unique_ptr<ActionServer<nav::WaitGoal, nav::WaitFeedback, nav::WaitResult>>
      wait_action_;
};

}  // namespace srf::nav
