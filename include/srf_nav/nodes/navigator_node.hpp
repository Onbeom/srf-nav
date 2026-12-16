#pragma once

#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_tf/buffer.hpp"
#include "srf_tf/tf_topics.hpp"

namespace srf_nav {

// nav2의 planner + controller 최소 버전:
//   goal_pose / goal_poses 를 받아 지도(map) 위에서 A*로 경로를 만들고 pure pursuit으로 따라간다.
//   /initialpose로 위치를 잡은 뒤(즉 map -> base_footprint TF가 있을 때)만 움직인다.
//   cmd_vel_nav로 내보내고, twist_mux가 teleop(cmd_vel_teleop)과 우선순위를 섞는다.
class NavigatorNode final : public srf_engine::Node {
 public:
  explicit NavigatorNode(srf_engine::Context& context, std::string name = "navigator",
                     std::map<std::string, srf_engine::ParamValue> parameters = {});
  ~NavigatorNode() override;

  NavigatorNode(const NavigatorNode&) = delete;
  NavigatorNode& operator=(const NavigatorNode&) = delete;

  [[nodiscard]] bool active() const;
  [[nodiscard]] std::size_t path_size() const;

 private:
  struct Grid {
    int width = 0;
    int height = 0;
    double resolution = 0.05;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::vector<std::uint8_t> cost;  // 0 free, 1..99 inflation, 255 unknown, 254 lethal
    [[nodiscard]] bool valid() const {
      return width > 0 && height > 0 && cost.size() == static_cast<std::size_t>(width) * static_cast<std::size_t>(height);
    }
  };

  void on_map(const srf_engine::msgs::OccupancyGrid& map);
  void on_goal(const srf_engine::msgs::PoseStamped& goal);
  void on_goals(const srf_engine::msgs::Path& goals);
  void on_preview_goal(const srf_engine::msgs::PoseStamped& goal);
  void on_preview_goals(const srf_engine::msgs::Path& goals);
  void handle_goal(const srf_engine::msgs::PoseStamped& goal, bool preview);
  void handle_goals(const srf_engine::msgs::Path& goals, bool preview);
  void on_cancel(const srf_engine::msgs::Empty& message);
  void tick();

  [[nodiscard]] bool build_grid(const srf_engine::msgs::OccupancyGrid& map);
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> robot_pose() const;
  [[nodiscard]] std::optional<srf_engine::msgs::Pose2D> to_map(const srf_engine::msgs::PoseStamped& pose) const;
  [[nodiscard]] bool plan(const Grid& grid, const srf_engine::msgs::Pose2D& start, const srf_engine::msgs::Pose2D& goal,
                          std::vector<srf_engine::msgs::Pose2D>& path) const;
  [[nodiscard]] int nearest_free(const Grid& grid, int cell) const;
  void publish_plan(const std::vector<srf_engine::msgs::Pose2D>& path);
  void publish_command(double linear, double angular);
  void publish_status(const std::string& text);
  void publish_global_costmap();
  void publish_local_costmap();
  void publish_empty_costmaps();
  void stop(const std::string& status);

  srf_engine::Parameter<std::string> map_topic_;
  srf_engine::Parameter<std::string> goal_topic_;
  srf_engine::Parameter<std::string> goals_topic_;
  srf_engine::Parameter<std::string> preview_goal_topic_;
  srf_engine::Parameter<std::string> preview_goals_topic_;
  srf_engine::Parameter<std::string> cancel_topic_;
  srf_engine::Parameter<std::string> plan_topic_;
  srf_engine::Parameter<std::string> status_topic_;
  srf_engine::Parameter<std::string> cmd_vel_topic_;
  srf_engine::Parameter<std::string> global_costmap_topic_;
  srf_engine::Parameter<std::string> local_costmap_topic_;
  srf_engine::Parameter<std::string> map_frame_;
  srf_engine::Parameter<std::string> robot_frame_;
  srf_engine::Parameter<double> controller_frequency_;
  srf_engine::Parameter<double> vx_max_;
  srf_engine::Parameter<double> wz_max_;
  srf_engine::Parameter<double> lookahead_;
  srf_engine::Parameter<double> inflation_;
  srf_engine::Parameter<double> xy_tolerance_;
  srf_engine::Parameter<double> yaw_tolerance_;
  srf_engine::Parameter<double> local_costmap_size_;
  srf_engine::Parameter<double> costmap_period_;

  srf_tf::Buffer buffer_;
  std::unique_ptr<srf_tf::TransformListener> listener_;
  mutable std::mutex mutex_;
  std::optional<Grid> grid_;
  std::optional<srf_engine::msgs::OccupancyGrid> map_;  // inflation 을 서비스로 바꾸면 이걸로 grid 를 다시 만든다
  srf_engine::Timer tick_timer_;
  std::vector<srf_engine::msgs::Pose2D> path_;
  std::vector<srf_engine::msgs::Pose2D> waypoints_;
  std::vector<std::size_t> waypoint_indices_;
  std::size_t waypoint_index_ = 0;
  bool active_ = false;
  std::size_t path_index_ = 0;
  double last_costmap_ = -1e18;
  std::string last_status_;
};

}  // namespace srf_nav
