#include "core/navigation_model.hpp"

#include <map>
#include <stdexcept>
#include <utility>

#include "core/nav_actions.hpp"
#include "srf_engine/math.hpp"
#include "srf_engine/qos.hpp"
#include "srf_nav/codecs.hpp"
#include "srf_viz/core/bus.hpp"
#include "srf_viz/core/robots.hpp"
#include "srf_viz/core/store.hpp"

namespace srf_nav::viz {

using srf_viz::core::Pose2;
using srf_viz::core::Task;
using srf_viz::core::Unit;
namespace msgs = srf_engine::msgs;

NavigationModel::NavigationModel(srf_viz::core::Bus& bus, srf_viz::core::Store& store)
    : bus_(bus),
      slam_(store.topic<msgs::String>("slam_status", srf_engine::QOS_LATCHED)),
      goal_(store.topic<msgs::String>("goal_status", srf_engine::QOS_LATCHED)),
      preview_path_(std::make_shared<srf_viz::core::TopicSlot<msgs::Path>>("preview_path", store.dispatcher(), bus.robots())),
      actions_(std::make_shared<NavActions>(bus.node().context())) {
  register_codecs();  // nav2 액션이 peer 너머 로봇으로 간다
}

NavigationModel::~NavigationModel() = default;

std::string NavigationModel::slam_status() const {
  const auto message = slam_.latest();
  return message && !message->data.empty() ? message->data : std::string("idle");
}

std::string NavigationModel::goal_status() const {
  const auto message = goal_.latest();
  return message ? message->data : std::string();
}

std::string NavigationModel::tally(const srf_viz::core::TopicSlot<msgs::String>& slot, const std::string& empty_as) const {
  if (!bus_.robots().focus().empty()) return {};
  const auto robots = slot.robots();
  if (robots.size() < 2) return {};
  std::map<std::string, int> counts;
  for (const auto& robot : robots) {
    const auto message = slot.latest_from(robot);
    ++counts[message && !message->data.empty() ? message->data : empty_as];
  }
  std::string out;
  for (const auto& [value, n] : counts) out += (out.empty() ? "" : " · ") + value + " " + std::to_string(n);
  return out;
}

std::string NavigationModel::slam_text() const {
  const auto many = tally(slam_, "idle");
  return many.empty() ? "SLAM " + slam_status() : "SLAM 여러 로봇: " + many;
}

std::string NavigationModel::goal_text() const {
  if (const auto many = tally(goal_, "없음"); !many.empty()) return "목표 여러 로봇: " + many;
  const auto s = goal_status();
  return s.empty() ? std::string("목표 없음") : "목표 " + s;
}

bool NavigationModel::all_localized() const {
  if (!bus_.robots().focus().empty()) return localized();
  const auto robots = slam_.robots();
  if (robots.empty()) return false;
  for (const auto& robot : robots) {
    const auto message = slam_.latest_from(robot);
    if (!message || message->data != "localization") return false;
  }
  return true;
}

// shortcut: 지도 좌표 = "map" 으로 본다 (고정 좌표계가 map 이 아니면 틀린다) — fixed_frame 을 바꿔 쓰는 곳이 생기면 Frames 로 옮긴다
msgs::PoseStamped NavigationModel::stamped(Pose2 pose) const {
  msgs::PoseStamped out;
  out.header = msgs::Header{bus_.node().now(), "map"};
  out.pose.position.x = pose.x;
  out.pose.position.y = pose.y;
  out.pose.orientation = srf_engine::math::from_yaw(pose.yaw);
  return out;
}

Task<Unit> NavigationModel::refuse(std::string why) const {
  return bus_.run([why = std::move(why)]() -> Unit { throw std::runtime_error(why); });
}

std::optional<std::string> NavigationModel::set_initial_pose(Pose2 pose) {
  if (slam_status() == "idle") return "SLAM 이 꺼져 있어 초기 위치를 보내지 않았습니다 (slam_status = idle)";
  msgs::PoseWithCovarianceStamped message;
  const auto p = stamped(pose);
  message.header = p.header;
  message.pose.pose = p.pose;
  message.pose.covariance[0] = 0.25;   // x 0.5 m
  message.pose.covariance[7] = 0.25;   // y 0.5 m
  message.pose.covariance[35] = 0.0685;  // yaw 15°
  bus_.publish("initialpose", message, srf_engine::QOS_DEFAULT);
  return std::nullopt;
}

Task<Unit> NavigationModel::go(Pose2 goal) {
  if (!localized()) return refuse("위치를 아직 모릅니다 (slam_status = " + slam_status() + ") — 초기 위치부터");
  return bus_.run([actions = actions_, goal = stamped(goal), to = bus_.robots().target()] { actions->go(goal, to); });
}

Task<Unit> NavigationModel::preview(Pose2 goal) {
  return bus_.run([slot = preview_path_, actions = actions_, goal = stamped(goal), to = bus_.robots().target(), robot = bus_.robots().focus()] {
    slot->accept(robot, actions->plan(goal, to));
  });
}

Task<Unit> NavigationModel::go_waypoints() {
  if (waypoints_.empty()) return refuse("경유점이 없습니다");
  if (!localized()) return refuse("위치를 아직 모릅니다 (slam_status = " + slam_status() + ") — 초기 위치부터");
  std::vector<msgs::PoseStamped> goals;
  for (const auto& p : waypoints_) goals.push_back(stamped(p));
  return bus_.run([actions = actions_, goals = std::move(goals), to = bus_.robots().target()] { actions->go_through(goals, to); });
}

Task<Unit> NavigationModel::preview_waypoints() {
  if (waypoints_.empty()) return refuse("경유점이 없습니다");
  std::vector<msgs::PoseStamped> goals;
  for (const auto& p : waypoints_) goals.push_back(stamped(p));
  return bus_.run([slot = preview_path_, actions = actions_, goals = std::move(goals), to = bus_.robots().target(), robot = bus_.robots().focus()] {
    slot->accept(robot, actions->plan_through(goals, to));
  });
}

Task<Unit> NavigationModel::cancel() {
  return bus_.run([actions = actions_] {
    if (!actions->cancel()) throw std::runtime_error("이 viz 가 보낸 주행이 없습니다");
  });
}

}  // namespace srf_nav::viz
