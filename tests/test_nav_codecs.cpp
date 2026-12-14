// Wire codecs of the nav2 actions and map services (srf::nav::register_codecs): the bytes must not change, so an
// older peer still talks to a newer one, and goals / results survive a trip between two peers.

#include <any>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <typeinfo>
#include <vector>

#include "srf/action.hpp"
#include "srf/context.hpp"
#include "srf/nav/msgs.hpp"
#include "srf/nav/map_srv.hpp"
#include "srf/nav/codecs.hpp"
#include "srf/net/rpc.hpp"
#include "srf/util/hash.hpp"

#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace nav = srf::nav;

namespace {

srf::msgs::PoseStamped sample_pose(double x) {
  srf::msgs::PoseStamped pose;
  pose.header = srf::msgs::Header{12.5, "map"};
  pose.pose.position = {x, -2.0, 0.25};
  pose.pose.orientation = {0.0, 0.0, 0.6, 0.8};
  return pose;
}

void append(std::vector<std::uint8_t>& out, const std::vector<std::uint8_t>& bytes) {
  out.push_back(static_cast<std::uint8_t>(bytes.size()));  // keeps the payload boundaries in the digest
  out.insert(out.end(), bytes.begin(), bytes.end());
}

template <class T>
void append_value(std::vector<std::uint8_t>& out, const T& value) {
  CHECK(srf::net::rpc_type_registered(typeid(T)));
  append(out, srf::net::encode_rpc_value(typeid(T), &value));
}

void append_action(std::vector<std::uint8_t>& out, const char* action, const std::any& goal, const std::any& feedback,
                   const std::any& result) {
  const srf::net::ActionCodec* codec = srf::net::find_action_codec(action);
  CHECK(codec != nullptr);
  if (codec == nullptr) return;
  append(out, codec->encode_goal(goal));
  append(out, codec->encode_feedback(feedback));
  append(out, codec->encode_result(result));
}

// Every nav2 codec on fixed sample values.
std::vector<std::uint8_t> encode_samples() {
  std::vector<std::uint8_t> out;
  srf::msgs::Path path;
  path.header = srf::msgs::Header{3.0, "map"};
  path.poses = {sample_pose(1.0), sample_pose(2.0)};

  append_action(out, nav::NAVIGATE_TO_POSE_ACTION, nav::NavigateToPoseGoal{sample_pose(1.0), "bt.xml"},
                nav::NavigateToPoseFeedback{sample_pose(0.5), 4.0, 1.5, 2},
                nav::NavigateToPoseResult{nav::NavigateToPoseResult::TIMEOUT, "late"});
  append_action(out, nav::NAVIGATE_THROUGH_POSES_ACTION,
                nav::NavigateThroughPosesGoal{{sample_pose(1.0), sample_pose(3.0)}, ""},
                nav::NavigateThroughPosesFeedback{sample_pose(2.0), 5.0, 0.75, 1, 1},
                nav::NavigateThroughPosesResult{nav::NavigateThroughPosesResult::NONE, ""});
  append_action(out, nav::COMPUTE_PATH_TO_POSE_ACTION,
                nav::ComputePathToPoseGoal{sample_pose(4.0), sample_pose(0.0), "GridBased", true},
                nav::ComputePathToPoseFeedback{},
                nav::ComputePathToPoseResult{path, 0.02, nav::ComputePathToPoseResult::NONE, ""});
  append_action(out, nav::COMPUTE_PATH_THROUGH_POSES_ACTION,
                nav::ComputePathThroughPosesGoal{{sample_pose(4.0), sample_pose(5.0)}, sample_pose(0.0), "", false},
                nav::ComputePathThroughPosesFeedback{},
                nav::ComputePathThroughPosesResult{path, 0.03, nav::ComputePathThroughPosesResult::NO_VALID_PATH,
                                                    "blocked"});

  append_value(out, nav::LoadMapRequest{"office/map.yaml"});
  append_value(out, nav::LoadMapResponse{nav::LoadMapResponse::RESULT_MAP_DOES_NOT_EXIST});
  nav::SaveMapRequest save;
  save.map_url = "office";
  save.free_thresh = 0.25;
  save.occupied_thresh = 0.65;
  append_value(out, save);
  append_value(out, nav::SaveMapResponse{true});
  append_value(out, nav::DeleteMapRequest{"old"});
  append_value(out, nav::DeleteMapResponse{false, "in use"});
  return out;
}

}  // namespace

// The digest was taken from the codecs as they were in srf-engine, before they moved here.
SRF_TEST(nav_codecs_wire_format_is_unchanged) {
  srf::nav::register_codecs();
  srf::nav::register_codecs();  // idempotent
  const std::vector<std::uint8_t> bytes = encode_samples();
  const std::string digest = srf::hash::hex(srf::hash::sha256(
      std::string_view(reinterpret_cast<const char*>(bytes.data()), bytes.size())));
  CHECK_EQ(std::string("68ee15e9de9dc12541af2b2085c650df84ed9da60cfa687b155c465f07ebe459"), digest);
}

SRF_TEST(nav_codecs_actions_roundtrip_between_peers) {
  srf::nav::register_codecs();
  srf::Context::Options server_options;
  server_options.network.name = "nav2_action_server";
  server_options.network.host = "127.0.0.1";
  server_options.network.port = 0;
  srf::Context server(server_options);

  using NavigateServer = srf::ActionServer<nav::NavigateToPoseGoal, nav::NavigateToPoseFeedback,
                                           nav::NavigateToPoseResult>;
  NavigateServer navigate_server(
      server, nav::NAVIGATE_TO_POSE_ACTION,
      [](srf::ServerGoalHandle<nav::NavigateToPoseGoal, nav::NavigateToPoseFeedback>& handle) {
        nav::NavigateToPoseFeedback feedback;
        feedback.current_pose = handle.goal().pose;
        feedback.distance_remaining = 1.5;
        handle.publish_feedback(feedback);
        nav::NavigateToPoseResult result;
        result.error_code = nav::NavigateToPoseResult::NONE;
        return result;
      });
  using ThroughServer = srf::ActionServer<nav::NavigateThroughPosesGoal, nav::NavigateThroughPosesFeedback,
                                          nav::NavigateThroughPosesResult>;
  ThroughServer through_server(
      server, nav::NAVIGATE_THROUGH_POSES_ACTION,
      [](srf::ServerGoalHandle<nav::NavigateThroughPosesGoal, nav::NavigateThroughPosesFeedback>& handle) {
        nav::NavigateThroughPosesFeedback feedback;
        feedback.current_waypoint = static_cast<std::uint32_t>(handle.goal().poses.size() - 1);
        handle.publish_feedback(feedback);
        nav::NavigateThroughPosesResult result;
        result.error_code = nav::NavigateThroughPosesResult::NONE;
        return result;
      });

  srf::Context::Options client_options;
  client_options.network.name = "nav2_action_client";
  client_options.network.rpc_timeout_sec = 1.0;
  client_options.network.servers = {"127.0.0.1:" + std::to_string(server.peer_network()->port())};
  srf::Context client(client_options);
  srf::ActionClient<nav::NavigateToPoseGoal, nav::NavigateToPoseFeedback, nav::NavigateToPoseResult>
      navigate_client(client, nav::NAVIGATE_TO_POSE_ACTION);
  srf::ActionClient<nav::NavigateThroughPosesGoal, nav::NavigateThroughPosesFeedback,
                    nav::NavigateThroughPosesResult>
      through_client(client, nav::NAVIGATE_THROUGH_POSES_ACTION);

  std::mutex mutex;
  std::condition_variable cv;
  std::unique_lock<std::mutex> lock(mutex);
  CHECK(cv.wait_for(lock, 3s, [&] { return !client.peer_network()->peer_endpoints().empty(); }));
  std::this_thread::sleep_for(100ms);

  nav::NavigateToPoseGoal goal;
  goal.pose.header = srf::msgs::Header{1.0, "map"};
  goal.pose.pose.position = {1.0, 2.0, 0.0};
  std::atomic<double> feedback_distance{0.0};
  auto navigate = navigate_client.send_goal(goal, [&](const nav::NavigateToPoseFeedback& feedback) {
    feedback_distance.store(feedback.distance_remaining);
    cv.notify_all();
  });
  const auto navigate_result = navigate->result(3.0);
  CHECK(navigate_result.status == srf::GoalStatus::Succeeded);
  CHECK_EQ(1.5, feedback_distance.load());

  nav::NavigateThroughPosesGoal through_goal;
  through_goal.poses.push_back(goal.pose);
  srf::msgs::PoseStamped second;
  second.header = goal.pose.header;
  second.pose.position = {3.0, 4.0, 0.0};
  through_goal.poses.push_back(second);
  std::atomic<int> current_waypoint{-1};
  auto through = through_client.send_goal(through_goal, [&](const nav::NavigateThroughPosesFeedback& feedback) {
    current_waypoint.store(static_cast<int>(feedback.current_waypoint));
    cv.notify_all();
  });
  const auto through_result = through->result(3.0);
  CHECK(through_result.status == srf::GoalStatus::Succeeded);
  CHECK_EQ(1, current_waypoint.load());

  lock.unlock();
  navigate_client.shutdown();
  through_client.shutdown();
  navigate_server.shutdown();
  through_server.shutdown();
  client.shutdown();
  server.shutdown();
}
