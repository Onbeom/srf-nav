#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "srf/action.hpp"
#include "srf/context.hpp"
#include "srf/msgs.hpp"
#include "srf/msgs/nav2_msgs.hpp"
#include "srf/node.hpp"
#include "srf/nodes/nav2/behavior_server.hpp"
#include "srf/nodes/nav2/bt_navigator.hpp"
#include "srf/nodes/nav2/controller_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/nodes/nav2/planner_server.hpp"
#include "srf/qos.hpp"
#include "srf/tf/math.hpp"
#include "srf/tf/tf_ros.hpp"

#include "test_framework.hpp"

namespace {

constexpr int kMapWidth = 80;
constexpr int kMapHeight = 60;
constexpr double kMapResolution = 0.05;

srf::msgs::OccupancyGrid make_map() {
  srf::msgs::OccupancyGrid map;
  map.header = srf::msgs::Header{0.0, "map"};
  map.info.resolution = kMapResolution;
  map.info.width = kMapWidth;
  map.info.height = kMapHeight;
  map.info.origin.position = {0.0, 0.0, 0.0};
  map.data.assign(static_cast<std::size_t>(kMapWidth) * kMapHeight, 0);
  const int wall_x = static_cast<int>(1.0 / kMapResolution);
  for (int y = 0; y < kMapHeight; ++y) {
    if (y >= 18 && y < 30) {
      continue;
    }
    map.data[static_cast<std::size_t>(y) * kMapWidth + wall_x] = 100;
  }
  return map;
}

srf::msgs::LaserScan make_scan(double stamp) {
  srf::msgs::LaserScan scan;
  scan.header = srf::msgs::Header{stamp, "base_scan"};
  scan.angle_min = 0.0;
  scan.angle_max = 2.0 * 3.14159265358979323846;
  scan.angle_increment = scan.angle_max / 360.0;
  scan.range_min = 0.05;
  scan.range_max = 12.0;
  scan.ranges.assign(360, 5.0F);
  for (int i = 0; i < 360; ++i) {
    if (i % 37 == 0) {
      scan.ranges[static_cast<std::size_t>(i)] = 0.8F;
    }
  }
  return scan;
}

template <class Predicate>
bool wait_until(Predicate predicate, double seconds = 3.0) {
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(seconds));
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

srf::msgs::TransformStamped transform(const std::string& parent, const std::string& child, double x,
                                        double y, double yaw) {
  srf::msgs::TransformStamped message;
  message.header = srf::msgs::Header{1.0, parent};
  message.child_frame_id = child;
  message.transform.translation = {x, y, 0.0};
  message.transform.rotation = srf::tfmath::from_yaw(yaw);
  return message;
}

}  // namespace

// TSan/동시성 스트레스 전용. 일반 테스트에서는 SRF_STRESS가 없으면 건너뛴다.
//   SRF_STRESS=1 TSAN_OPTIONS=halt_on_error=0 ./srf_core_tests
SRF_TEST(concurrency_nav2_stack_executor_10) {
  if (std::getenv("SRF_STRESS") == nullptr) {
    return;
  }

  srf::Context::Options options;
  options.executor_threads = 10;
  srf::Context context(options);

  srf::Node sim(context, "stress_sim");
  srf::Node monitor(context, "stress_monitor");
  sim.publish("map", make_map(), srf::QOS_LATCHED);
  srf::StaticTransformBroadcaster static_tf(sim);
  static_tf.send_transform(transform("map", "odom", 0.0, 0.0, 0.0));

  srf::nodes::nav2::Costmap2DROS global(
      context, "global_costmap",
      {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}},
       {"robot_radius", 0.1},
       {"inflation_radius", 0.3},
       {"cost_scaling_factor", 3.0}});
  srf::nodes::nav2::Costmap2DROS local(
      context, "local_costmap",
      {{"global_frame", "odom"},
       {"robot_base_frame", "base_footprint"},
       {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}},
       {"rolling_window", true},
       {"width", 2.0},
       {"height", 2.0},
       {"resolution", kMapResolution},
       {"obstacle_max_range", 2.5},
       {"raytrace_max_range", 3.0}});
  srf::nodes::nav2::PlannerServer planner(context, global, "planner_server",
                                            {{"planner_plugins", std::vector<std::string>{"GridBased"}}});
  srf::nodes::nav2::ControllerServer controller(
      context, local, "controller_server",
      {{"controller_plugins", std::vector<std::string>{"FollowPath"}},
       {"cmd_vel_topic", "cmd_vel_nav"},
       {"controller_frequency", 50.0},
       {"max_linear_accel", 0.0},
       {"max_angular_accel", 0.0}});
  srf::nodes::nav2::BehaviorServer behavior(context);
  srf::nodes::nav2::BtNavigator bt(
      context, "bt_navigator",
      {{"replanning_period", 0.5}, {"number_of_recoveries", 1}});

  std::atomic<bool> stop{false};
  std::atomic<int> scans{0};
  std::atomic<int> odoms{0};
  std::atomic<int> plans{0};
  std::atomic<int> commands{0};

  monitor.subscribe<srf::msgs::Path>("plan", [&](const srf::msgs::Path&) { plans.fetch_add(1); });
  monitor.subscribe<srf::msgs::Twist>("cmd_vel_nav",
                                       [&](const srf::msgs::Twist&) { commands.fetch_add(1); });

  std::thread scan_thread([&] {
    srf::Node node(context, "stress_scan");
    while (!stop.load()) {
      node.publish("scan", make_scan(node.now()), srf::QOS_SENSOR_DATA);
      scans.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
  });
  std::thread odom_thread([&] {
    srf::Node node(context, "stress_odom");
    srf::TransformBroadcaster broadcaster(node);
    int step = 0;
    while (!stop.load()) {
      const double x = 0.3 + 0.001 * static_cast<double>(step++ % 100);
      broadcaster.send_transform(transform("odom", "base_footprint", x, 1.2, 0.0));
      odoms.fetch_add(1);
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  });

  CHECK(wait_until([&] { return global.costmap() != nullptr; }, 3.0));
  CHECK(wait_until([&] { return scans.load() > 2 && odoms.load() > 5; }, 2.0));

  srf::msgs::PoseStamped goal;
  goal.header = srf::msgs::Header{sim.now(), "map"};
  goal.pose.position = {2.5, 1.2, 0.0};
  srf::ActionClient<srf::msgs::nav2::NavigateToPoseGoal,
                      srf::msgs::nav2::NavigateToPoseFeedback,
                      srf::msgs::nav2::NavigateToPoseResult>
      nav_client(context, srf::msgs::nav2::NAVIGATE_TO_POSE_ACTION);
  const auto handle = nav_client.send_goal(srf::msgs::nav2::NavigateToPoseGoal{goal, ""});
  CHECK(handle->accepted());
  CHECK(wait_until([&] { return plans.load() > 0; }, 3.0));
  CHECK(wait_until([&] { return commands.load() > 0; }, 3.0));
  std::this_thread::sleep_for(std::chrono::milliseconds(1500));
  CHECK(scans.load() > 10);
  CHECK(odoms.load() > 20);
  (void)handle->cancel();

  stop.store(true);
  scan_thread.join();
  odom_thread.join();
  CHECK(wait_until([&] { return global.costmap() != nullptr; }, 1.0));
  context.shutdown();
}
