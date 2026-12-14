#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <string>
#include <utility>
#include <vector>

#include "srf_engine/context.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/controllers/controller_plugins.hpp"
#include "srf_nav/costmap/costmap.hpp"
#include "srf_nav/planners/planner_plugins.hpp"

namespace {

constexpr int kSize = 200;
constexpr double kResolution = 0.05;

srf_engine::msgs::OccupancyGrid make_map() {
  srf_engine::msgs::OccupancyGrid grid;
  grid.header = srf_engine::msgs::Header{0.0, "map"};
  grid.info.resolution = kResolution;
  grid.info.width = kSize;
  grid.info.height = kSize;
  grid.info.origin.position = {0.0, 0.0, 0.0};
  grid.data.assign(static_cast<std::size_t>(kSize) * kSize, 0);
  const auto wall = [&](int x0, int y0, int x1, int y1) {
    for (int y = y0; y <= y1; ++y) {
      for (int x = x0; x <= x1; ++x) {
        grid.data[static_cast<std::size_t>(y) * kSize + x] = 100;
      }
    }
  };
  wall(0, 0, kSize - 1, 2);
  wall(0, kSize - 3, kSize - 1, kSize - 1);
  wall(0, 0, 2, kSize - 1);
  wall(kSize - 3, 0, kSize - 1, kSize - 1);
  for (int y = 20; y < 170; y += 30) {
    wall(20, y, 170, y + 1);
  }
  wall(100, 20, 101, 110);
  wall(100, 140, 101, 180);
  return grid;
}

template <class Function>
void measure(const std::string& label, int iterations, Function function) {
  const auto start = std::chrono::steady_clock::now();
  for (int index = 0; index < iterations; ++index) {
    function();
  }
  const double total =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
  std::printf("%-24s %8.3f ms/op  (%d ops, %.1f ms)\n", label.c_str(), total / iterations,
              iterations, total);
}

}  // namespace

int main() {
  srf_engine::Context context;
  srf_nav::Costmap costmap =
      srf_nav::Costmap::from_occupancy_grid(make_map(), false);
  srf_engine::Node node(context, "nav2_bench", {{"GridBased.use_astar", true}});
  const srf_nav::Pose2 start{0.5, 0.5, 0.0};
  const srf_nav::Pose2 goal{9.5, 9.5, 0.0};

  measure("costmap inflate", 50, [&] {
    auto copy = srf_nav::Costmap::from_occupancy_grid(make_map(), false);
    copy.inflate(0.2, 0.55, 3.0);
  });

  srf_nav::NavfnPlanner navfn;
  navfn.configure(node, "GridBased");
  navfn.create_plan(costmap, start, goal);
  measure("Navfn (A*)", 100, [&] { navfn.create_plan(costmap, start, goal); });

  srf_nav::ThetaStarPlanner theta;
  theta.configure(node, "Theta");
  theta.create_plan(costmap, start, goal);
  measure("Theta*", 50, [&] { theta.create_plan(costmap, start, goal); });

  srf_nav::SmacPlanner2D smac2d;
  smac2d.configure(node, "Smac2D");
  smac2d.create_plan(costmap, start, goal);
  measure("Smac2D", 50, [&] { smac2d.create_plan(costmap, start, goal); });

  srf_nav::SmacPlannerHybrid smac_hybrid;
  smac_hybrid.configure(node, "SmacHybrid");
  smac_hybrid.create_plan(costmap, start, goal);
  measure("SmacHybrid", 10, [&] { smac_hybrid.create_plan(costmap, start, goal); });

  const auto points = navfn.create_plan(costmap, start, goal);
  std::vector<srf_nav::Pose2> path;
  path.reserve(points.size());
  for (const auto& point : points) {
    path.push_back({point.first, point.second, 0.0});
  }

  srf_nav::RegulatedPurePursuitController rpp;
  rpp.configure(node, "FollowPath");
  measure("RPP", 2000, [&] {
    rpp.compute_velocity_commands(start, srf_nav::Velocity{}, path, costmap, 0.05);
  });

  srf_nav::DWBLocalPlanner dwb;
  dwb.configure(node, "DWB");
  measure("DWB", 100, [&] {
    dwb.compute_velocity_commands(start, srf_nav::Velocity{}, path, costmap, 0.05);
  });

  srf_nav::MPPIController mppi;
  mppi.configure(node, "MPPI");
  measure("MPPI", 100, [&] {
    mppi.compute_velocity_commands(start, srf_nav::Velocity{}, path, costmap, 0.05);
  });
  return 0;
}
