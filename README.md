# srf-nav

Navigation for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a **Nav2-style stack** (costmaps, global planners, local controllers, recovery behaviors and a behavior-tree navigator) and the standalone **driving nodes** that sit around it (a lightweight A\* navigator, a velocity smoother and a collision monitor).

It uses the same action names, messages and plugin names as ROS 2 Nav2. The messages themselves (`srf/msgs/nav2_msgs.hpp`) live in [srf-engine](https://github.com/dooboostore-robotics/srf-engine), so viewers and remote peers can talk to these nodes without linking this library.

## Nodes

| Node (class) | Default name | What it does | Doc |
|---|---|---|---|
| `srf::nodes::nav2::BtNavigator` | `bt_navigator` | Takes `navigate_to_pose` / `navigate_through_poses` and runs plan → follow → recover → replan | [bt_navigator.md](docs/nav2/bt_navigator.md) |
| `srf::nodes::nav2::PlannerServer` | `planner_server` | `compute_path_to_pose` / `compute_path_through_poses`: a path on the global costmap (Navfn, Theta\*, Smac 2D, Smac Hybrid) | [planner_server.md](docs/nav2/planner_server.md) · [planners.md](docs/nav2/planners.md) |
| `srf::nodes::nav2::ControllerServer` | `controller_server` | `follow_path`: velocity every cycle from the local costmap (Regulated Pure Pursuit, DWB, MPPI, Rotation Shim) | [controller_server.md](docs/nav2/controller_server.md) · [controllers.md](docs/nav2/controllers.md) |
| `srf::nodes::nav2::BehaviorServer` | `behavior_server` | `spin` · `backup` · `wait` recovery behaviors | [behavior_server.md](docs/nav2/behavior_server.md) |
| `srf::nodes::nav2::Costmap2DROS` | (given) | Layers the map, lidar and map-marker zones (keepout, speed) into a per-cell cost; global and local instances | [costmap.md](docs/nav2/costmap.md) |
| `srf::nodes::Navigator` | `navigator` | Lightweight navigation in one node: A\* on `map` to `goal_pose` / `goal_poses`, then path following | [navigator.md](docs/navigator.md) |
| `srf::nodes::VelocitySmoother` | `velocity_smoother` | Limits velocity commands to max speed and acceleration; ramps to zero when input stops | [velocity_smoother.md](docs/velocity_smoother.md) |
| `srf::nodes::CollisionMonitor` | `collision_monitor` | Last safety stage: stops, slows or limits the command when lidar points enter zones around the robot | [collision_monitor.md](docs/collision_monitor.md) |

Planners and controllers are plugins (`NavPlannerPlugin`, `NavControllerPlugin`) registered by name; you can add your own ([planners.md › Writing your own](docs/nav2/planners.md#writing-your-own), [controllers.md](docs/nav2/controllers.md)).

## Actions and topics

All names are global (no node-name prefix; one nav2 stack per `Context`).

| Name | Kind | Node | Message |
|---|---|---|---|
| `navigate_to_pose` · `navigate_through_poses` | action | bt_navigator | `nav2_msgs/NavigateToPose` · `NavigateThroughPoses` |
| `compute_path_to_pose` · `compute_path_through_poses` | action | planner_server | `nav2_msgs/ComputePathToPose` · `ComputePathThroughPoses` |
| `follow_path` | action | controller_server | `nav2_msgs/FollowPath` |
| `spin` · `backup` · `wait` | action | behavior_server | `nav2_msgs/Spin` · `BackUp` · `Wait` |
| `plan` | topic (latched) | planner_server, bt_navigator, navigator | `nav_msgs/Path` |
| `local_plan` | topic | controller_server | `nav_msgs/Path` |
| `<costmap_name>/costmap` | topic (latched) | Costmap2DROS | `nav_msgs/OccupancyGrid` |
| `speed_limit` | topic (latched) | Costmap2DROS (`speed_filter`) → controller_server | `nav2_msgs/SpeedLimit` |
| `goal_status` | topic (latched) | bt_navigator | `std_msgs/String` |
| `goal_pose` · `goal_poses` → `cmd_vel_nav` | topics | navigator | `geometry_msgs/PoseStamped` · `nav_msgs/Path` → `geometry_msgs/Twist` |
| `cmd_vel_mux` → `cmd_vel_smoothed` | topics | velocity_smoother | `geometry_msgs/Twist` |
| `cmd_vel_mux` + `scan` → `cmd_vel`, `collision_status` | topics | collision_monitor | `geometry_msgs/Twist`, `sensor_msgs/LaserScan` → `geometry_msgs/Twist`, `std_msgs/String` |

A typical velocity chain: nav2 / navigator → `cmd_vel_nav` → `twist_mux` (srf-engine) → `velocity_smoother` → `collision_monitor` → `cmd_vel` → wheel controller. See [docs/nav2/README.md](docs/nav2/README.md) for the full data flow.

## Requirements

- C++20, CMake ≥ 3.25, Linux or macOS
- [srf-engine](https://github.com/dooboostore-robotics/srf-engine) (`srf::core`)

## Use it in your srf project

Add it next to srf-engine (for example as a git submodule) and pull it in after the engine:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-nav.git srf-nav
```

```cmake
add_subdirectory(../srf-engine srf_engine_build)
add_subdirectory(../srf-nav srf_nav_build)
target_link_libraries(my_robot PRIVATE srf::nav)
```

Header paths are the same as when these nodes were part of the engine:

```cpp
#include "srf/nodes/nav2/bt_navigator.hpp"
#include "srf/nodes/nav2/controller_server.hpp"
#include "srf/nodes/nav2/costmap/costmap_2d_ros.hpp"
#include "srf/nodes/nav2/planner_server.hpp"

namespace nav2 = srf::nodes::nav2;
nav2::Costmap2DROS global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}}});
nav2::Costmap2DROS local(context, "local_costmap", {{"global_frame", "odom"}, {"rolling_window", true},
                                                    {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}}});
nav2::PlannerServer planner(context, global);       // costmaps are borrowed: create them first, keep them alive longer
nav2::ControllerServer controller(context, local);
nav2::BtNavigator navigator(context);               // now send a navigate_to_pose goal
```

A complete example (parameters, behaviors, sending a goal) is in [docs/nav2/README.md › Example](docs/nav2/README.md#example-full-stack).

## Build and test on its own

```bash
cmake -S . -B build          # finds srf-engine next to this repo, or -DSRF_ENGINE_DIR=/path/to/srf-engine
cmake --build build -j
ctest --test-dir build       # srf_nav_tests
./build/srf_nav2_bench       # planner / controller performance
```

`SRF_NAV_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off. The concurrency stress test runs only with `SRF_STRESS=1`.

## Layout

```
include/srf/nodes/nav2/   bt_navigator · planner_server · controller_server · behavior_server · costmap/ · planners/ · controllers/
include/srf/nodes/        navigator.hpp · velocity_smoother.hpp · collision_monitor.hpp
src/nodes/                implementation, mirroring include/srf/nodes/
tests/                    srf_nav_tests: test_nav2.cpp · test_nav2_concurrency.cpp · test_costmap_filters.cpp
benchmarks/               nav2_bench.cpp (srf_nav2_bench)
docs/                     nav2/ (stack overview, one page per server, plugins) · navigator.md · velocity_smoother.md · collision_monitor.md
```

## Documentation

| Document | Contents |
|---|---|
| [nav2 overview](docs/nav2/README.md) | Components · data flow · one goal step by step · action and topic names · full example · choosing plugins · compared with ROS 2 Nav2 |
| [bt_navigator](docs/nav2/bt_navigator.md) · [planner_server](docs/nav2/planner_server.md) · [controller_server](docs/nav2/controller_server.md) · [behavior_server](docs/nav2/behavior_server.md) · [costmap](docs/nav2/costmap.md) | One page per node: interface, parameters, behavior, caveats |
| [Global planners](docs/nav2/planners.md) · [Local controllers](docs/nav2/controllers.md) | Built-in plugins and writing your own |
| [navigator](docs/navigator.md) · [velocity_smoother](docs/velocity_smoother.md) · [collision_monitor](docs/collision_monitor.md) | Standalone driving nodes |

## License

MIT — see [LICENSE](LICENSE).
