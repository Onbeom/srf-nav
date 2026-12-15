English · [한국어](README_KO.md)

# srf-nav

Navigation for [srf](https://github.com/dooboostore-robotics/srf), the ROS 2–style C++ robotics framework: a **Nav2-style stack** (costmaps, global planners, local controllers, recovery behaviors and a behavior-tree navigator), the standalone **driving nodes** that sit around it (a lightweight A\* navigator, a velocity smoother and a collision monitor), the **map nodes** (map server, saver and catalog), **frontier exploration**, the nav2 **messages** with their wire codecs, and **viewer panels** for srf-viz.

It uses the same action names, messages and plugin names as ROS 2 Nav2. Everything is in the `srf_nav::srf_nav` namespace under `srf_nav/` — the path is the library is the namespace; class, message, action and service names stay Nav2's on purpose.

## Nodes

| Node (class) | Default name | What it does | Doc |
|---|---|---|---|
| `srf_nav::BtNavigatorNode` | `bt_navigator` | Takes `navigate_to_pose` / `navigate_through_poses` and runs plan → follow → recover → replan | [bt_navigator.md](docs/nav2/bt_navigator.md) |
| `srf_nav::PlannerServerNode` | `planner_server` | `compute_path_to_pose` / `compute_path_through_poses`: a path on the global costmap (Navfn, Theta\*, Smac 2D, Smac Hybrid) | [planner_server.md](docs/nav2/planner_server.md) · [planners.md](docs/nav2/planners.md) |
| `srf_nav::ControllerServerNode` | `controller_server` | `follow_path`: velocity every cycle from the local costmap (Regulated Pure Pursuit, DWB, MPPI, Rotation Shim) | [controller_server.md](docs/nav2/controller_server.md) · [controllers.md](docs/nav2/controllers.md) |
| `srf_nav::BehaviorServerNode` | `behavior_server` | `spin` · `backup` · `wait` recovery behaviors | [behavior_server.md](docs/nav2/behavior_server.md) |
| `srf_nav::CostmapNode` | (given) | Layers the map, lidar and map-marker zones (keepout, speed) into a per-cell cost; global and local instances | [costmap.md](docs/nav2/costmap.md) |
| `srf_nav::NavigatorNode` | `navigator` | Lightweight navigation in one node: A\* on `map` to `goal_pose` / `goal_poses`, then path following | [navigator.md](docs/navigator.md) |
| `srf_nav::VelocitySmootherNode` | `velocity_smoother` | Limits velocity commands to max speed and acceleration; ramps to zero when input stops | [velocity_smoother.md](docs/velocity_smoother.md) |
| `srf_nav::CollisionMonitorNode` | `collision_monitor` | Last safety stage: stops, slows or limits the command when lidar points enter zones around the robot | [collision_monitor.md](docs/collision_monitor.md) |
| `srf_nav::MapServerNode` | `map_server` | Serves a yaml + PGM map on the latched `map` topic; `load_map` / `unload_map` services (nav2_map_server) | [map_server.md](docs/map_server.md) |
| `srf_nav::MapSaverNode` | `map_saver` | Saves the `map` topic as yaml + PGM via `save_map` | [map_saver.md](docs/map_saver.md) |
| `srf_nav::MapCatalogNode` | `map_catalog` | Maps by name: load / save / delete / unload, SLAM mode switch, start marker, persists and restores the last map and pose | [map_catalog.md](docs/map_catalog.md) |
| `srf_nav::FrontierExplorerNode` | `explore` | `explore` action: sends `navigate_to_pose` goals to frontiers until the map is complete | [frontier_explorer.md](docs/frontier_explorer.md) |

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
| `<costmap_name>/costmap` | topic (latched) | CostmapNode | `nav_msgs/OccupancyGrid` |
| `speed_limit` | topic (latched) | CostmapNode (`speed_filter`) → controller_server | `nav2_msgs/SpeedLimit` |
| `goal_status` | topic (latched) | bt_navigator | `std_msgs/String` |
| `goal_pose` · `goal_poses` → `cmd_vel_nav` | topics | navigator | `geometry_msgs/PoseStamped` · `nav_msgs/Path` → `geometry_msgs/Twist` |
| `cmd_vel_mux` → `cmd_vel_smoothed` | topics | velocity_smoother | `geometry_msgs/Twist` |
| `cmd_vel_mux` + `scan` → `cmd_vel`, `collision_status` | topics | collision_monitor | `geometry_msgs/Twist`, `sensor_msgs/LaserScan` → `geometry_msgs/Twist`, `std_msgs/String` |
| `map_server/load_map` · `map_catalog/load_map` · `save_map` · `delete_map` | services | map_server, map_saver, map_catalog | `nav2_msgs/LoadMap` · `SaveMap` · `DeleteMap` (`srf_nav/map_srv.hpp`) |
| `explore` | action | frontier_explorer | `std_msgs/String` goal / result |

### Across processes: the wire codecs

`srf_nav::register_codecs()` (`srf_nav/codecs.hpp`) registers the codecs of the four navigate / compute-path actions and the LoadMap / SaveMap / DeleteMap services with srf-engine's peer network (`net::register_action_codec`, `net::register_rpc_codec`). Names and byte layout are those the engine used before the split, so older peers still talk to newer ones (`tests/test_nav_codecs.cpp` pins the bytes). It is idempotent; `BtNavigatorNode`, `PlannerServerNode`, the map nodes, `FrontierExplorerNode` and the viewer plugins call it themselves. Call it yourself in a process that only sends these goals or calls to another process.

A typical velocity chain: nav2 / navigator → `cmd_vel_nav` → `twist_mux` (srf-engine) → `velocity_smoother` → `collision_monitor` → `cmd_vel` → wheel controller. See [docs/nav2/README.md](docs/nav2/README.md) for the full data flow.

## Getting started

Copy the blocks in order. Each one was run as written on macOS and on clean Ubuntu 24.04 and 26.04 machines.

### 1. Prerequisites

CMake 3.25 or newer, a C++20 compiler, git and zlib (for srf-engine) — nothing else.

**macOS** — the Xcode Command Line Tools (compiler, git, zlib) and [Homebrew](https://brew.sh) for CMake:

```bash
xcode-select --install
brew install cmake
```

**Ubuntu 24.04 / 26.04**:

```bash
sudo apt update && sudo apt install -y build-essential cmake git zlib1g-dev
```

Tested with Apple Clang 21 (Xcode 27) + CMake 3.28 on macOS, GCC 13 + CMake 3.28 (Ubuntu 24.04) and GCC 15 + CMake 4.2 (Ubuntu 26.04).

### 2. Get the source

```bash
git clone https://github.com/dooboostore-robotics/srf-nav.git && cd srf-nav
```

### 3. Configure

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

The library needs [srf-engine](https://github.com/dooboostore-robotics/srf-engine). If a checkout sits next to this repo (`../srf-engine`, or `-DSRF_ENGINE_DIR=/path`) it is used; otherwise the first configure downloads it from GitHub (`-DSRF_ENGINE_GIT_TAG=main`), so it needs network access. For faster builds add `-G Ninja` (`brew install ninja` / `sudo apt install ninja-build`).

`SRF_NAV_BUILD_TESTS` (default: on when this is the top-level project, otherwise the parent's `SRF_BUILD_TESTS`) turns the tests on or off.

### 4. Build

```bash
cmake --build build -j 4
```

### 5. Test

```bash
ctest --test-dir build --output-on-failure
```

You should see `100% tests passed, 0 tests failed out of 1` (`srf_nav_tests`: the whole Nav2-style stack driving to goals, every planner and controller plugin, costmap filters, the wire codecs, the map nodes and frontier exploration). The concurrency stress test runs only with `SRF_STRESS=1`.

### 6. Try it

```bash
./build/srf_nav2_bench
```

It builds a 10 × 10 m map with walls and times each global planner and local controller on it, one line each, e.g. `Navfn (A*)  26.088 ms/op` and `MPPI  0.308 ms/op` (about 10 s in total; numbers depend on the machine). A full robot driving with this stack is in the [srf-simulator](https://github.com/dooboostore-robotics/srf-simulator#getting-started) and [srf-examples](https://github.com/dooboostore-robotics/srf-examples#getting-started).

### 7. Use it in your project

With CMake's FetchContent — nothing to clone by hand (srf-engine comes along unless your project already has `srf_engine::srf_engine`):

```cmake
cmake_minimum_required(VERSION 3.25)
project(my_robot LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 20)

include(FetchContent)
FetchContent_Declare(srf_nav GIT_REPOSITORY https://github.com/dooboostore-robotics/srf-nav.git GIT_TAG main GIT_SHALLOW TRUE)
FetchContent_MakeAvailable(srf_nav)

add_executable(my_robot main.cpp)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

Or as git submodules under `libs/` (what [srf-examples](https://github.com/dooboostore-robotics/srf-examples) does), engine first:

```bash
git submodule add https://github.com/dooboostore-robotics/srf-engine.git libs/srf-engine
git submodule add https://github.com/dooboostore-robotics/srf-nav.git libs/srf-nav
```

```cmake
add_subdirectory(libs/srf-engine)
add_subdirectory(libs/srf-nav)
target_link_libraries(my_robot PRIVATE srf_nav::srf_nav)
```

`GIT_TAG main` follows the latest commit; pin a commit hash for reproducible builds. Example code is in the next section.

### 8. Troubleshooting

- **`CMake 3.25 or higher is required`** — your CMake is too old (Ubuntu 22.04 ships 3.22). Install a newer one from [Kitware's APT repository](https://apt.kitware.com/) or with `pip install cmake`.
- **The first configure hangs or fails at `srf_engine`** — it is cloning srf-engine from GitHub. Check the network/proxy, or clone it yourself next to this repo (`git clone https://github.com/dooboostore-robotics/srf-engine.git ../srf-engine`) and configure again.
- **Strange errors after switching compilers or CMake versions** — configure into a new build directory or delete `build/`.
- **The machine slows to a crawl or the compiler gets killed during the build** — with the default Makefile generator, `-j` without a number starts every compile job at once, which is why the build commands here say `-j 4`. Raise the number if you have more cores and RAM (about 1 GB per job), or configure with `-G Ninja`, which picks a sensible number by itself.

## Use it in your srf project

Add the library to your build as in [Getting started › 7](#7-use-it-in-your-project), then create the nodes:

```cpp
#include "srf_nav/nodes/bt_navigator_node.hpp"
#include "srf_nav/nodes/controller_server_node.hpp"
#include "srf_nav/nodes/costmap_node.hpp"
#include "srf_nav/nodes/planner_server_node.hpp"

srf_nav::CostmapNode global(context, "global_costmap", {{"plugins", std::vector<std::string>{"static_layer", "inflation_layer"}}});
srf_nav::CostmapNode local(context, "local_costmap", {{"global_frame", "odom"}, {"rolling_window", true},
                                                    {"plugins", std::vector<std::string>{"obstacle_layer", "inflation_layer"}}});
srf_nav::PlannerServerNode planner(context, global);       // costmaps are borrowed: create them first, keep them alive longer
srf_nav::ControllerServerNode controller(context, local);
srf_nav::BtNavigatorNode navigator(context);               // now send a navigate_to_pose goal
```

A complete example (parameters, behaviors, sending a goal) is in [docs/nav2/README.md › Example](docs/nav2/README.md#example-full-stack).

## Viewer plugins

Panels for the [srf-viz](https://github.com/dooboostore-robotics/srf-viz) viewers, under `viz/`:

| Viewer | Library (`viz/`) | Register in the viewer's main | Plugin ids |
|---|---|---|---|
| Qt | `srf_nav::viz_qt` (`viz/qt/srf_nav_qt_plugins.hpp`) | `srf_nav::viz::register_qt_plugins(registry, options.plugins);` | `slam` (dock "SLAM / Map"), `navigation` (dock "Navigation") |
| Web | `srf_nav::viz_web` (`viz/web/srf_nav_web_plugins.hpp`) | `srf_nav::viz::register_web_plugins(registry, {"slam", "navigation", "mapeditor"});` | `slam`, `navigation`, `mapeditor` |

In the web viewer `navigation` also draws the global / local costmap, plan, local plan, the sent goal and the waypoints on the 2D and 3D views, and owns map clicks (goal, 2D Pose, waypoints: `host.addMapTool`). The plugins relay what they read (costmaps, `plan`, `local_plan`, `goal_status`, `slam_status`, `map`, `map_list`, `map_name`, `map_status`, `collision_status`).

The web plugins are `srf_viz::web::VizWebPlugin`s: `configure()` adds this repo's `viz/web/www` (`plugins/slam.js`, `navigation.js`, `mapeditor.js`) to the gateway's static folders and attaches the gateway RPCs their panels call — `nav/navigate_to_pose`, `nav/compute_path_to_pose`, `nav/navigate_through_poses`, `nav/compute_path_through_poses`, `nav/cancel` (navigation) and `map/load`, `map/save`, `map/delete`, `map/unload`, `map/slam_mode`, `map/image`, `map/image_put` (slam, mapeditor). The names and parameters are the ones srf-viz's core used to serve, so the core viewer's click-to-go and cancel (`www/app.js`) keep working once `navigation` is registered.

Each library is built only where its srf-viz target and `srf_nav::srf_nav` exist. The viewer apps are built inside the srf-viz build, so an app viewer adds `viz/` itself — adding it more than once is safe:

```cmake
add_subdirectory(<path>/srf-nav/viz ${CMAKE_CURRENT_BINARY_DIR}/srf_nav_viz)
target_link_libraries(my_viz_web PRIVATE srf_nav::viz_web)   # or srf_nav::viz_qt
```

This repo's own `CMakeLists.txt` also ends with `add_subdirectory(viz)`. Examples: srf-examples' `recycling-ws/viz/web`, `default-ws/viz/web` and `default-ws/viz/qt`.

## Layout

```
include/srf_nav/   msgs.hpp · map_srv.hpp · codecs.hpp · bt_navigator · planner_server · controller_server · behavior_server
                   navigator · velocity_smoother · collision_monitor · map_server · map_saver · map_catalog
                   costmap/ · planners/ · controllers/ · explore/
src/               implementation, mirroring include/srf_nav/
tests/             srf_nav_tests: test_nav2 · test_nav2_concurrency · test_costmap_filters · test_nav_codecs
                   test_map_nodes · test_map_catalog_markers · test_explore
benchmarks/        nav2_bench.cpp (srf_nav2_bench)
viz/               viewer plugins: qt/ web/ (+ web/www/plugins/*.js) — see "Viewer plugins"
docs/              nav2/ (stack overview, one page per server, plugins) · navigator · velocity_smoother · collision_monitor
                   map_server · map_saver · map_catalog · frontier_explorer
```

## Documentation

| Document | Contents |
|---|---|
| [nav2 overview](docs/nav2/README.md) | Components · data flow · one goal step by step · action and topic names · full example · choosing plugins · compared with ROS 2 Nav2 |
| [bt_navigator](docs/nav2/bt_navigator.md) · [planner_server](docs/nav2/planner_server.md) · [controller_server](docs/nav2/controller_server.md) · [behavior_server](docs/nav2/behavior_server.md) · [costmap](docs/nav2/costmap.md) | One page per node: interface, parameters, behavior, caveats |
| [Global planners](docs/nav2/planners.md) · [Local controllers](docs/nav2/controllers.md) | Built-in plugins and writing your own |
| [navigator](docs/navigator.md) · [velocity_smoother](docs/velocity_smoother.md) · [collision_monitor](docs/collision_monitor.md) | Standalone driving nodes |
| [map_server](docs/map_server.md) · [map_saver](docs/map_saver.md) · [map_catalog](docs/map_catalog.md) · [frontier_explorer](docs/frontier_explorer.md) | Map nodes and exploration |

## License

MIT — see [LICENSE](LICENSE).
