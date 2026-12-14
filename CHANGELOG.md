# Changelog

All notable changes to this project are documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). No version has been released yet.

## [Unreleased]

### Added

- Navigation split out of [srf-engine](https://github.com/dooboostore-robotics/srf-engine) as its own repository (`srf_nav`, CMake target `srf::nav`), with its history. Header paths are unchanged (`srf/nodes/nav2/...`, `srf/nodes/navigator.hpp`, `srf/nodes/velocity_smoother.hpp`, `srf/nodes/collision_monitor.hpp`).
- Nav2-style stack: `BtNavigator`, `PlannerServer`, `ControllerServer`, `BehaviorServer`, `Costmap2DROS` (static, obstacle, inflation layers; keepout and speed filters).
- Global planner plugins (Navfn, Theta\*, Smac 2D, Smac Hybrid) and local controller plugins (Regulated Pure Pursuit, DWB, MPPI, Rotation Shim).
- Standalone driving nodes: `Navigator` (A\* + path following), `VelocitySmoother`, `CollisionMonitor`.
- Tests (`srf_nav_tests`): the stack end to end and its plugins, the costmap filters, and a concurrency stress test.
- Benchmark `srf_nav2_bench`.
