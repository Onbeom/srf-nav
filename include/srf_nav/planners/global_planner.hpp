#pragma once

#include <array>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "srf_nav/msgs.hpp"
#include "srf_engine/node.hpp"

#include "srf_nav/costmap/costmap.hpp"

namespace srf_nav {

struct Pose2 {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

using Cell = std::pair<int, int>;

struct Neighbor {
  int dx = 0;
  int dy = 0;
  double length = 1.0;
};

inline constexpr std::array<Neighbor, 8> kNeighbors{{
    {1, 0, 1.0}, {-1, 0, 1.0}, {0, 1, 1.0}, {0, -1, 1.0},
    {1, 1, 1.4142135623730951}, {1, -1, 1.4142135623730951},
    {-1, 1, 1.4142135623730951}, {-1, -1, 1.4142135623730951},
}};

struct QueueEntry {
  double priority = 0.0;
  double cost = 0.0;
  Cell cell;
  bool operator>(const QueueEntry& other) const { return priority > other.priority; }
};

class PlannerError : public std::runtime_error {
 public:
  PlannerError(int error_code, std::string message) : std::runtime_error(std::move(message)), code(error_code) {}
  int code = srf_nav::ComputePathToPoseResult::UNKNOWN;
};

bool passable(int cost, bool allow_unknown);

std::pair<Cell, Cell> endpoints(const Costmap& costmap, const Pose2& start, const Pose2& goal, double tolerance,
                                bool allow_unknown);

std::function<bool(int, int)> make_passable(const Costmap& costmap, Cell start, bool allow_unknown);

double step_cost(const Costmap& costmap, Cell cell, double neutral_cost, double cost_factor);

std::vector<std::pair<double, double>> to_world(const Costmap& costmap, const std::vector<Cell>& cells);

std::vector<Cell> walk_back(const std::map<Cell, Cell>& parents, Cell end);

std::vector<Cell> line_cells_bresenham(Cell a, Cell b);

std::vector<std::pair<double, double>> densify(const Costmap& costmap, const std::vector<Cell>& corners);

class NavPlannerPlugin {
 public:
  virtual ~NavPlannerPlugin() = default;
  virtual void configure(srf_engine::Node& node, const std::string& name);
  virtual std::vector<std::pair<double, double>> create_plan(const Costmap& costmap, const Pose2& start,
                                                              const Pose2& goal) = 0;
  [[nodiscard]] virtual std::string type() const = 0;

 protected:
  srf_engine::Node* node_ = nullptr;
  std::string name_;
};

using PlannerFactory = std::function<std::unique_ptr<NavPlannerPlugin>()>;

class PlannerRegistry {
 public:
  void add(const std::string& name, PlannerFactory factory);
  [[nodiscard]] std::unique_ptr<NavPlannerPlugin> create(const std::string& name) const;
  [[nodiscard]] bool contains(const std::string& name) const;
  [[nodiscard]] std::vector<std::string> names() const;

 private:
  std::map<std::string, PlannerFactory> factories_;
};

}  // namespace srf_nav
