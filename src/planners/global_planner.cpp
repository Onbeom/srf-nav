#include "srf_nav/planners/global_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>

namespace srf_nav {

bool passable(int cost, bool allow_unknown) {
  return cost < INSCRIBED_INFLATED_OBSTACLE || (cost == NO_INFORMATION && allow_unknown);
}

std::pair<Cell, Cell> endpoints(const Costmap& costmap, const Pose2& start, const Pose2& goal, double tolerance,
                                bool allow_unknown) {
  const auto s = costmap.world_to_map(start.x, start.y);
  const auto g = costmap.world_to_map(goal.x, goal.y);
  if (!s) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OUTSIDE_MAP, "시작이 지도 밖이다");
  }
  if (!g) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OUTSIDE_MAP, "목표가 지도 밖이다");
  }
  if (costmap.cost(s->first, s->second) == LETHAL_OBSTACLE) {
    throw PlannerError(srf_nav::ComputePathToPoseResult::START_OCCUPIED, "시작이 벽 안이다");
  }
  Cell goal_cell = *g;
  if (!passable(costmap.cost(goal_cell.first, goal_cell.second), allow_unknown)) {
    const int reach = static_cast<int>(tolerance / costmap.resolution);
    std::optional<std::pair<double, Cell>> best;
    for (int di = -reach; di <= reach; ++di) {
      for (int dj = -reach; dj <= reach; ++dj) {
        if (std::hypot(static_cast<double>(di), static_cast<double>(dj)) > static_cast<double>(reach)) {
          continue;
        }
        const int i = g->first + di;
        const int j = g->second + dj;
        if (i < 0 || j < 0 || i >= costmap.width || j >= costmap.height) {
          continue;
        }
        if (!passable(costmap.cost(i, j), allow_unknown)) {
          continue;
        }
        const double distance = std::hypot(static_cast<double>(di), static_cast<double>(dj));
        if (!best || distance < best->first) {
          best = std::make_pair(distance, Cell{i, j});
        }
      }
    }
    if (!best) {
      throw PlannerError(srf_nav::ComputePathToPoseResult::GOAL_OCCUPIED, "목표가 벽이고 tolerance 안에 갈 곳이 없다");
    }
    goal_cell = best->second;
  }
  return {*s, goal_cell};
}

std::function<bool(int, int)> make_passable(const Costmap& costmap, Cell start, bool allow_unknown) {
  const double reach2 = std::pow(0.3 / costmap.resolution, 2.0);
  const bool stuck = !passable(costmap.cost(start.first, start.second), allow_unknown);
  return [&costmap, start, allow_unknown, reach2, stuck](int i, int j) {
    if (i < 0 || j < 0 || i >= costmap.width || j >= costmap.height) {
      return false;
    }
    const int cost = costmap.cost(i, j);
    if (passable(cost, allow_unknown)) {
      return true;
    }
    return stuck && cost != LETHAL_OBSTACLE &&
           std::pow(static_cast<double>(i - start.first), 2.0) +
                   std::pow(static_cast<double>(j - start.second), 2.0) <=
               reach2;
  };
}

double step_cost(const Costmap& costmap, Cell cell, double neutral_cost, double cost_factor) {
  const int cost = costmap.cost(cell.first, cell.second);
  return neutral_cost + cost_factor * (cost == NO_INFORMATION ? INSCRIBED_INFLATED_OBSTACLE - 1 : cost);
}

std::vector<std::pair<double, double>> to_world(const Costmap& costmap, const std::vector<Cell>& cells) {
  std::vector<std::pair<double, double>> result;
  result.reserve(cells.size());
  for (const auto& cell : cells) {
    result.push_back(costmap.map_to_world(cell.first, cell.second));
  }
  return result;
}

std::vector<Cell> walk_back(const std::map<Cell, Cell>& parents, Cell end) {
  std::vector<Cell> cells{end};
  while (true) {
    auto it = parents.find(cells.back());
    if (it == parents.end()) {
      break;
    }
    cells.push_back(it->second);
  }
  std::reverse(cells.begin(), cells.end());
  return cells;
}

std::vector<Cell> line_cells_bresenham(Cell a, Cell b) {
  int x = a.first;
  int y = a.second;
  const int x1 = b.first;
  const int y1 = b.second;
  const int dx = std::abs(x1 - x);
  const int dy = -std::abs(y1 - y);
  const int sx = x < x1 ? 1 : -1;
  const int sy = y < y1 ? 1 : -1;
  int error = dx + dy;
  std::vector<Cell> cells{{x, y}};
  while (x != x1 || y != y1) {
    const int e2 = 2 * error;
    if (e2 >= dy) {
      error += dy;
      x += sx;
    }
    if (e2 <= dx) {
      error += dx;
      y += sy;
    }
    cells.emplace_back(x, y);
  }
  return cells;
}

std::vector<std::pair<double, double>> densify(const Costmap& costmap, const std::vector<Cell>& corners) {
  if (corners.empty()) {
    return {};
  }
  std::vector<std::pair<double, double>> points{costmap.map_to_world(corners.front().first, corners.front().second)};
  for (std::size_t index = 0; index + 1 < corners.size(); ++index) {
    const auto a = costmap.map_to_world(corners[index].first, corners[index].second);
    const auto b = costmap.map_to_world(corners[index + 1].first, corners[index + 1].second);
    const int n = std::max(1, static_cast<int>(std::lround(std::hypot(b.first - a.first, b.second - a.second) / costmap.resolution)));
    for (int k = 1; k <= n; ++k) {
      points.emplace_back(a.first + (b.first - a.first) * k / n, a.second + (b.second - a.second) * k / n);
    }
  }
  return points;
}

void NavPlannerPlugin::configure(srf_engine::Node& node, const std::string& name) {
  node_ = &node;
  name_ = name;
}

void PlannerRegistry::add(const std::string& name, PlannerFactory factory) { factories_[name] = std::move(factory); }

std::unique_ptr<NavPlannerPlugin> PlannerRegistry::create(const std::string& name) const {
  auto it = factories_.find(name);
  return it == factories_.end() ? nullptr : it->second();
}

bool PlannerRegistry::contains(const std::string& name) const { return factories_.count(name) != 0; }

std::vector<std::string> PlannerRegistry::names() const {
  std::vector<std::string> result;
  for (const auto& [name, factory] : factories_) {
    (void)factory;
    result.push_back(name);
  }
  return result;
}

}  // namespace srf_nav
