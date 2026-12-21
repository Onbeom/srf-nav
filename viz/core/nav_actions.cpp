#include "core/nav_actions.hpp"

#include <stdexcept>
#include <string>

namespace srf_nav::viz {

namespace {
constexpr double kPlanTimeoutSec = 10.0;

template <class R, class Handle>
R planned(const std::shared_ptr<Handle>& handle) {
  if (!handle->accepted()) throw std::runtime_error("플래너가 받지 않았습니다");
  const auto result = handle->result(kPlanTimeoutSec);
  if (result.status == srf_engine::GoalStatus::Accepted) {
    (void)handle->cancel();
    throw std::runtime_error("플래너가 시간 안에 답하지 않았습니다");
  }
  const R* r = std::any_cast<R>(&result.result);
  if (result.status != srf_engine::GoalStatus::Succeeded || r == nullptr) {
    throw std::runtime_error(r != nullptr && !r->error_msg.empty() ? r->error_msg : std::string("경로를 찾지 못했습니다"));
  }
  return *r;
}
}  // namespace

NavActions::NavActions(srf_engine::Context& context)
    : to_pose_(context, NAVIGATE_TO_POSE_ACTION),
      through_(context, NAVIGATE_THROUGH_POSES_ACTION),
      plan_to_pose_(context, COMPUTE_PATH_TO_POSE_ACTION),
      plan_through_(context, COMPUTE_PATH_THROUGH_POSES_ACTION) {}

NavActions::~NavActions() = default;

void NavActions::go(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to) {
  auto handle = to_pose_.send_goal(NavigateToPoseGoal{goal, {}}, {}, to);
  if (!handle->accepted()) throw std::runtime_error("navigate_to_pose 가 목표를 받지 않았습니다");
  std::lock_guard<std::mutex> lock(mutex_);
  driving_ = std::move(handle);
}

void NavActions::go_through(const std::vector<srf_engine::msgs::PoseStamped>& goals, const srf_engine::net::AppFilter& to) {
  auto handle = through_.send_goal(NavigateThroughPosesGoal{goals, {}}, {}, to);
  if (!handle->accepted()) throw std::runtime_error("navigate_through_poses 가 경유점을 받지 않았습니다");
  std::lock_guard<std::mutex> lock(mutex_);
  driving_through_ = std::move(handle);
}

srf_engine::msgs::Path NavActions::plan(const srf_engine::msgs::PoseStamped& goal, const srf_engine::net::AppFilter& to) {
  ComputePathToPoseGoal request;
  request.goal = goal;
  return planned<ComputePathToPoseResult>(plan_to_pose_.send_goal(request, {}, to)).path;
}

srf_engine::msgs::Path NavActions::plan_through(const std::vector<srf_engine::msgs::PoseStamped>& goals,
                                                const srf_engine::net::AppFilter& to) {
  ComputePathThroughPosesGoal request;
  request.goals = goals;
  return planned<ComputePathThroughPosesResult>(plan_through_.send_goal(request, {}, to)).path;
}

bool NavActions::cancel() {
  decltype(driving_) one;
  decltype(driving_through_) many;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    one = std::exchange(driving_, nullptr);
    many = std::exchange(driving_through_, nullptr);
  }
  bool canceled = false;
  if (one) canceled = one->cancel() || canceled;
  if (many) canceled = many->cancel() || canceled;
  return canceled;
}

}  // namespace srf_nav::viz
