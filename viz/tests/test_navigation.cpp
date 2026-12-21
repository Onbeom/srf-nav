// 주행 기능 시험: 모델 규칙 (SLAM idle · 위치 모름) · 액션이 정말 나가는지 · 터미널 화면 시나리오
#include <atomic>
#include <chrono>
#include <thread>

#include "core/navigation_model.hpp"
#include "tui/navigation_plugin.hpp"
#include "srf_engine/action.hpp"
#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/node.hpp"
#include "srf_nav/msgs.hpp"
#include "srf_viz/core/map/layers/grid_layer.hpp"
#include "srf_viz/core/store.hpp"
#include "srf_viz/tui/app.hpp"
#include "srf_viz/tui/menus/action_item.hpp"
#include "srf_viz/tui/testing/tui_driver.hpp"
#include "test_framework.hpp"

using namespace std::chrono_literals;
namespace msgs = srf_engine::msgs;

namespace {

// 가짜 nav2: navigate_to_pose 는 받은 목표를 세고, compute_path_to_pose 는 목표까지 두 점짜리 경로를 돌려준다
class FakeNav {
 public:
  explicit FakeNav(srf_engine::Context& context)
      : drive_(context, srf_nav::NAVIGATE_TO_POSE_ACTION,
               [this](auto& handle) {
                 last_x = handle.goal().pose.pose.position.x;
                 ++goals;
                 while (!handle.is_cancel_requested() && !stop) std::this_thread::sleep_for(5ms);
                 return srf_nav::NavigateToPoseResult{};
               }),
        plan_(context, srf_nav::COMPUTE_PATH_TO_POSE_ACTION, [](auto& handle) {
          srf_nav::ComputePathToPoseResult r;
          r.path.header.frame_id = "map";
          r.path.poses.resize(2);
          r.path.poses[1] = handle.goal().goal;
          return r;
        }) {}
  ~FakeNav() { stop = true; }

  std::atomic<int> goals{0};
  std::atomic<double> last_x{0.0};
  std::atomic<bool> stop{false};

 private:
  srf_engine::ActionServer<srf_nav::NavigateToPoseGoal, srf_nav::NavigateToPoseFeedback, srf_nav::NavigateToPoseResult> drive_;
  srf_engine::ActionServer<srf_nav::ComputePathToPoseGoal, srf_nav::ComputePathToPoseFeedback, srf_nav::ComputePathToPoseResult> plan_;
};

template <class Pred>
bool until(srf_viz::tui::TuiDriver& drive, Pred pred) {
  for (int i = 0; i < 300; ++i) {
    drive.draw();
    if (pred()) return true;
    std::this_thread::sleep_for(10ms);
  }
  return false;
}

}  // namespace

SRF_TEST(navigation_screen_guards_and_sends_initialpose_goal_preview) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  FakeNav nav(context);
  std::atomic<int> initialposes{0};
  auto sub = robot.subscribe<msgs::PoseWithCovarianceStamped>("initialpose", [&](const msgs::PoseWithCovarianceStamped&) { ++initialposes; });

  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  CHECK(drive.draw().find("SLAM idle") != std::string::npos);

  drive.press("n");  // 탭 글자 = 바로 주행 탭 (가운데 지도에 포커스)
  CHECK(drive.shows("메인 › 주행"));
  drive.press("esc").press("i");  // 오른쪽으로 → 항목 키 = 바로 실행 (Enter 없이) → 초기 위치: 지도로
  CHECK(app.window().focus() == srf_viz::tui::Window::Focus::Main);
  drive.press("enter");  // SLAM idle → 안 보낸다
  CHECK(drive.shows("SLAM 이 꺼져 있어"));
  CHECK_EQ(0, initialposes.load());

  robot.publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return drive.shows("SLAM localization"); }));
  drive.press("esc").press("i").press("enter");
  CHECK(until(drive, [&] { return initialposes.load() == 1; }));

  drive.press("esc").press("v").press("enter");  // 경로만: 미리 본 경로 겹침에 들어간다
  CHECK(until(drive, [&] { return drive.shows("경로를 그렸습니다"); }));
  auto* preview = app.map().layer("preview_path");
  CHECK(preview != nullptr);
  CHECK_EQ(0, nav.goals.load());

  drive.press("esc").press("g").press("enter");  // 목표 → navigate_to_pose (g = 이 화면의 목표, 전역 지도 탭 아님)
  CHECK(until(drive, [&] { return nav.goals.load() == 1; }));
  CHECK(until(drive, [&] { return drive.shows("로 출발"); }));
  drive.press("esc").press("x");
  CHECK(until(drive, [&] { return drive.shows("멈췄습니다"); }));
}

SRF_TEST(navigation_g_is_the_goal_not_the_map_tab_and_refuses_goals_off_the_map) {
  srf_engine::Context context;
  srf_engine::Node robot(context, "robot", {{"node_diagnostics_period", 0.0}});
  FakeNav nav(context);
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  app.window().main_menu().add<srf_viz::tui::ActionItem>("g", "지도 (전역 탭)", [&app] { app.ui().toast("전역 지도 탭"); });
  app.map().add_layer<srf_viz::core::GridLayer>("map", "지도", app.store().topic<msgs::OccupancyGrid>("map", srf_engine::QOS_LATCHED));
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  msgs::OccupancyGrid grid;  // 0..2 m × 0..2 m, 다 아는 칸
  grid.header.frame_id = "map";
  grid.info.width = grid.info.height = 40;
  grid.info.resolution = 0.05;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(40 * 40, 0);
  robot.publish("map", grid, srf_engine::QOS_LATCHED);
  robot.publish("slam_status", msgs::String{"localization"}, srf_engine::QOS_LATCHED);
  CHECK(until(drive, [&] { return drive.shows("SLAM localization"); }));
  drive.press("n").press("g");  // 열자마자 g
  CHECK(!drive.shows("전역 지도 탭") && drive.shows("메인 › 주행"));
  for (int i = 0; i < 12; ++i) drive.press("left");  // 지도 밖으로 십자선을 옮겨 찍는다
  drive.press("enter");
  CHECK(until(drive, [&] { return drive.shows("지도 밖"); }));
  std::this_thread::sleep_for(50ms);
  CHECK_EQ(0, nav.goals.load());
}

SRF_TEST(navigation_waypoints_refuse_when_empty) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  drive.press("n").press("esc").press("G");
  CHECK(until(drive, [&] { return drive.shows("경유점이 없습니다"); }));
}

SRF_TEST(navigation_status_counts_waypoints_being_edited) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  app.install(std::make_unique<srf_nav::viz::NavigationTuiPlugin>());
  srf_viz::tui::TuiDriver drive(app, 120, 36);
  drive.press("n").press("esc").press("w");  // 경유점 고치기 → 지도로 (가운데 포커스면 w 는 지도 옮기기)
  drive.press("enter").press("right").press("enter");        // 아직 보내지 않은 두 점
  CHECK(drive.shows("경유점 2개"));                          // 상태도 지도 도구와 같은 점을 센다
  drive.press("backspace");
  CHECK(drive.shows("경유점 1개"));
}

SRF_TEST(navigation_state_shows_every_robot_in_all_view) {
  srf_engine::Context context;
  srf_viz::tui::App app(context, {.title = "t"});
  srf_nav::viz::NavigationModel model(app.bus(), app.store());
  auto& slam = app.store().topic<msgs::String>("slam_status", srf_engine::QOS_LATCHED);
  auto& goal = app.store().topic<msgs::String>("goal_status", srf_engine::QOS_LATCHED);
  slam.accept("robot1", msgs::String{"localization"});
  slam.accept("robot2", msgs::String{"localization"});
  slam.accept("d1", msgs::String{"mapping"});
  goal.accept("robot1", msgs::String{"active"});
  CHECK_EQ(std::string("SLAM 여러 로봇: localization 2 · mapping 1"), model.slam_text());
  CHECK(!model.all_localized());
  CHECK_EQ(std::string("목표 active"), model.goal_text());  // 목표를 낸 로봇이 하나뿐
  goal.accept("robot2", msgs::String{"failed"});
  CHECK_EQ(std::string("목표 여러 로봇: active 1 · failed 1"), model.goal_text());
  app.robots().set_focus("d1");  // 보는 로봇이 있으면 그 로봇 것만
  CHECK_EQ(std::string("SLAM mapping"), model.slam_text());
  CHECK_EQ(std::string("목표 없음"), model.goal_text());
}
