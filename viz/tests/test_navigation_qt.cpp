// Qt 이동 패널 (offscreen, 진짜 연결 건너의 두 App): 기준 ★ 이 답하지 않아도 창이 멎지 않는다 — 그 사이 다른 로봇의 E-STOP 이 늦게 나간다. 닫을 때도 기다리지 않는다
#include <QApplication>
#include <QComboBox>
#include <QDoubleSpinBox>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <string>
#include <thread>

#include "srf_engine/context.hpp"
#include "srf_engine/msgs.hpp"
#include "srf_engine/net/net_peer.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter_rpc.hpp"
#include "srf_nav_qt_plugins.hpp"
#include "srf_viz/qt/viz_model.hpp"
#include "srf_viz/qt/viz_window.hpp"
#include "support/check.hpp"

namespace {
namespace msgs = srf_engine::msgs;
namespace rcl = msgs::rcl_interfaces;
using Clock = std::chrono::steady_clock;

double ms_since(Clock::time_point begin) { return std::chrono::duration<double, std::milli>(Clock::now() - begin).count(); }

srf_engine::Context::Options options(const char* name) {
  srf_engine::Context::Options o;
  o.name = o.network.name = name, o.network.host = "127.0.0.1", o.network.port = 0, o.network.announce = false, o.network.security = false;
  return o;
}

struct Robot {
  explicit Robot(const char* name) : context(options(name)) {
    for (const std::string server : {"planner_server", "controller_server"}) {
      node.create_service<msgs::String, msgs::String>(server + "/list_plugins", [this, name = std::string(name)](const msgs::String&) {
        wait();
        return msgs::String{R"({"current":"of )" + name + R"(","loaded":[{"id":"of )" + name + R"(","type":"a/B","description":""}],"available":[]})"};
      });
    }
    for (const std::string costmap : {"global_costmap", "local_costmap"}) {
      node.create_service<rcl::GetParametersRequest, rcl::GetParametersResponse>(costmap + "/get_parameters", [this](const rcl::GetParametersRequest&) {
        wait();
        return rcl::GetParametersResponse{{srf_engine::parameter_value_message(0.77)}};
      });
    }
    node.create_timer(0.1, [this] { node.publish("odom", msgs::Odometry{}); });
  }
  ~Robot() { silent = false; }
  void wait() {
    for (++asked; silent;) std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  std::atomic<bool> silent{false};
  std::atomic<int> asked{0};
  srf_engine::Context context;
  srf_engine::Node node{context, "arm"};
};

struct Fixture {
  Robot live{"live"}, hung{"hung"};
  srf_engine::Context viz;
  std::unique_ptr<srf_viz::qt::VizWindow> window;
  double worst = 0.0;  // 창 스레드가 한 번에 가장 오래 기다린 시간 (ms)
  Fixture() : viz([this] {
    auto o = options("viz");
    for (auto* robot : {&live, &hung}) o.network.add_server("127.0.0.1", robot->context.peer_network()->port());
    return o;
  }()), window(std::make_unique<srf_viz::qt::VizWindow>(viz)) {
    hung.silent = true;
    srf_viz::qt::VizPluginRegistry registry;
    srf_nav::viz::register_qt_plugins(registry, {"navigation"});
    window->load_plugins(registry, {"navigation"});
    window->show();
    CHECK(until([&] { return window->model().robots().size() == 2; }));
  }
  template <class Pred>
  bool until(Pred pred, int ms = 8000) {
    for (const auto begin = Clock::now(); ms_since(begin) < ms; std::this_thread::sleep_for(std::chrono::milliseconds(5))) {
      const srf_viz::testing::Waited turn;
      QApplication::processEvents();
      worst = std::max(worst, turn.ms());
      if (pred()) return true;
    }
    return false;
  }
  void look_at(const std::string& app) {
    for (const auto& name : window->model().robots()) if (name.starts_with(app)) window->model().set_focus_robot(name);
  }
  bool shows(const char* plugin) {
    for (const char* name : {"planner_server", "controller_server"})
      if (const auto* box = window->findChild<QComboBox*>(name); !box->isEnabled() || box->currentData().toString() != plugin) return false;
    return true;
  }
};
}  // namespace

TEST(qt_navigation_a_silent_reference_does_not_hold_up_the_window) {
  Fixture f;
  f.look_at("live");
  CHECK(f.until([&] { return f.shows("of live"); }));
  f.worst = 0.0;
  f.look_at("hung");
  CHECK(f.until([&] { return f.hung.asked > 0; }));
  CHECK(!f.until([&] { return f.shows("of hung"); }, 1500));
  f.look_at("live");  // 앞의 답을 기다리지 않고 새 ★ 에게 묻는다
  CHECK(f.until([&] { return f.shows("of live"); }, 2000));
  std::printf("worst %.1f ms\n", f.worst);
  CHECK(f.worst < 100.0);
  f.hung.silent = false;
  CHECK(!f.until([&] { return !f.shows("of live"); }, 1000));  // 늦게 온 앞 ★ 의 답은 버린다
}

TEST(qt_navigation_closes_while_a_call_waits) {
  Fixture f;
  f.look_at("hung");
  CHECK(f.until([&] { return f.hung.asked > 0; }));
  const auto begin = Clock::now();
  f.window.reset();
  std::printf("closed in %.1f ms\n", ms_since(begin));
  CHECK(ms_since(begin) < 1000.0);
  f.hung.silent = false;
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  QApplication::processEvents();  // 늦은 답이 없어진 창을 만지지 않는다
}

int main(int argc, char** argv) {
  setenv("LC_ALL", "C", 1);
  setenv("XDG_CONFIG_HOME", "/tmp/srf_nav_viz_qt_tests_config", 1);  // 사용자의 설정 (~/.config/srf/viz.conf) 을 안 쓴다
  setenv("QT_QPA_PLATFORM", "offscreen", 1);
  QApplication app(argc, argv);
  return srf_viz::testing::run_all(argc > 1 ? argv[1] : "") == 0 ? 0 : 1;
}
