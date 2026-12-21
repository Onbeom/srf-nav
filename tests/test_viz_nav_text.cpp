// SLAM · Navigation 독의 글 규칙 (viz/core/nav_text.hpp, web slam.js · navigation.js 와 같다).
#include <string>
#include <vector>

#include "nav_text.hpp"
#include "test_framework.hpp"

using namespace srf_nav::viz;

SRF_TEST(viz_nav_text_collision_enabled) {
  CHECK(collision_enabled("enabled") == true);
  CHECK(collision_enabled("enabled | stop: front") == true);
  CHECK(collision_enabled("disabled") == false);
  CHECK(collision_enabled("polygons=2 enabled=0") == false);  // web 꼴
  CHECK(collision_enabled("enabled=1") == true);
  CHECK(!collision_enabled("").has_value());
  CHECK(!collision_enabled("starting").has_value());
}

SRF_TEST(viz_nav_text_default_map_name_is_web_format) {
  CHECK(default_map_name(0) == "map_1970-01-010000");
  CHECK(default_map_name(1798212600) == "map_2026-12-251530");  // 2026-12-25T15:30Z
}

SRF_TEST(viz_nav_text_suggest_copy_name) {
  CHECK(suggest_copy_name("office", {}) == "office");
  CHECK(suggest_copy_name("office", {"office", "office-2"}) == "office-3");
  CHECK(suggest_copy_name("", {""}).empty());
}

SRF_TEST(viz_nav_text_map_id_text) {
  const std::string ids = R"({"office":{"origin":"abcdef123456","id":"0123456789"},"bare":{"origin":"x"}})";
  CHECK(map_id_text(ids, "office", false) == " · abcdef/012345");
  CHECK(map_id_text(ids, "office", true) == " · origin abcdef · id 012345");
  CHECK(map_id_text(ids, "bare", false).empty());
  CHECK(map_id_text(ids, "none", false).empty());
  CHECK(map_id_text("not json", "office", false).empty());
}

SRF_TEST(viz_nav_text_split_lines_and_algorithm) {
  CHECK((split_lines("a\n\nb\n") == std::vector<std::string>{"a", "b"}));
  CHECK(algorithm_text("nav2_navfn_planner::NavfnPlanner") == "NavFn — 격자 Dijkstra (최단 경로)");
  CHECK(algorithm_text("my::Custom") == "Custom");
  CHECK(algorithm_text("") == "-");
}
