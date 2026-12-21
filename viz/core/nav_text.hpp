#pragma once

// SLAM · Navigation 독의 Qt 와 상관없는 글 규칙 (web slam.js · navigation.js 와 같다). 시험: tests/test_viz_nav_text.cpp
#include <ctime>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "srf_engine/util/json.hpp"

namespace srf_nav::viz {

// collision_status: web 은 "enabled=0|1" 을 찾는다. collision_monitor_node 는 "enabled" · "disabled | <상태>" 를 낸다 — 둘 다 읽는다. 모르면 nullopt
inline std::optional<bool> collision_enabled(const std::string& text) {
  if (const auto at = text.find("enabled="); at != std::string::npos && at + 8 < text.size() &&
                                             (text[at + 8] == '0' || text[at + 8] == '1')) {
    return text[at + 8] == '1';
  }
  if (text.rfind("disabled", 0) == 0) return false;
  if (text.rfind("enabled", 0) == 0) return true;
  return std::nullopt;
}

// web 저장 기본 이름: map_ + UTC ISO 앞 16자에서 ':' · 'T' 를 뺀 것 (map_2026-12-211530)
inline std::string default_map_name(std::time_t now) {
  std::tm utc{};
  gmtime_r(&now, &utc);
  char text[32];
  std::strftime(text, sizeof(text), "map_%Y-%m-%d%H%M", &utc);
  return text;
}

// 복사해 올 지도의 기본 이름: 원본 이름 그대로, 이 로봇에 이미 있으면 -2, -3 …
inline std::string suggest_copy_name(const std::string& name, const std::vector<std::string>& mine) {
  const auto taken = [&](const std::string& candidate) {
    for (const auto& item : mine) if (item == candidate) return true;
    return false;
  };
  std::string candidate = name;
  for (int n = 2; !name.empty() && taken(candidate); ++n) candidate = name + "-" + std::to_string(n);
  return candidate;
}

// map_ids ({이름: {origin, id}}) 에서 지도 하나의 꼬리표. 짧게 " · 1a2b3c/4d5e6f", 길게 " · origin 1a2b3c · id 4d5e6f". id 가 없으면 ""
inline std::string map_id_text(const std::string& ids_json, const std::string& name, bool long_form) {
  const auto ids = srf_engine::Json::parse(ids_json);
  if (!ids || name.empty() || !(*ids)[name].is_object()) return {};
  const auto& entry = (*ids)[name];
  const std::string id = entry["id"].as_string().substr(0, 6), origin = entry["origin"].as_string().substr(0, 6);
  if (id.empty()) return {};
  return long_form ? " · origin " + origin + " · id " + id : " · " + origin + "/" + id;
}

inline std::vector<std::string> split_lines(const std::string& text) {
  std::vector<std::string> lines;
  std::istringstream stream(text);
  for (std::string line; std::getline(stream, line);) {
    if (!line.empty()) lines.push_back(line);
  }
  return lines;
}

// 플러그인 클래스 이름 → 사람이 읽는 알고리즘 (web navigation.js 의 ALGO 표). 모르면 클래스 이름 ("nav2::X" 의 X)
inline std::string algorithm_text(const std::string& plugin) {
  const std::string name = plugin.substr(plugin.rfind(':') == std::string::npos ? 0 : plugin.rfind(':') + 1);
  static const std::pair<const char*, const char*> table[] = {
      {"NavfnPlanner", "NavFn — 격자 Dijkstra (최단 경로)"},
      {"ThetaStarPlanner", "Theta* — 격자 A* + 시야 직선 (꺾임 적음)"},
      {"SmacPlanner2D", "Smac 2D — 격자 A*"},
      {"SmacPlannerHybrid", "Smac Hybrid-A* — 회전 반경 고려 (차량형)"},
      {"RegulatedPurePursuitController", "Regulated Pure Pursuit — 경로 앞 점 추종 (곡률·장애물 감속, 큰 각도는 제자리 회전)"},
      {"MPPIController", "MPPI — 샘플 궤적 최적화 (모델 예측)"},
      {"DWBLocalPlanner", "DWB — 속도 창 탐색 (Dynamic Window)"},
      {"RotationShimController", "Rotation Shim — 먼저 제자리 회전 후 다른 제어기"},
  };
  for (const auto& [key, text] : table) {
    if (name == key) return text;
  }
  return name.empty() ? "-" : name;
}

}  // namespace srf_nav::viz
