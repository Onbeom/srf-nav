// 지도 편집기 (viz/core/map_image.hpp): P5 파싱 · map.yaml 좌표 · 화소 <-> map 좌표.
#include <cmath>
#include <string>
#include <vector>

#include "map_image.hpp"
#include "test_framework.hpp"

using namespace srf_nav::viz;

SRF_TEST(viz_map_image_parses_pgm_with_comment) {
  const std::string head = "P5\n# 주석\n3 2\n255\n";
  std::vector<std::uint8_t> bytes(head.begin(), head.end());
  for (int i = 0; i < 6; ++i) bytes.push_back(static_cast<std::uint8_t>(i * 10));
  const auto pgm = parse_pgm(bytes);
  CHECK(pgm.has_value());
  CHECK(pgm->width == 3 && pgm->height == 2);
  CHECK(pgm->data.size() == 6 && pgm->data[5] == 50);
  CHECK(pgm_bytes(*pgm) == bytes);  // 저장하면 읽은 그대로
  bytes.pop_back();
  CHECK(!parse_pgm(bytes).has_value());  // 잘린 지도
  CHECK(!parse_pgm({'P', '2', '\n'}).has_value());
}

SRF_TEST(viz_map_image_geo_from_yaml_and_back) {
  const auto geo = MapGeo::from_yaml("image: map.pgm\nresolution: 0.1\norigin: [-1.5, 2.0, 0.0]\n");
  CHECK(std::abs(geo.res - 0.1) < 1e-9 && std::abs(geo.ox + 1.5) < 1e-9 && std::abs(geo.oy - 2.0) < 1e-9);
  double x = 0, y = 0, px = 0, py = 0;
  geo.to_world(10, 3, 4, x, y);
  geo.to_pixel(10, x, y, px, py);
  CHECK(std::abs(px - 3) < 1e-9 && std::abs(py - 4) < 1e-9);
  CHECK(MapGeo::from_yaml("").res == 0.05);  // 없으면 기본값
}
