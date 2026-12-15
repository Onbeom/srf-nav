#pragma once

#include <map>
#include <string>

#include "srf_engine/msgs.hpp"
#include "srf_nav/map_srv.hpp"
#include "srf_engine/node.hpp"
#include "srf_engine/parameter.hpp"
#include "srf_engine/service.hpp"
#include "srf_engine/topic.hpp"

namespace srf_nav {

// nav2 map_server 흉내: yaml+pgm을 읽어 map 토픽(latch)으로 내고,
// map_server/load_map, map_server/unload_map 서비스를 제공한다.
class MapServerNode final : public srf_engine::Node {
 public:
  explicit MapServerNode(srf_engine::Context& context, std::string name = "map_server",
                     std::map<std::string, srf_engine::ParamValue> parameters = {});

  [[nodiscard]] srf_nav::LoadMapResponse load(const std::string& url);
  void unload();

 private:
  [[nodiscard]] std::string resolve(const std::string& url) const;
  void publish_grid(srf_engine::msgs::OccupancyGrid grid);

  srf_engine::Parameter<std::string> yaml_filename_;
  srf_engine::Parameter<std::string> topic_name_;
  srf_engine::Parameter<std::string> frame_id_;
  srf_engine::Parameter<std::string> maps_directory_;
  srf_engine::ServiceServer load_service_;
  srf_engine::ServiceServer unload_service_;
};

}  // namespace srf_nav
