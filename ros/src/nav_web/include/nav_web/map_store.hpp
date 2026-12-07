#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "nav_web/json_util.hpp"
#include "nav_web/types.hpp"

namespace nav_web {

/**
 * 不可变栅格快照 + 内容寻址的多分辨率分块。
 * ROS 回调只拷贝 int8 数据；金字塔与 PNG 编码在 HTTP 线程里做，不持有状态锁。
 */
class MapStore {
public:
  static constexpr int kTileSize = 512;

  void update(int width, int height, double resolution, double origin_x, double origin_y,
              const std::string& frame_id, const std::vector<std::int8_t>& data);

  Json meta() const;
  MapSnapshot snapshot() const;

  /** 多级分块清单；几何不变时复用缓存，只有内容变化的分块 key 会变。 */
  Json manifest();

  /** 分块 PNG；key 失效（地图已更新）时返回 nullopt。 */
  std::optional<std::string> tile_png(const std::string& key);

  /** 整张地图 PNG（兼容 /api/map.png）：返回 version 与字节。 */
  std::pair<std::uint64_t, std::optional<std::string>> png();

private:
  struct TileData {
    std::vector<std::int8_t> data;
    int width{0};
    int height{0};
    std::optional<std::string> png;
  };

  mutable std::mutex state_mutex_;
  std::mutex prepare_mutex_;

  MapMeta meta_;
  std::vector<std::int8_t> data_;
  int grid_width_{0};
  int grid_height_{0};

  bool has_manifest_{false};
  Json manifest_;

  std::map<std::string, TileData> tiles_;

  bool has_png_{false};
  std::uint64_t png_version_{0};
  std::string png_bytes_;
};

}  // namespace nav_web
