#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "nav_web/json_util.hpp"
#include "nav_web/types.hpp"

namespace nav_web {

/** 已保存地图的元数据；字段与 Python 版 `/api/maps` 一致。 */
struct MapInfo {
  std::string name;
  std::string image;
  int width{0};
  int height{0};
  double resolution{0.0};
  std::array<double, 3> origin{0.0, 0.0, 0.0};
  std::uint64_t bytes{0};
  std::string modified;

  Json json() const;
};

/** 地图名校验：1-64 个中文/字母/数字/空格/`_`/`-`；非法抛 ApiError(400)。 */
std::string safe_map_name(const std::string& name);

/** 列出目录下的地图（按修改时间倒序）；目录不存在返回空。 */
std::vector<MapInfo> list_maps(const std::string& directory);

/** 预览 PNG；地图不存在抛 ApiError(404)，文件损坏抛 ApiError(400)。 */
std::string map_preview_png(const std::string& directory, const std::string& name);

/** 打包 yaml+pgm 为 deflate 压缩的 zip（libzip，ZIP64 自动）；地图不存在抛 ApiError(404)。 */
std::string download_map_zip(const std::string& directory, const std::string& name);

Json rename_map(const std::string& directory, const std::string& old_name,
                const std::string& new_name);
Json delete_map(const std::string& directory, const std::string& name);

/** 把当前在线栅格保存为 `PCD/web/<name>.yaml` + `.pgm`；空名称自动按时间生成。 */
Json save_map(const MapSnapshot& snapshot, const std::string& directory,
              const std::string& name);

}  // namespace nav_web
