#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

namespace nav_web {

/**
 * 按 ROS 占据值渲染 8 位调色板 PNG（与 Python 版视觉一致）：
 *   -1 -> 未知(34,41,51)，0 -> 空闲(232,237,243)，1..49 -> 灰色渐变，>=50 -> 占据(16,20,26)。
 * 输入行序自下而上（ROS 栅格行 0 在底部），输出 PNG 行序自上而下（内部翻转一次）。
 */
std::string render_png(const std::int16_t* values, std::size_t width, std::size_t height);

/** int8 栅格（导航占据图）便捷重载。 */
std::string render_png_i8(const std::int8_t* values, std::size_t width, std::size_t height);

}  // namespace nav_web
