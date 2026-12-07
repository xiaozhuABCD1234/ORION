#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "nav_web/json_util.hpp"

namespace nav_web {

/** Recorder 子进程句柄的内部类型（定义在 recorder.cpp，避免头文件引入 Boost.Process）。 */
struct RecorderChild;

/** 用 `ros2 bag record` 子进程录包，状态里带磁盘剩余空间。 */
class Recorder {
public:
  static std::vector<std::string> default_topics();

  explicit Recorder(std::string root, std::vector<std::string> topics = default_topics());
  ~Recorder();

  Recorder(const Recorder&) = delete;
  Recorder& operator=(const Recorder&) = delete;

  Json state();
  Json start();
  Json stop();

private:
  std::mutex mutex_;
  std::string root_;
  std::vector<std::string> topics_;
  std::unique_ptr<RecorderChild> child_;  // guarded by mutex_
  std::string path_;                      // guarded by mutex_
  bool stopping_{false};                  // guarded by mutex_
};

}  // namespace nav_web
