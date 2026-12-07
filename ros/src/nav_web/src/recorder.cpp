#include "nav_web/recorder.hpp"

// Boost.Process（v1）默认用 boost::filesystem 作路径类型；本文件只需要
// std::filesystem，定义该宏可避免为一个 PATH 查找额外引入 libboost-filesystem。
// 必须在任何 boost/process 头文件之前定义。
#define BOOST_PROCESS_USE_STD_FS 1
#include <boost/process.hpp>
#include <boost/process/group.hpp>
#include <boost/process/search_path.hpp>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <memory>
#include <string>
#include <system_error>
#include <thread>
#include <utility>
#include <vector>

#include <signal.h>
#include <unistd.h>

namespace nav_web {

/** Recorder 的子进程与进程组；group 必须先于 child 构造、晚于 child 销毁。 */
struct RecorderChild {
  boost::process::group group;
  boost::process::child process;
};

namespace {

namespace fs = std::filesystem;
namespace bp = boost::process;

constexpr double kStopTimeoutSeconds = 25.0;   // SIGINT 后等 ros2 bag 正常收尾
constexpr double kKillWaitSeconds = 5.0;       // SIGKILL 后等回收
constexpr double kDestructorTimeoutSeconds = 5.0;
constexpr double kDestructorKillWaitSeconds = 2.0;
constexpr int kPollMilliseconds = 50;

/** 本地时间戳，对齐 Python `datetime.now().strftime("%Y%m%d_%H%M%S")`。 */
std::string timestamp_now() {
  const std::time_t now = std::time(nullptr);
  std::tm broken_down{};
  localtime_r(&now, &broken_down);
  char buffer[32] = {0};
  std::strftime(buffer, sizeof(buffer), "%Y%m%d_%H%M%S", &broken_down);
  return std::string(buffer);
}

/** 非阻塞检查子进程是否仍存活；已退出则回收（等价 Python `process.poll() is None`）。 */
bool child_running(RecorderChild& child) {
  std::error_code error;
  return child.process.running(error);
}

/** 在 PATH 中查找可执行文件，等价旧实现里 execvp 的搜索行为。 */
bool resolve_executable(const std::string& name, std::string& resolved) {
  const fs::path found = bp::search_path(name);
  if (found.empty()) {
    return false;
  }
  resolved = found.string();
  return !resolved.empty();
}

/** 向子进程所在进程组发信号；进程组已失效时返回 false。 */
bool signal_process_group(RecorderChild& child, int signal_number) {
  if (!child.group.valid()) {
    return false;
  }
  return ::kill(-static_cast<pid_t>(child.group.native_handle()), signal_number) == 0;
}

/** 轮询等待子进程退出并回收；超时返回 false。 */
bool wait_for_exit(RecorderChild& child, double timeout_seconds) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_seconds);
  for (;;) {
    if (!child_running(child)) {
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kPollMilliseconds));
  }
}

/** 对整个进程组发 SIGKILL；进程组已失效时回退到单进程。 */
void kill_process_group(RecorderChild& child) {
  std::error_code error;
  child.group.terminate(error);  // killpg(SIGKILL)
  if (error) {
    child.process.terminate(error);
  }
}

enum class StopStatus { kExited, kSignalFailed, kTimeout };

/**
 * 停止子进程：先 SIGINT 让 `ros2 bag record` 收尾，超时再 SIGKILL。
 * 与旧实现一致：进程组信号失败也尝试 SIGKILL 并返回失败原因。
 */
StopStatus stop_child(RecorderChild& child, double graceful_timeout, double kill_timeout,
                      std::string& signal_error) {
  if (!signal_process_group(child, SIGINT)) {
    signal_error = std::strerror(errno);
    kill_process_group(child);
    wait_for_exit(child, kill_timeout);
    return StopStatus::kSignalFailed;
  }
  if (wait_for_exit(child, graceful_timeout)) {
    return StopStatus::kExited;
  }
  kill_process_group(child);
  wait_for_exit(child, kill_timeout);
  return StopStatus::kTimeout;
}

/** 释放已停止的子进程句柄：解除 group 的接管，避免析构时再发 SIGKILL。 */
void release_child(std::unique_ptr<RecorderChild>& child) {
  if (!child) {
    return;
  }
  child->group.detach();
  child->process.detach();
  child.reset();
}

/** 与 Python `shutil.disk_usage(root if isdir else ~).free / 1e9` 一致，保留 1 位小数。 */
double disk_free_gb(const std::string& root) {
  std::error_code error;
  fs::path target(root);
  if (!fs::is_directory(target, error)) {
    const char* home = std::getenv("HOME");
    target = (home != nullptr && *home != '\0') ? fs::path(home) : fs::path("/");
    if (!fs::is_directory(target, error)) {
      target = fs::path("/");
    }
  }
  const fs::space_info info = fs::space(target, error);
  if (error) {
    return 0.0;
  }
  const double value = static_cast<double>(info.available) / 1e9;
  return std::nearbyint(value * 10.0) / 10.0;  // Python round(x, 1) 为银行家舍入
}

}  // namespace

std::vector<std::string> Recorder::default_topics() {
  return {
      "/livox/lidar",           "/livox/imu",
      "/tf",                    "/tf_static",
      "/occupancy_map_2d/map",  "/costmap_2d/grid",
      "/planner/path",          "/planner/web_command",
      "/cmd_vel",
  };
}

Recorder::Recorder(std::string root, std::vector<std::string> topics)
    : root_(std::move(root)),
      topics_(std::move(topics)) {
  if (topics_.empty()) {
    topics_ = default_topics();
  }
}

Recorder::~Recorder() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!child_) {
    return;
  }
  if (child_running(*child_)) {
    std::string ignored;
    stop_child(*child_, kDestructorTimeoutSeconds, kDestructorKillWaitSeconds, ignored);
  }
  release_child(child_);
  path_.clear();
}

Json Recorder::state() {
  bool running = false;
  std::string path;
  std::string root;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (child_) {
      if (stopping_) {
        // 正在停止：不并发回收进程句柄，按“仍在录包”上报直到 stop() 收尾。
        running = true;
        path = path_;
      } else if (child_running(*child_)) {
        running = true;
        path = path_;
      } else {
        // 子进程自行退出：回收句柄，状态按未在录包处理。
        release_child(child_);
        path_.clear();
      }
    }
    root = root_;
  }
  Json result = Json::object();
  result["recording"] = running;
  result["bag"] = path;
  result["disk_free_gb"] = disk_free_gb(root);
  return result;
}

Json Recorder::start() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (stopping_) {
    return Json{{"ok", false}, {"message", "正在停止录包，请稍候"}};
  }
  if (child_) {
    if (child_running(*child_)) {
      return Json{{"ok", false}, {"message", "已经在录包: " + path_}};
    }
    release_child(child_);
    path_.clear();
  }

  std::error_code error;
  fs::create_directories(root_, error);
  if (error) {
    return Json{{"ok", false}, {"message", "启动录包失败: " + error.message()}};
  }
  const std::string path = (fs::path(root_) / ("web_" + timestamp_now())).string();

  std::vector<std::string> arguments = {
      "bag", "record", "-s", "mcap", "--compression-mode", "file",
      "--compression-format", "zstd", "-o", path,
  };
  arguments.insert(arguments.end(), topics_.begin(), topics_.end());

  std::string executable;
  if (!resolve_executable("ros2", executable)) {
    return Json{{"ok", false},
                {"message", "启动录包失败: " + std::string(std::strerror(ENOENT))}};
  }

  auto child = std::make_unique<RecorderChild>();
  try {
    // stdout/stderr 丢弃（等价旧实现的 /dev/null 重定向），stdin 保持继承。
    child->process = bp::child(executable, bp::args(arguments), bp::std_out > bp::null,
                               bp::std_err > bp::null, child->group);
  } catch (const bp::process_error& process_error) {
    // 启动失败（找不到可执行文件/权限不足等）：errno 文案与旧实现一致。
    return Json{{"ok", false}, {"message", "启动录包失败: " + process_error.code().message()}};
  } catch (const std::exception& other) {
    return Json{{"ok", false}, {"message", "启动录包失败: " + std::string(other.what())}};
  }

  child_ = std::move(child);
  path_ = path;
  return Json{{"ok", true}, {"message", path}};
}

Json Recorder::stop() {
  std::string path;
  RecorderChild* process = nullptr;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (stopping_) {
      return Json{{"ok", false}, {"message", "正在停止录包，请稍候"}};
    }
    if (!child_ || !child_running(*child_)) {
      release_child(child_);
      path_.clear();
      return Json{{"ok", false}, {"message", "当前没有在录包"}};
    }
    path = path_;
    stopping_ = true;
    process = child_.get();
  }

  // stopping_ 为真时 state()/start() 都不会碰进程句柄，因此等待期间不必持锁
  // （避免 25s 的收尾等待卡住 5Hz 状态推送）。
  std::string signal_error;
  const StopStatus status =
      stop_child(*process, kStopTimeoutSeconds, kKillWaitSeconds, signal_error);

  std::lock_guard<std::mutex> lock(mutex_);
  stopping_ = false;
  release_child(child_);
  path_.clear();
  if (status == StopStatus::kSignalFailed) {
    return Json{{"ok", false}, {"message", "停止录包失败: " + signal_error}};
  }
  if (status == StopStatus::kTimeout) {
    return Json{{"ok", false}, {"message", "停止录包失败: 等待录包进程退出超时"}};
  }
  return Json{{"ok", true}, {"message", path}};
}

}  // namespace nav_web
