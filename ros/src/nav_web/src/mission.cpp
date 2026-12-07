#include "nav_web/mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace nav_web {
namespace {

/** 单调时钟秒数；只用于 dwell 计时，不参与对外时间戳。 */
double now_seconds() {
  using Clock = std::chrono::steady_clock;
  return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();
}

Json waypoint_to_json(const Waypoint& waypoint) {
  Json item = Json::object();
  item["x"] = waypoint.x;
  item["y"] = waypoint.y;
  item["yaw"] = waypoint.yaw;
  item["dwell"] = waypoint.dwell;
  item["name"] = waypoint.name;
  return item;
}

/** 可被 stopping_ 打断的 sleep，避免析构时等待完整的轮询周期。 */
void sleep_interruptible(const std::atomic<bool>& stopping, int milliseconds) {
  constexpr int kSliceMs = 10;
  for (int elapsed = 0; elapsed < milliseconds; elapsed += kSliceMs) {
    if (stopping.load()) {
      return;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(kSliceMs));
  }
}

}  // namespace

MissionRunner::MissionRunner(std::shared_ptr<MissionAdapter> adapter)
    : adapter_(std::move(adapter)) {
  if (!adapter_) {
    throw std::invalid_argument("MissionRunner 需要非空 adapter");
  }
  thread_ = std::thread(&MissionRunner::run, this);
}

MissionRunner::~MissionRunner() {
  stopping_.store(true);
  if (thread_.joinable()) {
    thread_.join();
  }
}

std::string MissionRunner::state() {
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

Json MissionRunner::snapshot() {
  std::vector<Waypoint> waypoints;
  std::size_t index = 0;
  std::string state;
  bool loop = false;
  double dwell_remaining = 0.0;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    waypoints = waypoints_;
    index = index_;
    state = state_;
    loop = loop_;
    dwell_remaining = std::max(0.0, dwell_until_ - now_seconds());
  }

  Json result = Json::object();
  result["state"] = state;
  result["index"] = index;
  result["loop"] = loop;
  result["dwell_remaining"] = dwell_remaining;

  const std::optional<Pose> pose = adapter_->robot_pose();
  if (pose && index < waypoints.size()) {
    const Waypoint& target = waypoints[index];
    result["remaining"] = std::hypot(target.x - pose->x, target.y - pose->y);
  } else {
    result["remaining"] = nullptr;
  }

  Json items = Json::array();
  for (const Waypoint& waypoint : waypoints) {
    items.push_back(waypoint_to_json(waypoint));
  }
  result["waypoints"] = std::move(items);
  return result;
}

Json MissionRunner::load(const std::vector<Waypoint>& waypoints, bool loop) {
  std::vector<Waypoint> cleaned;
  cleaned.reserve(waypoints.size());
  for (const Waypoint& waypoint : waypoints) {
    try {
      // C++ 接口拿到的已是解析后的结构；非有限值视为非法项静默跳过，
      // 对应 Python 版 load 里 `except Exception: continue` 的容错。
      if (!std::isfinite(waypoint.x) || !std::isfinite(waypoint.y) ||
          !std::isfinite(waypoint.yaw) || !std::isfinite(waypoint.dwell)) {
        continue;
      }
      cleaned.push_back(waypoint);
    } catch (const std::exception&) {
      continue;
    }
  }
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == "NAVIGATING" || state_ == "DWELLING") adapter_->cancel_goal();
    waypoints_ = std::move(cleaned);
    index_ = 0;
    loop_ = loop;
    state_ = waypoints_.empty() ? "IDLE" : "READY";
    dwell_until_ = 0.0;
    reload_goal_ = false;
  }
  return snapshot();
}

Json MissionRunner::start() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!waypoints_.empty()) {
      index_ = 0;
      state_ = "NAVIGATING";
      dwell_until_ = 0.0;
      reload_goal_ = true;
    }
  }
  return snapshot();
}

Json MissionRunner::pause() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == "NAVIGATING" || state_ == "DWELLING") {
      state_ = "PAUSED";
      reload_goal_ = false;
    }
    adapter_->cancel_goal();
  }
  return snapshot();
}

Json MissionRunner::resume() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == "PAUSED") {
      state_ = "NAVIGATING";
      reload_goal_ = true;
    }
  }
  return snapshot();
}

Json MissionRunner::skip() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!waypoints_.empty()) {
      ++index_;
      dwell_until_ = 0.0;
      if (index_ >= waypoints_.size()) {
        index_ = loop_ ? 0 : waypoints_.size();
        state_ = loop_ ? "NAVIGATING" : "DONE";
      } else {
        state_ = "NAVIGATING";
      }
      reload_goal_ = state_ == "NAVIGATING";
    }
    adapter_->cancel_goal();
  }
  return snapshot();
}

Json MissionRunner::cancel() {
  {
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = "IDLE";
    index_ = 0;
    reload_goal_ = false;
    adapter_->cancel_goal();
  }
  return snapshot();
}

void MissionRunner::run() {
  while (!stopping_.load()) {
    sleep_interruptible(stopping_, 200);  // 与 Python 一致：200ms 轮询
    if (stopping_.load()) {
      break;
    }
    try {
      tick();
    } catch (...) {
      // publish_goal/robot_pose 在非导航模式或 TF 缺失时都可能抛异常，
      // 与 Python `_run` 一致：吞掉并放慢节奏，绝不让线程死掉。
      sleep_interruptible(stopping_, 300);
    }
  }
}

void MissionRunner::tick() {
  std::lock_guard<std::mutex> lock(mutex_);
  if (state_ == "DWELLING") {
    if (now_seconds() >= dwell_until_) advance_locked();
    return;
  }
  if (state_ != "NAVIGATING" || index_ >= waypoints_.size()) {
    return;
  }

  const Waypoint& target = waypoints_[index_];
  if (reload_goal_) {
    adapter_->publish_goal(target.x, target.y, target.yaw);
    reload_goal_ = false;
  }

  if (adapter_->goal_reached()) {
    if (target.dwell > 0.0) {
      state_ = "DWELLING";
      dwell_until_ = now_seconds() + target.dwell;
    } else {
      advance_locked();
    }
  }
}

void MissionRunner::advance_locked() {
  ++index_;
  dwell_until_ = 0.0;
  if (index_ >= waypoints_.size()) {
    if (loop_ && !waypoints_.empty()) {
      index_ = 0;
      state_ = "NAVIGATING";
      reload_goal_ = true;
    } else {
      index_ = waypoints_.size();
      state_ = "DONE";
      reload_goal_ = false;
    }
  } else {
    state_ = "NAVIGATING";
    reload_goal_ = true;
  }
}

}  // namespace nav_web
