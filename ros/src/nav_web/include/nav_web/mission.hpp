#pragma once

#include <atomic>
#include <cstddef>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "nav_web/json_util.hpp"
#include "nav_web/types.hpp"

namespace nav_web {

/** 任务运行器对导航层的依赖，便于单测用假实现。 */
class MissionAdapter {
public:
  virtual ~MissionAdapter() = default;
  virtual void publish_goal(double x, double y, double yaw) = 0;
  virtual void cancel_goal() = 0;
  virtual bool goal_reached() = 0;
  virtual std::optional<Pose> robot_pose() = 0;
};

/** 航点任务状态机，等待本次目标的局部规划完成回执。 */
class MissionRunner {
public:
  explicit MissionRunner(std::shared_ptr<MissionAdapter> adapter);
  ~MissionRunner();

  MissionRunner(const MissionRunner&) = delete;
  MissionRunner& operator=(const MissionRunner&) = delete;

  Json snapshot();
  Json load(const std::vector<Waypoint>& waypoints, bool loop);
  Json start();
  Json pause();
  Json resume();
  Json skip();
  Json cancel();

  std::string state();

private:
  void run();
  void tick();
  void advance_locked();

  std::shared_ptr<MissionAdapter> adapter_;
  std::mutex mutex_;
  std::vector<Waypoint> waypoints_;
  std::size_t index_{0};
  std::string state_{"IDLE"};
  bool loop_{false};
  double dwell_until_{0.0};
  bool reload_goal_{false};
  std::atomic<bool> stopping_{false};
  std::thread thread_;

};

}  // namespace nav_web
