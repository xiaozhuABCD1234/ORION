#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "nav_web/mission.hpp"
#include "nav_web/types.hpp"

namespace {

using nav_web::MissionAdapter;
using nav_web::MissionRunner;
using nav_web::Pose;
using nav_web::Waypoint;

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/** 记录下发/取消目标，位姿可控的假导航层。 */
class FakeAdapter : public MissionAdapter {
 public:
  void publish_goal(double x, double y, double yaw) override {
    publish_count.fetch_add(1);
    std::lock_guard<std::mutex> lock(mutex_);
    last_goal_ = Pose{x, y, yaw};
    goals_.push_back(Pose{x, y, yaw});
  }

  void cancel_goal() override { cancel_count.fetch_add(1); }

  bool goal_reached() override {
    if (!acknowledge_goals.load()) return false;
    const auto pose = robot_pose();
    const auto goal = last_goal();
    return pose && goal && std::hypot(goal->x - pose->x, goal->y - pose->y) <= 0.20 &&
        std::abs(std::remainder(goal->yaw - pose->yaw, 2.0 * std::acos(-1.0))) <= 0.30;
  }

  std::optional<Pose> robot_pose() override {
    if (!pose_available.load()) {
      return std::nullopt;
    }
    Pose pose;
    pose.x = pose_x.load();
    pose.y = pose_y.load();
    pose.yaw = pose_yaw.load();
    return pose;
  }

  void set_pose(double x, double y, double yaw = 0.0) {
    pose_x.store(x);
    pose_y.store(y);
    pose_yaw.store(yaw);
    pose_available.store(true);
  }

  int publishes() const { return publish_count.load(); }
  int cancels() const { return cancel_count.load(); }

  std::optional<Pose> last_goal() {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_goal_;
  }

  std::vector<Pose> goals() {
    std::lock_guard<std::mutex> lock(mutex_);
    return goals_;
  }

  std::atomic<int> publish_count{0};
  std::atomic<int> cancel_count{0};
  std::atomic<bool> acknowledge_goals{true};
  std::atomic<bool> pose_available{true};
  std::atomic<double> pose_x{100.0};  // 默认远离所有航点，避免误判到达
  std::atomic<double> pose_y{100.0};
  std::atomic<double> pose_yaw{0.0};

 private:
  std::mutex mutex_;
  std::optional<Pose> last_goal_;
  std::vector<Pose> goals_;
};

template <typename Predicate>
bool wait_until(Predicate predicate,
                std::chrono::milliseconds timeout = std::chrono::milliseconds(1500)) {
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    if (predicate()) {
      return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  return predicate();
}

Waypoint waypoint(double x, double y, double yaw = 0.0, double dwell = 0.0,
                  std::string name = "") {
  Waypoint result;
  result.x = x;
  result.y = y;
  result.yaw = yaw;
  result.dwell = dwell;
  result.name = std::move(name);
  return result;
}

std::shared_ptr<FakeAdapter> make_adapter() { return std::make_shared<FakeAdapter>(); }

}  // namespace

TEST(mission, load_ready_and_start_navigates_with_goal) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  const nav_web::Json loaded = runner.load({waypoint(1, 2, 0.3, 0.0, "a"), waypoint(3, 4)}, false);
  EXPECT_EQ(loaded["state"].get<std::string>(), "READY");
  EXPECT_EQ(loaded["index"].get<std::size_t>(), 0U);
  EXPECT_FALSE(loaded["loop"].get<bool>());
  ASSERT_EQ(loaded["waypoints"].size(), 2U);
  EXPECT_DOUBLE_EQ(loaded["waypoints"][0]["x"].get<double>(), 1.0);
  EXPECT_DOUBLE_EQ(loaded["waypoints"][0]["yaw"].get<double>(), 0.3);
  EXPECT_EQ(loaded["waypoints"][0]["name"].get<std::string>(), "a");
  EXPECT_DOUBLE_EQ(loaded["waypoints"][1]["dwell"].get<double>(), 0.0);

  const nav_web::Json started = runner.start();
  EXPECT_EQ(started["state"].get<std::string>(), "NAVIGATING");
  ASSERT_TRUE(wait_until([&] { return adapter->publishes() >= 1; }))
      << "publish_goal 未被调用";
  EXPECT_EQ(runner.state(), "NAVIGATING");
  const std::optional<Pose> goal = adapter->last_goal();
  ASSERT_TRUE(goal.has_value());
  EXPECT_DOUBLE_EQ(goal->x, 1.0);
  EXPECT_DOUBLE_EQ(goal->y, 2.0);
  EXPECT_DOUBLE_EQ(goal->yaw, 0.3);
}

TEST(mission, arrival_advances_then_finishes_done) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  adapter->set_pose(0, 0);  // 起始就在第一个航点上
  runner.load({waypoint(0, 0), waypoint(5, 5)}, false);
  runner.start();
  ASSERT_TRUE(wait_until([&] {
    const nav_web::Json snapshot = runner.snapshot();
    return snapshot["index"].get<std::size_t>() == 1 &&
           snapshot["state"].get<std::string>() == "NAVIGATING";
  })) << runner.snapshot().dump();
  EXPECT_GE(adapter->publishes(), 1);

  adapter->set_pose(5, 5);  // 到达第二个航点
  ASSERT_TRUE(wait_until([&] {
    return runner.snapshot()["state"].get<std::string>() == "DONE";
  })) << runner.snapshot().dump();
  const nav_web::Json done = runner.snapshot();
  EXPECT_EQ(done["index"].get<std::size_t>(), 2U);
  EXPECT_GE(adapter->publishes(), 2);

  // DONE 之后 reload_goal=false：换位姿也不会重复下发目标。
  const int publishes_at_done = adapter->publishes();
  adapter->set_pose(0, 0);
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  EXPECT_EQ(adapter->publishes(), publishes_at_done);
  EXPECT_EQ(runner.snapshot()["state"].get<std::string>(), "DONE");
}

TEST(mission, waits_for_goal_result_even_at_the_requested_pose) {
  auto adapter = make_adapter();
  adapter->acknowledge_goals = false;
  adapter->set_pose(0, 0, 1.0);
  MissionRunner runner(adapter);
  runner.load({waypoint(0, 0, 1.0)}, false);
  runner.start();
  ASSERT_TRUE(wait_until([&] { return adapter->publishes() == 1; }));
  EXPECT_EQ(runner.state(), "NAVIGATING");
  adapter->acknowledge_goals = true;
  ASSERT_TRUE(wait_until([&] { return runner.state() == "DONE"; }));
}

TEST(mission, dwell_holds_then_advances) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  adapter->set_pose(0, 0);
  runner.load({waypoint(0, 0, 0.0, 0.4)}, false);
  runner.start();
  ASSERT_TRUE(wait_until([&] {
    return runner.snapshot()["state"].get<std::string>() == "DWELLING";
  })) << runner.snapshot().dump();
  const nav_web::Json dwelling = runner.snapshot();
  const double dwell_remaining = dwelling["dwell_remaining"].get<double>();
  EXPECT_GT(dwell_remaining, 0.0);
  EXPECT_LE(dwell_remaining, 0.5);
  ASSERT_TRUE(wait_until(
      [&] { return runner.snapshot()["state"].get<std::string>() == "DONE"; },
      std::chrono::milliseconds(2000)))
      << runner.snapshot().dump();
}

TEST(mission, pause_resume_and_cancel_semantics) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  runner.load({waypoint(0, 0), waypoint(5, 5)}, false);
  runner.start();
  ASSERT_TRUE(wait_until([&] { return adapter->publishes() >= 1; }));

  const nav_web::Json paused = runner.pause();
  EXPECT_EQ(paused["state"].get<std::string>(), "PAUSED");
  EXPECT_GE(adapter->cancels(), 1);
  adapter->set_pose(0, 0);  // 即使到达航点也不应推进
  std::this_thread::sleep_for(std::chrono::milliseconds(250));
  const int publishes_while_paused = adapter->publishes();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  EXPECT_EQ(runner.snapshot()["state"].get<std::string>(), "PAUSED");
  EXPECT_EQ(adapter->publishes(), publishes_while_paused);

  adapter->set_pose(100, 100);  // 保持远离，便于观察重新下发
  const nav_web::Json resumed = runner.resume();
  EXPECT_EQ(resumed["state"].get<std::string>(), "NAVIGATING");
  ASSERT_TRUE(wait_until([&] { return adapter->publishes() > publishes_while_paused; }));

  const nav_web::Json cancelled = runner.cancel();
  EXPECT_EQ(cancelled["state"].get<std::string>(), "IDLE");
  EXPECT_EQ(cancelled["index"].get<std::size_t>(), 0U);
  EXPECT_GE(adapter->cancels(), 2);
}

TEST(mission, skip_advances_and_finishes_done_without_loop) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  runner.load({waypoint(10, 0), waypoint(20, 0), waypoint(30, 0)}, false);
  runner.start();

  nav_web::Json skipped = runner.skip();
  EXPECT_EQ(skipped["index"].get<std::size_t>(), 1U);
  EXPECT_EQ(skipped["state"].get<std::string>(), "NAVIGATING");
  skipped = runner.skip();
  EXPECT_EQ(skipped["index"].get<std::size_t>(), 2U);
  EXPECT_EQ(skipped["state"].get<std::string>(), "NAVIGATING");
  skipped = runner.skip();
  EXPECT_EQ(skipped["index"].get<std::size_t>(), 3U);
  EXPECT_EQ(skipped["state"].get<std::string>(), "DONE");
  EXPECT_GE(adapter->cancels(), 1);
}

TEST(mission, skip_wraps_with_loop) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  runner.load({waypoint(10, 0), waypoint(20, 0)}, true);
  runner.start();
  runner.skip();
  const nav_web::Json wrapped = runner.skip();
  EXPECT_EQ(wrapped["index"].get<std::size_t>(), 0U);
  EXPECT_EQ(wrapped["state"].get<std::string>(), "NAVIGATING");
  EXPECT_TRUE(wrapped["loop"].get<bool>());
}

TEST(mission, invalid_waypoints_are_filtered) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  const nav_web::Json loaded = runner.load(
      {waypoint(1, 2, 0.0, 0.0, "keep"), waypoint(kNaN, 4), waypoint(3, 4, 0.0, 0.0, "also")},
      false);
  EXPECT_EQ(loaded["state"].get<std::string>(), "READY");
  ASSERT_EQ(loaded["waypoints"].size(), 2U);
  EXPECT_EQ(loaded["waypoints"][0]["name"].get<std::string>(), "keep");
  EXPECT_EQ(loaded["waypoints"][1]["name"].get<std::string>(), "also");

  const nav_web::Json empty = runner.load({}, false);
  EXPECT_EQ(empty["state"].get<std::string>(), "IDLE");
  EXPECT_TRUE(empty["waypoints"].empty());
}

TEST(mission, snapshot_remaining_uses_pose_and_null_without_pose) {
  auto adapter = make_adapter();
  MissionRunner runner(adapter);
  adapter->set_pose(0, 0);
  runner.load({waypoint(3, 4)}, false);
  const nav_web::Json snapshot = runner.snapshot();
  ASSERT_TRUE(snapshot["remaining"].is_number());
  EXPECT_DOUBLE_EQ(snapshot["remaining"].get<double>(), 5.0);

  adapter->pose_available.store(false);
  const nav_web::Json no_pose = runner.snapshot();
  EXPECT_TRUE(no_pose["remaining"].is_null());
}
