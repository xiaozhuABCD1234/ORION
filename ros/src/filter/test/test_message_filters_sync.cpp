#include <gtest/gtest.h>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <message_filters/synchronizer.h>

#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

// 验证“替换手写配对”所依赖的同步机制本身:
//   * 两个 SensorDataQoS(best effort) Subscriber + ApproximateTime 能配对异步到达的
//     odom/cloud,并给出时间戳最近的一条;
//   * max_interval(runtime.stamp_tolerance 的语义)之外的配对不会触发回调,
//     既不会无限等待也不会崩。
namespace {

using Odom = nav_msgs::msg::Odometry;
using Cloud = sensor_msgs::msg::PointCloud2;
using Policy = message_filters::sync_policies::ApproximateTime<Odom, Cloud>;
using Sync = message_filters::Synchronizer<Policy>;

constexpr double kTolerance = 0.05;

int64_t nanos(double seconds) { return static_cast<int64_t>(std::llround(seconds * 1e9)); }

double secondsOf(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

void publishOdom(const rclcpp::Publisher<Odom>::SharedPtr& publisher, double stamp_sec) {
  Odom message;
  message.header.stamp = rclcpp::Time(nanos(stamp_sec));
  message.header.frame_id = "map";
  publisher->publish(message);
}

void publishCloud(const rclcpp::Publisher<Cloud>::SharedPtr& publisher, double stamp_sec) {
  Cloud message;
  message.header.stamp = rclcpp::Time(nanos(stamp_sec));
  message.header.frame_id = "map";
  publisher->publish(message);
}

TEST(MessageFiltersSync, approximateTimePairsNearestWithinTolerance) {
  // 某些沙箱/CI 的 ~/.ros/log 不可写,会把 rclcpp::init 变成异常;日志改写到临时目录。
  {
    const auto log_dir = std::filesystem::temp_directory_path() / "filter_msgfilters_sync_test";
    std::error_code error;
    std::filesystem::create_directories(log_dir, error);
    setenv("ROS_LOG_DIR", log_dir.c_str(), 1);
  }
  rclcpp::init(0, nullptr);
  {
    auto node = std::make_shared<rclcpp::Node>("message_filters_sync_test");
    auto odom_pub = node->create_publisher<Odom>("odom", rclcpp::SensorDataQoS());
    auto cloud_pub = node->create_publisher<Cloud>("cloud", rclcpp::SensorDataQoS());

    message_filters::Subscriber<Odom> odom_sub(node.get(), "odom", rmw_qos_profile_sensor_data);
    message_filters::Subscriber<Cloud> cloud_sub(node.get(), "cloud",
                                                 rmw_qos_profile_sensor_data);
    Sync sync(Policy(10), odom_sub, cloud_sub);
    sync.setMaxIntervalDuration(rclcpp::Duration::from_seconds(kTolerance));

    // Synchronizer 只接受成员函数指针/函数指针形式的回调,这里用一个收集器对象。
    struct Collector {
      std::mutex mutex;
      std::vector<double> deltas;
      void onPair(const Odom::ConstSharedPtr& odom, const Cloud::ConstSharedPtr& cloud) {
        std::lock_guard<std::mutex> lock(mutex);
        deltas.push_back(
            std::abs(secondsOf(odom->header.stamp) - secondsOf(cloud->header.stamp)));
      }
    } collector;
    sync.registerCallback(&Collector::onPair, &collector);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);

    const auto spinUntil = [&executor](const std::function<bool()>& predicate) {
      const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
      while (std::chrono::steady_clock::now() < deadline) {
        executor.spin_some();
        if (predicate()) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      executor.spin_some();
      return predicate();
    };

    // 等两端 discovery 完成,避免首帧消息丢失。
    ASSERT_TRUE(spinUntil([&] {
      return odom_pub->get_subscription_count() > 0 && cloud_pub->get_subscription_count() > 0;
    }));
    std::this_thread::sleep_for(std::chrono::milliseconds(50));

    // odom 先到(1.000/1.010/1.020),cloud 后到(1.015):应配到最近的一条(误差 ≤ 5 ms)。
    publishOdom(odom_pub, 1.000);
    publishOdom(odom_pub, 1.010);
    publishOdom(odom_pub, 1.020);
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    publishCloud(cloud_pub, 1.015);
    ASSERT_TRUE(spinUntil([&] {
      std::lock_guard<std::mutex> lock(collector.mutex);
      return !collector.deltas.empty();
    }));
    {
      std::lock_guard<std::mutex> lock(collector.mutex);
      ASSERT_EQ(collector.deltas.size(), 1u);
      EXPECT_LE(collector.deltas.front(), 1e-3 + 0.010);
    }

    // 窗口外的 cloud(2.000,比最近 odom 晚 ~1 s)不应触发回调,也不应阻塞后续配对。
    publishCloud(cloud_pub, 2.000);
    const auto quiet_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
    while (std::chrono::steady_clock::now() < quiet_deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    {
      std::lock_guard<std::mutex> lock(collector.mutex);
      EXPECT_EQ(collector.deltas.size(), 1u);
    }

    // 恢复:新 odom 1.995 到达后,窗口内(2.000)的 cloud 仍能配对,证明无死锁/无卡死。
    // ApproximateTime 会在候选配对后再等一条消息确认最优,所以补发下一帧 odom。
    publishOdom(odom_pub, 1.995);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    publishOdom(odom_pub, 2.005);
    ASSERT_TRUE(spinUntil([&] {
      std::lock_guard<std::mutex> lock(collector.mutex);
      return collector.deltas.size() >= 2u;
    }));
    {
      std::lock_guard<std::mutex> lock(collector.mutex);
      EXPECT_LE(collector.deltas.back(), 1e-3 + 0.010);
    }
  }
  rclcpp::shutdown();
}

}  // namespace
