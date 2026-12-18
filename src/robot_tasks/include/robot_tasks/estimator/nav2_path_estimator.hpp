/**
 * @file nav2_path_estimator.hpp
 * @brief 非阻塞 Nav2 路径距离估算组件（独立 ROS 组件，不依赖 MissionRunnerNode）。
 */

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <unordered_map>

#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_tasks/model/mission_profile.hpp"

namespace robot_tasks
{

class Nav2PathEstimator final
{
public:
  Nav2PathEstimator(std::string action_name, std::string planner_id,
                    int server_timeout_ms, int result_timeout_ms, int total_timeout_ms);
  ~Nav2PathEstimator();

  Nav2PathEstimator(const Nav2PathEstimator &) = delete;
  Nav2PathEstimator &operator=(const Nav2PathEstimator &) = delete;

  /**
   * @brief 命中缓存立即返回；否则启动后台估算并先返回空值，避免阻塞调用方。
   */
  std::optional<double> TryGetPathDistance(const MissionProfile &profile);

private:
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;

  std::string CacheKey(const MissionProfile &profile) const;
  std::optional<double> ComputeBlocking(const MissionProfile &profile) const;

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr client_;
  std::string planner_id_;
  int server_timeout_ms_;
  int result_timeout_ms_;
  int total_timeout_ms_;

  mutable std::mutex io_mutex_;
  std::mutex cache_mutex_;
  std::unordered_map<std::string, double> cache_;
  std::mutex worker_mutex_;
  std::thread worker_;
  std::atomic<bool> worker_running_{false};
  std::atomic<bool> shutting_down_{false};
};

}  // namespace robot_tasks
