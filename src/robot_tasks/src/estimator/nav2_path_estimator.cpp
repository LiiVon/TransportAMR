#include "robot_tasks/estimator/nav2_path_estimator.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <exception>
#include <sstream>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"

namespace robot_tasks
{
namespace
{
geometry_msgs::msg::PoseStamped PoseStampedFromWaypoint(const MissionWaypoint &waypoint,
                                                        const std::string &frame_id,
                                                        const rclcpp::Time &stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = frame_id;
  pose.pose.position.x = waypoint.x;
  pose.pose.position.y = waypoint.y;
  const double half_yaw = waypoint.yaw * 0.5;
  pose.pose.orientation.z = std::sin(half_yaw);
  pose.pose.orientation.w = std::cos(half_yaw);
  return pose;
}

double PathLength(const nav_msgs::msg::Path &path)
{
  double distance = 0.0;
  for (std::size_t index = 1; index < path.poses.size(); ++index)
  {
    const auto &previous = path.poses[index - 1].pose.position;
    const auto &current = path.poses[index].pose.position;
    distance += std::hypot(current.x - previous.x, current.y - previous.y);
  }
  return distance;
}
}  // namespace

Nav2PathEstimator::Nav2PathEstimator(std::string action_name, std::string planner_id,
                                     const int server_timeout_ms, const int result_timeout_ms,
                                     const int total_timeout_ms)
    : planner_id_(std::move(planner_id)),
      server_timeout_ms_(std::max(0, server_timeout_ms)),
      result_timeout_ms_(std::max(1, result_timeout_ms)),
      total_timeout_ms_(std::max(1, total_timeout_ms))
{
  node_ = std::make_shared<rclcpp::Node>(
      "mission_runner_nav2_path_estimator", rclcpp::NodeOptions().use_global_arguments(false));
  client_ = rclcpp_action::create_client<ComputePathToPose>(node_, std::move(action_name));
}

Nav2PathEstimator::~Nav2PathEstimator()
{
  shutting_down_ = true;
  std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_.joinable())
  {
    worker_.join();
  }
}

std::string Nav2PathEstimator::CacheKey(const MissionProfile &profile) const
{
  std::ostringstream key;
  key << profile.frame_id << ";" << planner_id_;
  for (const auto &waypoint : profile.waypoints)
  {
    key << ";" << waypoint.x << "," << waypoint.y;
  }
  return key.str();
}

std::optional<double> Nav2PathEstimator::TryGetPathDistance(const MissionProfile &profile)
{
  if (profile.waypoints.size() < 2U || !node_ || !client_)
  {
    return std::nullopt;
  }
  const auto cache_key = CacheKey(profile);
  {
    std::lock_guard<std::mutex> lock(cache_mutex_);
    const auto cached = cache_.find(cache_key);
    if (cached != cache_.end())
    {
      return cached->second;
    }
  }

  std::lock_guard<std::mutex> lock(worker_mutex_);
  if (worker_running_.load())
  {
    return std::nullopt;
  }
  if (worker_.joinable())
  {
    worker_.join();
  }
  worker_running_ = true;
  const auto profile_copy = profile;
  try
  {
    worker_ = std::thread([this, cache_key, profile_copy]()
                          {
                            try
                            {
                              const auto distance = ComputeBlocking(profile_copy);
                              if (distance.has_value())
                              {
                                std::lock_guard<std::mutex> cache_lock(cache_mutex_);
                                cache_[cache_key] = *distance;
                              }
                            }
                            catch (const std::exception &error)
                            {
                              RCLCPP_WARN(node_->get_logger(),
                                          "Nav2 path estimator failed: %s", error.what());
                            }
                            worker_running_ = false;
                          });
  }
  catch (const std::exception &error)
  {
    worker_running_ = false;
    RCLCPP_WARN(node_->get_logger(), "failed to start Nav2 path estimator: %s", error.what());
  }
  return std::nullopt;
}

std::optional<double> Nav2PathEstimator::ComputeBlocking(const MissionProfile &profile) const
{
  if (shutting_down_.load())
  {
    return std::nullopt;
  }
  std::lock_guard<std::mutex> lock(io_mutex_);
  if (!client_->wait_for_action_server(std::chrono::milliseconds(server_timeout_ms_)))
  {
    return std::nullopt;
  }

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node_);
  const auto result_timeout = std::chrono::milliseconds(result_timeout_ms_);
  const auto total_deadline =
      std::chrono::steady_clock::now() + std::chrono::milliseconds(total_timeout_ms_);
  double total_distance_m = 0.0;
  for (std::size_t index = 1U; index < profile.waypoints.size(); ++index)
  {
    if (shutting_down_.load())
    {
      executor.remove_node(node_);
      return std::nullopt;
    }
    const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        total_deadline - std::chrono::steady_clock::now());
    if (remaining.count() <= 0)
    {
      executor.remove_node(node_);
      return std::nullopt;
    }
    const auto step_timeout = std::min(result_timeout, remaining);
    const auto stamp = node_->now();
    ComputePathToPose::Goal goal;
    goal.start = PoseStampedFromWaypoint(profile.waypoints[index - 1U], profile.frame_id, stamp);
    goal.goal = PoseStampedFromWaypoint(profile.waypoints[index], profile.frame_id, stamp);
    goal.planner_id = planner_id_;
    goal.use_start = true;

    auto goal_future = client_->async_send_goal(goal);
    if (executor.spin_until_future_complete(goal_future, step_timeout) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
      executor.remove_node(node_);
      return std::nullopt;
    }
    auto goal_handle = goal_future.get();
    if (!goal_handle)
    {
      executor.remove_node(node_);
      return std::nullopt;
    }

    auto result_future = client_->async_get_result(goal_handle);
    if (executor.spin_until_future_complete(result_future, step_timeout) !=
        rclcpp::FutureReturnCode::SUCCESS)
    {
      client_->async_cancel_goal(goal_handle);
      executor.remove_node(node_);
      return std::nullopt;
    }
    const auto wrapped = result_future.get();
    if (wrapped.code != rclcpp_action::ResultCode::SUCCEEDED || wrapped.result == nullptr ||
        wrapped.result->error_code != ComputePathToPose::Result::NONE)
    {
      executor.remove_node(node_);
      return std::nullopt;
    }
    total_distance_m += PathLength(wrapped.result->path);
  }
  executor.remove_node(node_);
  return total_distance_m;
}

}  // namespace robot_tasks
