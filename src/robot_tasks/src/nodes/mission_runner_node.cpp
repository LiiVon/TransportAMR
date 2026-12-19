/**
 * @file mission_runner_node.cpp
 * @brief 任务运行器节点入口。
 * @details 定义节点共享辅助函数并启动 MissionRunnerNode。
 */

#include "mission_runner_node.hpp"

geometry_msgs::msg::Quaternion MissionRunnerNode::QuaternionFromYaw(const double yaw)
{
  geometry_msgs::msg::Quaternion q;
  q.z = std::sin(yaw * 0.5);
  q.w = std::cos(yaw * 0.5);
  return q;
}

geometry_msgs::msg::PoseStamped
MissionRunnerNode::PoseStampedFromWaypoint(const robot_tasks::MissionWaypoint &waypoint, const std::string &frame_id,
                        const rclcpp::Time &stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = stamp;
  pose.header.frame_id = frame_id.empty() ? "map" : frame_id;
  pose.pose.position.x = waypoint.x;
  pose.pose.position.y = waypoint.y;
  pose.pose.orientation = QuaternionFromYaw(waypoint.yaw);
  return pose;
}

std::string MissionRunnerNode::SanitizeId(const std::string &value)
{
  std::string result;
  result.reserve(value.size());
  for (const char ch : value)
  {
    const auto uch = static_cast<unsigned char>(ch);
    if (std::isalnum(uch) || ch == '_' || ch == '-')
    {
      result.push_back(ch);
    }
    else
    {
      result.push_back('_');
    }
  }
  return result;
}

robot_tasks::MissionActionResultCode
MissionRunnerNode::ToMissionActionResultCode(const rclcpp_action::ResultCode code)
{
  switch (code)
  {
  case rclcpp_action::ResultCode::SUCCEEDED:
    return robot_tasks::MissionActionResultCode::kSucceeded;
  case rclcpp_action::ResultCode::CANCELED:
    return robot_tasks::MissionActionResultCode::kCanceled;
  default:
    return robot_tasks::MissionActionResultCode::kFailed;
  }
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionRunnerNode>());
  rclcpp::shutdown();
  return 0;
}
