/**
 * @file tracking_math.hpp
 * @brief 跟踪数学（纯算法层）。
 * 假设机器人要沿着一条参考路径行驶,控制器需要不断回答几个问题:
 * 机器人当前相对于路径偏左还是偏右？偏了多少？
参考路径上的某个目标点是在机器人前方还是后方？
机器人当前是否已经到达路径终点？
两个方向角之间的差值应该如何表示？
 * @details 所属包：`robot_path_tracking`；所在层次：纯算法层。
 */

#pragma once 

#include <algorithm>
#include <cstddef>
#include <cmath>
#include <vector>

namespace robot_path_tracking
{

  constexpr double kPi = 3.14159265358979323846;

  /**
   * @brief 将角度限制在合理范围内
   * @param angle 数值参数
   * @return 计算结果（数值）。
   */
  inline double NormalizeAngle(double angle)
  {
    while (angle > kPi)
      angle -= 2.0 * kPi;
    while (angle < -kPi)
      angle += 2.0 * kPi;
    return angle;
  }

  /**
   * @brief 计算机器人相对路径的横向偏差
   * @param path_x 数值参数
   * @param path_y 数值参数
   * @param path_yaw 数值参数
   * @param robot_x 数值参数
   * @param robot_y 数值参数
   * @return 计算结果（数值）。
   */
  inline double SignedLateralError(const double path_x, const double path_y, const double path_yaw,
                                   const double robot_x, const double robot_y)
  {
    const double dx = path_x - robot_x;
    const double dy = path_y - robot_y;
    return std::sin(path_yaw) * dx - std::cos(path_yaw) * dy;
  }

  /**
   * @brief 计算目标点在机器人前进方向上的投影
   * @param robot_yaw 数值参数
   * @param dx 数值参数
   * @param dy 数值参数
   * @return 计算结果（数值）。
   */
  inline double ForwardProjection(const double robot_yaw, const double dx, const double dy)
  {
    return std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
  }

  /**
   * @brief 判断机器人是否到达最后一个路径点
   * @param nearest_index 索引
   * @param path_size 数量/尺寸
   * @param distance_to_goal 数值参数
   * @param goal_tolerance 数值参数
   * @return 满足条件返回 true，否则返回 false。
   */
  inline bool IsFinalWaypointReached(const int nearest_index, const std::size_t path_size,
                                     const double distance_to_goal, const double goal_tolerance)
  {
    return path_size > 0 && nearest_index == static_cast<int>(path_size - 1) &&
           distance_to_goal <= std::max(0.0, goal_tolerance);
  }

  struct PlanarPoint
  {
    double x = 0.0;
    double y = 0.0;
  };

  /**
   * @brief Pure Pursuit 前视点选择（纯数学，不依赖 ROS）。
   */
  inline std::size_t SelectPurePursuitTargetIndex(const std::vector<PlanarPoint> &path,
                                                  const int nearest_index, const double x,
                                                  const double y, const double yaw,
                                                  const double lookahead_distance)
  {
    if (path.empty())
    {
      return 0U;
    }
    const std::size_t nearest = static_cast<std::size_t>(
        std::clamp(nearest_index, 0, static_cast<int>(path.size() - 1U)));
    std::size_t first_forward_index = path.size();
    for (std::size_t index = nearest; index < path.size(); ++index)
    {
      const double dx = path[index].x - x;
      const double dy = path[index].y - y;
      if (ForwardProjection(yaw, dx, dy) <= 0.0)
      {
        continue;
      }
      if (first_forward_index == path.size())
      {
        first_forward_index = index;
      }
      if (std::hypot(dx, dy) >= lookahead_distance)
      {
        return index;
      }
    }
    if (first_forward_index != path.size())
    {
      return first_forward_index;
    }
    return path.size() - 1U;
  }

  /**
   * @brief Pure Pursuit 曲率计算，目标距离下限为 5 cm。
   */
  inline double PurePursuitCurvature(const double heading_error, const double target_distance)
  {
    const double distance = std::max(target_distance, 0.05);
    return 2.0 * std::sin(heading_error) / distance;
  }

  /**
   * @brief Stanley 前轮转角计算。
   */
  inline double ComputeStanleySteeringAngle(const double heading_error,
                                            const double lateral_error, const double gain,
                                            const double target_speed,
                                            const double softening,
                                            const double max_steer_angle_rad)
  {
    const double steer =
        heading_error + std::atan2(gain * lateral_error, target_speed + softening);
    const double limit = std::max(0.0, max_steer_angle_rad);
    return std::clamp(steer, -limit, limit);
  }

  /**
   * @brief 将 Stanley 前轮转角换算为差速底盘角速度。
   */
  inline double StanleyAngularVelocity(const double steering_angle, const double speed,
                                      const double wheel_base,
                                      const double max_angular_speed)
  {
    if (!(speed > 0.0) || !(wheel_base > 0.0))
    {
      return 0.0;
    }
    return std::clamp(speed * std::tan(steering_angle) / wheel_base, -max_angular_speed,
                      max_angular_speed);
  }

}  // namespace robot_path_tracking
