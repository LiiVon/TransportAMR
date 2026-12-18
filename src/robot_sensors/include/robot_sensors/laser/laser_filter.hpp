/**
 * @file laser_filter.hpp
 * @brief 激光扫描标准化与过滤（纯算法层）。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

namespace robot_sensors::laser_filter
{

struct LaserScanData
{
  double angle_min = 0.0;
  double angle_max = 0.0;
  double angle_increment = 0.0;
  double range_min = 0.0;
  double range_max = 0.0;
  std::vector<float> ranges;
  std::vector<float> intensities;
};

struct LaserFilterConfig
{
  double range_min = 0.08;
  double range_max = 12.0;
  double angle_min = -3.14159265358979323846;
  double angle_max = 3.14159265358979323846;
  bool clockwise = false;
  bool invalid_range_as_inf = true;
  bool enable_builtin_filter = true;
};

struct LaserFilterResult
{
  int invalid_count = 0;
};

inline LaserFilterResult ApplyFilter(LaserScanData &scan, const LaserFilterConfig &config)
{
  scan.range_min = config.range_min;
  scan.range_max = config.range_max;
  if (config.clockwise)
  {
    const double old_angle_min = scan.angle_min;
    const double old_increment = scan.angle_increment;
    const std::size_t count = scan.ranges.size();
    const double old_angle_max =
        count == 0U ? old_angle_min
                    : old_angle_min + old_increment * static_cast<double>(count - 1U);
    std::reverse(scan.ranges.begin(), scan.ranges.end());
    if (scan.intensities.size() == count)
    {
      std::reverse(scan.intensities.begin(), scan.intensities.end());
    }
    scan.angle_min = -old_angle_max;
    scan.angle_increment = old_increment;
    scan.angle_max = -old_angle_min;
  }

  LaserFilterResult result;
  for (std::size_t i = 0U; i < scan.ranges.size(); ++i)
  {
    auto &range = scan.ranges[i];
    const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
    const bool angle_rejected = angle < config.angle_min || angle > config.angle_max;
    const bool range_rejected =
        !std::isfinite(range) || range < config.range_min || range > config.range_max;
    if (config.enable_builtin_filter && (range_rejected || angle_rejected))
    {
      range = config.invalid_range_as_inf ? std::numeric_limits<float>::infinity() : 0.0F;
      if (i < scan.intensities.size())
      {
        scan.intensities[i] = 0.0F;
      }
      ++result.invalid_count;
    }
  }
  return result;
}

}  // namespace robot_sensors::laser_filter
