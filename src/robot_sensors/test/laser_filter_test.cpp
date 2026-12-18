#include "robot_sensors/laser/laser_filter.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace
{
robot_sensors::laser_filter::LaserFilterConfig DefaultConfig()
{
  robot_sensors::laser_filter::LaserFilterConfig config;
  config.range_min = 0.08;
  config.range_max = 12.0;
  config.angle_min = -M_PI_2;
  config.angle_max = M_PI_2;
  return config;
}
}  // namespace

TEST(LaserFilterTest, FiltersRangeAndAngleAndIntensity)
{
  robot_sensors::laser_filter::LaserScanData scan;
  scan.angle_min = -M_PI_2;
  scan.angle_increment = M_PI_4;
  scan.ranges = {1.0F, 0.01F, 2.0F, 5.0F, 20.0F,
                 std::numeric_limits<float>::infinity()};
  scan.intensities = {1.0F, 2.0F, 3.0F, 4.0F, 5.0F, 6.0F};
  const auto result = robot_sensors::laser_filter::ApplyFilter(scan, DefaultConfig());
  EXPECT_EQ(result.invalid_count, 3);
  EXPECT_FLOAT_EQ(scan.ranges[0], 1.0F);
  EXPECT_TRUE(std::isinf(scan.ranges[1]));
  EXPECT_FLOAT_EQ(scan.intensities[1], 0.0F);
  EXPECT_TRUE(std::isinf(scan.ranges[4]));
  EXPECT_TRUE(std::isinf(scan.ranges[5]));
  EXPECT_FLOAT_EQ(scan.intensities[5], 0.0F);
  EXPECT_DOUBLE_EQ(scan.range_min, 0.08);
  EXPECT_DOUBLE_EQ(scan.range_max, 12.0);
}

TEST(LaserFilterTest, CanZeroInvalidRanges)
{
  robot_sensors::laser_filter::LaserScanData scan;
  scan.angle_min = 0.0;
  scan.angle_increment = 0.1;
  scan.ranges = {-1.0F, 1.0F};
  auto config = DefaultConfig();
  config.angle_min = -1.0;
  config.angle_max = 1.0;
  config.invalid_range_as_inf = false;
  const auto result = robot_sensors::laser_filter::ApplyFilter(scan, config);
  EXPECT_EQ(result.invalid_count, 1);
  EXPECT_FLOAT_EQ(scan.ranges[0], 0.0F);
  EXPECT_FLOAT_EQ(scan.ranges[1], 1.0F);
}

TEST(LaserFilterTest, ClockwiseReversesDataAndAngleMetadata)
{
  robot_sensors::laser_filter::LaserScanData scan;
  scan.angle_min = -M_PI_2;
  scan.angle_increment = M_PI_4;
  scan.ranges = {1.0F, 2.0F, 3.0F, 4.0F};
  scan.intensities = {10.0F, 20.0F, 30.0F, 40.0F};
  auto config = DefaultConfig();
  config.clockwise = true;
  robot_sensors::laser_filter::ApplyFilter(scan, config);
  EXPECT_FLOAT_EQ(scan.ranges[0], 4.0F);
  EXPECT_FLOAT_EQ(scan.ranges[3], 1.0F);
  EXPECT_FLOAT_EQ(scan.intensities[0], 40.0F);
  EXPECT_NEAR(scan.angle_min, -M_PI_4, 1e-12);
  EXPECT_NEAR(scan.angle_max, M_PI_2, 1e-12);
  EXPECT_NEAR(scan.angle_increment, M_PI_4, 1e-12);
}

TEST(LaserFilterTest, DisabledBuiltinFilterLeavesSamplesUntouched)
{
  robot_sensors::laser_filter::LaserScanData scan;
  scan.angle_min = 0.0;
  scan.angle_increment = 0.1;
  scan.ranges = {0.0F, 100.0F};
  auto config = DefaultConfig();
  config.enable_builtin_filter = false;
  const auto result = robot_sensors::laser_filter::ApplyFilter(scan, config);
  EXPECT_EQ(result.invalid_count, 0);
  EXPECT_FLOAT_EQ(scan.ranges[0], 0.0F);
  EXPECT_FLOAT_EQ(scan.ranges[1], 100.0F);
}
