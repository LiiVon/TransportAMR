#include "robot_sensors/imu/imu_100d4.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

namespace
{
std::vector<std::uint8_t> MakeFrame(const std::int16_t yaw = 0, const std::int16_t roll = 0,
                                    const std::int16_t pitch = 0,
                                    const std::int16_t accel_x = 0,
                                    const std::int16_t accel_y = 0,
                                    const std::int16_t accel_z = 0,
                                    const std::int16_t gyro_x = 0,
                                    const std::int16_t gyro_y = 0,
                                    const std::int16_t gyro_z = 0)
{
  std::vector<std::uint8_t> frame(26U, 0U);
  frame[0] = 0xa5U;
  frame[1] = 0x5aU;
  frame[2] = 24U;
  const auto put = [&frame](const std::size_t offset, const std::int16_t value) {
    const auto raw = static_cast<std::uint16_t>(value);
    frame[offset] = static_cast<std::uint8_t>((raw >> 8U) & 0xffU);
    frame[offset + 1U] = static_cast<std::uint8_t>(raw & 0xffU);
  };
  put(3U, yaw);
  put(5U, roll);
  put(7U, pitch);
  put(9U, accel_x);
  put(11U, accel_y);
  put(13U, accel_z);
  put(15U, gyro_x);
  put(17U, gyro_y);
  put(19U, gyro_z);
  std::uint8_t checksum = 0U;
  for (std::size_t index = 2U; index < 25U; ++index)
  {
    checksum = static_cast<std::uint8_t>(checksum + frame[index]);
  }
  frame[25] = checksum;
  return frame;
}
}  // namespace

TEST(Imu100d4ParserTest, DecodesValidFrameAndSigns)
{
  robot_sensors::imu100d4::FrameStreamParser parser;
  const auto frames = parser.AppendAndDecode(MakeFrame(9000, 4500, 3000, 1000, -500, 2000,
                                                       100, -200, 300),
                                             9.80665);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_NEAR(frames[0].yaw_rad, -M_PI / 2.0, 1e-9);
  EXPECT_NEAR(frames[0].roll_rad, -M_PI / 4.0, 1e-9);
  EXPECT_NEAR(frames[0].pitch_rad, -M_PI / 6.0, 1e-9);
  EXPECT_NEAR(frames[0].linear_acceleration_x, -9.80665, 1e-9);
  EXPECT_NEAR(frames[0].linear_acceleration_y, 9.80665 * 0.5, 1e-9);
  EXPECT_NEAR(frames[0].linear_acceleration_z, 9.80665 * 2.0, 1e-9);
  EXPECT_NEAR(frames[0].angular_velocity_x, -0.1, 1e-9);
  EXPECT_NEAR(frames[0].angular_velocity_y, 0.2, 1e-9);
  EXPECT_NEAR(frames[0].angular_velocity_z, 0.3, 1e-9);
}

TEST(Imu100d4ParserTest, ReassemblesFragmentedFrame)
{
  robot_sensors::imu100d4::FrameStreamParser parser;
  const auto frame = MakeFrame(1800);
  std::vector<std::uint8_t> first(frame.begin(), frame.begin() + 10);
  std::vector<std::uint8_t> rest(frame.begin() + 10, frame.end());
  EXPECT_TRUE(parser.AppendAndDecode(first, 9.80665).empty());
  EXPECT_EQ(parser.BufferedBytes(), 10U);
  const auto frames = parser.AppendAndDecode(rest, 9.80665);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_NEAR(frames[0].yaw_rad, -M_PI / 10.0, 1e-9);
  EXPECT_EQ(parser.BufferedBytes(), 0U);
}

TEST(Imu100d4ParserTest, DecodesMultipleFramesInOneChunk)
{
  robot_sensors::imu100d4::FrameStreamParser parser;
  std::vector<std::uint8_t> bytes = MakeFrame(9000);
  const auto second = MakeFrame(-9000);
  bytes.insert(bytes.end(), second.begin(), second.end());
  const auto frames = parser.AppendAndDecode(bytes, 9.80665);
  ASSERT_EQ(frames.size(), 2U);
  EXPECT_NEAR(frames[0].yaw_rad, -M_PI / 2.0, 1e-9);
  EXPECT_NEAR(frames[1].yaw_rad, M_PI / 2.0, 1e-9);
}

TEST(Imu100d4ParserTest, ResynchronizesAfterBadChecksumAndInvalidLength)
{
  robot_sensors::imu100d4::FrameStreamParser parser;
  auto bad = MakeFrame(9000);
  bad[25] ^= 0xffU;
  const auto valid = MakeFrame(-9000);
  std::vector<std::uint8_t> bytes = bad;
  bytes.push_back(0xa5U);
  bytes.push_back(0x5aU);
  bytes.push_back(23U);
  bytes.insert(bytes.end(), valid.begin(), valid.end());
  const auto frames = parser.AppendAndDecode(bytes, 9.80665);
  ASSERT_EQ(frames.size(), 1U);
  EXPECT_NEAR(frames[0].yaw_rad, M_PI / 2.0, 1e-9);
}

TEST(Imu100d4ParserTest, BoundsBufferOnGarbage)
{
  robot_sensors::imu100d4::FrameStreamParser parser(64U);
  std::vector<std::uint8_t> garbage(200U, 0x11U);
  parser.AppendAndDecode(garbage, 9.80665);
  EXPECT_LE(parser.BufferedBytes(), 64U);
}
