/**
 * @file imu_100d4.hpp
 * @brief 100D4 IMU 二进制流解析（纯算法层）。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace robot_sensors::imu100d4
{

constexpr std::size_t kHeaderSize = 2U;
constexpr std::size_t kMinFrameLength = 24U;
constexpr std::size_t kMaxFrameLength = 256U;
constexpr std::size_t kDefaultMaxBufferBytes = 4096U;
constexpr double kPi = 3.14159265358979323846;

struct ImuFrame
{
  double roll_rad = 0.0;
  double pitch_rad = 0.0;
  double yaw_rad = 0.0;
  double linear_acceleration_x = 0.0;
  double linear_acceleration_y = 0.0;
  double linear_acceleration_z = 0.0;
  double angular_velocity_x = 0.0;
  double angular_velocity_y = 0.0;
  double angular_velocity_z = 0.0;
};

inline double DecodeInt16Scaled(const std::vector<uint8_t> &data, const std::size_t offset,
                                const double scale)
{
  if (offset + 1U >= data.size())
  {
    return 0.0;
  }
  const auto raw = static_cast<int16_t>(static_cast<uint16_t>(data[offset] << 8) |
                                        static_cast<uint16_t>(data[offset + 1U]));
  return static_cast<double>(raw) / scale;
}

inline ImuFrame DecodeFrame(const std::vector<uint8_t> &frame, const double gravity)
{
  ImuFrame decoded;
  decoded.yaw_rad = -DecodeInt16Scaled(frame, 3U, 100.0) * kPi / 180.0;
  decoded.roll_rad = -DecodeInt16Scaled(frame, 5U, 100.0) * kPi / 180.0;
  decoded.pitch_rad = -DecodeInt16Scaled(frame, 7U, 100.0) * kPi / 180.0;
  decoded.linear_acceleration_x = -DecodeInt16Scaled(frame, 9U, 1000.0) * gravity;
  decoded.linear_acceleration_y = -DecodeInt16Scaled(frame, 11U, 1000.0) * gravity;
  decoded.linear_acceleration_z = DecodeInt16Scaled(frame, 13U, 1000.0) * gravity;
  decoded.angular_velocity_x = -DecodeInt16Scaled(frame, 15U, 1000.0);
  decoded.angular_velocity_y = -DecodeInt16Scaled(frame, 17U, 1000.0);
  decoded.angular_velocity_z = DecodeInt16Scaled(frame, 19U, 1000.0);
  return decoded;
}

class FrameStreamParser
{
public:
  explicit FrameStreamParser(const std::size_t max_buffer_bytes = kDefaultMaxBufferBytes)
      : max_buffer_bytes_(max_buffer_bytes) {}

  std::vector<ImuFrame> AppendAndDecode(const std::vector<uint8_t> &bytes,
                                        const double gravity)
  {
    buffer_.insert(buffer_.end(), bytes.begin(), bytes.end());
    std::vector<ImuFrame> frames;
    std::size_t consumed = 0U;
    while (consumed + 3U <= buffer_.size())
    {
      if (buffer_[consumed] != 0xa5U || buffer_[consumed + 1U] != 0x5aU)
      {
        ++consumed;
        continue;
      }
      const std::size_t length = buffer_[consumed + 2U];
      if (length < kMinFrameLength || length > kMaxFrameLength)
      {
        ++consumed;
        continue;
      }
      const std::size_t frame_size = length + 2U;
      if (consumed + frame_size > buffer_.size())
      {
        break;
      }
      uint8_t checksum = 0U;
      for (std::size_t index = consumed + 2U; index < consumed + 1U + length; ++index)
      {
        checksum = static_cast<uint8_t>(checksum + buffer_[index]);
      }
      if (checksum != buffer_[consumed + 1U + length])
      {
        ++consumed;
        continue;
      }
      std::vector<uint8_t> frame(buffer_.begin() + static_cast<long>(consumed),
                                 buffer_.begin() + static_cast<long>(consumed + frame_size));
      consumed += frame_size;
      frames.push_back(DecodeFrame(frame, gravity));
    }
    buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<long>(consumed));
    if (buffer_.size() > max_buffer_bytes_)
    {
      buffer_.erase(buffer_.begin(), buffer_.end() - static_cast<long>(max_buffer_bytes_));
    }
    return frames;
  }

  std::size_t BufferedBytes() const
  {
    return buffer_.size();
  }

private:
  std::size_t max_buffer_bytes_;
  std::vector<uint8_t> buffer_;
};

}  // namespace robot_sensors::imu100d4
