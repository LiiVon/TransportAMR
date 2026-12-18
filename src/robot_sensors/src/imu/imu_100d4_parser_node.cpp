/**
 * @file imu_100d4_parser_node.cpp
 * @brief （IMU 数据处理层）。
 * 接收 IMU 传感器传来的原始二进制数据，将其解析为姿态角、角速度和线性加速度，
 * 转换成 ROS2 标准的 sensor_msgs/msg/Imu 消息发布
 * @details 所属包：`robot_sensors`；所在层次：IMU 数据处理层。
 */

#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "geometry_msgs/msg/quaternion.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int8_multi_array.hpp"
#include "std_srvs/srv/trigger.hpp"

#include "robot_sensors/imu/imu_100d4.hpp"
#include "robot_utils/config/topic_names.hpp"
#include "robot_utils/config/service_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;
namespace imu100d4 = robot_sensors::imu100d4;

namespace
{

  geometry_msgs::msg::Quaternion QuaternionFromEuler(const double roll, const double pitch,
                                                     const double yaw)
  {
    const double cy = std::cos(yaw * 0.5);
    const double sy = std::sin(yaw * 0.5);
    const double cp = std::cos(pitch * 0.5);
    const double sp = std::sin(pitch * 0.5);
    const double cr = std::cos(roll * 0.5);
    const double sr = std::sin(roll * 0.5);
    geometry_msgs::msg::Quaternion q;
    q.w = cr * cp * cy + sr * sp * sy;
    q.x = sr * cp * cy - cr * sp * sy;
    q.y = cr * sp * cy + sr * cp * sy;
    q.z = cr * cp * sy - sr * sp * cy;
    return q;
  }

}  // namespace

class Imu100d4ParserNode final : public rclcpp::Node
{
public:
  Imu100d4ParserNode()
      : Node("imu_100d4_parser_node")
  {
    // 读取参数
    input_topic_ = declare_parameter<std::string>("input_topic", topics::kImuRawBytes);
    output_topic_ = declare_parameter<std::string>("output_topic", topics::kImu);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    gravity_ = declare_parameter<double>("gravity", 9.80665);

    // 订阅原始 IMU 数据
    subscription_ = create_subscription<std_msgs::msg::UInt8MultiArray>(
        input_topic_, 10,
        [this](std_msgs::msg::UInt8MultiArray::SharedPtr msg)
        {
          Parse(msg->data);
        });

    // 创建 IMU 数据发布器
    imu_publisher_ = create_publisher<sensor_msgs::msg::Imu>(output_topic_, 10);

    // 创建标定状态发布器
    state_publisher_ = create_publisher<std_msgs::msg::String>(topics::kImuCalibrationState, 10);

    // 创建开始 / 停止标定服务
    start_calib_service_ = create_service<std_srvs::srv::Trigger>(
        services::kSensorsImuStartCalibration,
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          calibration_state_ = "calibration_unavailable";
          response->success = false;
          response->message =
              "100D4 magnetic calibration command is not implemented; no sensor command was sent";
          PublishState();
        });
    stop_calib_service_ = create_service<std_srvs::srv::Trigger>(
        services::kSensorsImuStopCalibration,
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
               std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
          calibration_state_ = "idle";
          response->success = false;
          response->message =
              "100D4 magnetic calibration is not implemented; no sensor command was sent";
          PublishState();
        });
    timer_ = create_wall_timer(std::chrono::seconds(1),
                               [this]()
                               {
                                 PublishState();
                               });
  }

private:
  // 数据解析
  void Parse(const std::vector<uint8_t> &bytes)
  {
    const auto frames = parser_.AppendAndDecode(bytes, gravity_);
    for (const auto &frame : frames)
    {
      PublishImu(frame);
    }
  }

  // 将纯算法层解析结果转换为 ROS 2 IMU 消息
  void PublishImu(const imu100d4::ImuFrame &decoded)
  {
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now();
    imu.header.frame_id = frame_id_;
    imu.orientation =
        QuaternionFromEuler(decoded.roll_rad, decoded.pitch_rad, decoded.yaw_rad);
    imu.linear_acceleration.x = decoded.linear_acceleration_x;
    imu.linear_acceleration.y = decoded.linear_acceleration_y;
    imu.linear_acceleration.z = decoded.linear_acceleration_z;
    imu.angular_velocity.x = decoded.angular_velocity_x;
    imu.angular_velocity.y = decoded.angular_velocity_y;
    imu.angular_velocity.z = decoded.angular_velocity_z;
    imu_publisher_->publish(imu);
  }

  void PublishState()
  {
    std_msgs::msg::String state;
    state.data = calibration_state_;
    state_publisher_->publish(state);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string frame_id_;
  std::string calibration_state_ = "idle";
  double gravity_ = 9.80665;
  imu100d4::FrameStreamParser parser_;
  rclcpp::Subscription<std_msgs::msg::UInt8MultiArray>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_publisher_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_calib_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_calib_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Imu100d4ParserNode>());
  rclcpp::shutdown();
  return 0;
}
