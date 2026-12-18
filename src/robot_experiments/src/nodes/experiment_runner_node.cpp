/**
 * @file experiment_runner_node.cpp
 * @brief 实验运行器节点（节点入口层）：在显式实验窗口内聚合跟踪/里程/任务结果并输出报告。
 * @details 所属包：`robot_experiments`；所在层次：节点入口层。
 */

#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_experiments/core/experiment_metrics.hpp"
#include "robot_interfaces_core/msg/navigation_statistics.hpp"
#include "robot_interfaces_core/msg/robot_state.hpp"
#include "robot_interfaces_core/msg/tracking_error.hpp"
#include "robot_utils/config/topic_names.hpp"

namespace topics = robot_utils::topics;

using namespace std::chrono_literals;

class ExperimentRunnerNode final : public rclcpp::Node
{
public:
  ExperimentRunnerNode()
      : Node("experiment_runner_node")
  {
    output_csv_ = declare_parameter<std::string>("output_csv", "experiment_results.csv");
    output_json_ = declare_parameter<std::string>("output_json", "");
    controller_name_ = declare_parameter<std::string>("controller_name", "unknown");
    scenario_name_ = declare_parameter<std::string>("scenario_name", "tracking_benchmark");
    path_file_ = declare_parameter<std::string>("path_file", "");
    odom_topic_ = declare_parameter<std::string>("odom_topic", topics::kOdom);
    sample_timeout_s_ = declare_parameter<double>("sample_timeout_s", 2.0);
    metrics_.SetSampleTimeout(sample_timeout_s_);

    csv_.open(output_csv_, std::ios::out | std::ios::trunc);
    if (!csv_)
    {
      throw std::runtime_error("failed to open experiment output: " + output_csv_);
    }
    csv_ << "stamp,mission_id,experiment_state,controller,lateral_error,heading_error,"
            "target_speed,actual_speed,nearest_path_index\n";

    mission_state_subscription_ = create_subscription<robot_interfaces_core::msg::RobotState>(
        topics::kMissionState, 10,
        [this](robot_interfaces_core::msg::RobotState::SharedPtr msg)
        {
          OnMissionState(*msg);
        });
    tracking_subscription_ = create_subscription<robot_interfaces_core::msg::TrackingError>(
        topics::kTrackingError, 50,
        [this](robot_interfaces_core::msg::TrackingError::SharedPtr msg)
        {
          OnTrackingError(*msg);
        });
    odom_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
        odom_topic_, 20,
        [this](nav_msgs::msg::Odometry::SharedPtr msg)
        {
          metrics_.ObserveOdom(msg->pose.pose.position.x, msg->pose.pose.position.y);
        });
    stats_publisher_ = create_publisher<robot_interfaces_core::msg::NavigationStatistics>(
        topics::kExperimentStatistics, 10);
    timer_ = create_wall_timer(1s,
                               [this]()
                               {
                                 OnTimer();
                               });
  }

  ~ExperimentRunnerNode() override
  {
    WriteJsonReport();
  }

private:
  static std::string JsonEscape(const std::string &value)
  {
    std::ostringstream out;
    for (const char c : value)
    {
      switch (c)
      {
      case '\\':
        out << "\\\\";
        break;
      case '"':
        out << "\\\"";
        break;
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '\t':
        out << "\\t";
        break;
      default:
        out << c;
        break;
      }
    }
    return out.str();
  }

  void OnMissionState(const robot_interfaces_core::msg::RobotState &state)
  {
    mission_state_seen_ = true;
    const double stamp = now().seconds();
    const std::string &name = state.state;
    if (name == "STARTING" || name == "RUNNING" || name == "PAUSED")
    {
      if (!metrics_.Active())
      {
        metrics_.Start(state.active_goal_id, stamp);
      }
      else
      {
        metrics_.AdoptMissionIdIfEmpty(state.active_goal_id);
      }
      return;
    }
    if (!metrics_.Active())
    {
      return;
    }
    if (name == "FINISHED")
    {
      metrics_.Finish(robot_experiments::ExperimentOutcome::kSucceeded, stamp, state.message);
    }
    else if (name == "ERROR")
    {
      metrics_.Finish(robot_experiments::ExperimentOutcome::kFailed, stamp, state.message);
    }
    else if (name == "CANCELED")
    {
      metrics_.Finish(robot_experiments::ExperimentOutcome::kCanceled, stamp, state.message);
    }
  }

  void OnTrackingError(const robot_interfaces_core::msg::TrackingError &error)
  {
    const double stamp = rclcpp::Time(error.header.stamp).seconds();
    // 独立跟踪 benchmark 没有任务中枢时，用首条跟踪采样开启显式实验窗口。
    if (!metrics_.Active() && !mission_state_seen_)
    {
      metrics_.Start("", stamp);
    }
    if (!metrics_.Active())
    {
      return;
    }
    robot_experiments::TrackingSample sample;
    sample.stamp_sec = stamp;
    sample.lateral_error = error.lateral_error;
    sample.heading_error = error.heading_error;
    sample.target_speed = error.target_speed;
    sample.actual_speed = error.actual_speed;
    sample.nearest_path_index = error.nearest_path_index;
    sample.controller_name = error.controller_name;
    metrics_.ObserveTracking(sample);
    const auto snapshot = metrics_.Snapshot(stamp);
    csv_ << stamp << ',' << snapshot.mission_id << ',' << snapshot.state << ','
         << (snapshot.last_controller_name.empty() ? controller_name_ : snapshot.last_controller_name)
         << ',' << error.lateral_error << ',' << error.heading_error << ',' << error.target_speed
         << ',' << error.actual_speed << ',' << error.nearest_path_index << '\n';
  }

  void OnTimer()
  {
    const double stamp = now().seconds();
    if (metrics_.Active() && metrics_.MissionId().empty() &&
        metrics_.HasAutoFinishTimeout(stamp))
    {
      metrics_.Finish(robot_experiments::ExperimentOutcome::kUnknown, stamp,
                      "tracking sample timeout");
    }
    PublishStatistics(stamp);
  }

  void PublishStatistics(const double stamp)
  {
    const auto snapshot = metrics_.Snapshot(stamp);
    robot_interfaces_core::msg::NavigationStatistics stats;
    stats.header.stamp = now();
    stats.total_goals = snapshot.total_goals;
    stats.succeeded_goals = snapshot.succeeded_goals;
    stats.failed_goals = snapshot.failed_goals;
    stats.success_rate = snapshot.success_rate;
    stats.total_distance_m = snapshot.travelled_distance_m;
    stats.last_navigation_time_s = snapshot.run_duration_s;
    stats.mean_navigation_time_s =
        snapshot.succeeded_goals == 0
            ? 0.0
            : snapshot.run_duration_s / static_cast<double>(snapshot.succeeded_goals);
    stats.recovery_count = 0;
    stats_publisher_->publish(stats);
  }

  void WriteJsonReport()
  {
    if (output_json_.empty())
    {
      return;
    }
    std::ofstream json(output_json_, std::ios::out | std::ios::trunc);
    if (!json)
    {
      RCLCPP_ERROR(get_logger(), "failed to open experiment json output: %s",
                   output_json_.c_str());
      return;
    }
    const auto snapshot = metrics_.Snapshot(now().seconds());
    const std::string controller =
        snapshot.last_controller_name.empty() || snapshot.last_controller_name == "unknown"
            ? controller_name_
            : snapshot.last_controller_name;
    json << "{\n"
         << "  \"scenario_name\": \"" << JsonEscape(scenario_name_) << "\",\n"
         << "  \"mission_id\": \"" << JsonEscape(snapshot.mission_id) << "\",\n"
         << "  \"experiment_state\": \"" << JsonEscape(snapshot.state) << "\",\n"
         << "  \"controller_name\": \"" << JsonEscape(controller) << "\",\n"
         << "  \"path_file\": \"" << JsonEscape(path_file_) << "\",\n"
         << "  \"output_csv\": \"" << JsonEscape(output_csv_) << "\",\n"
         << "  \"samples\": " << snapshot.samples << ",\n"
         << "  \"started_at_sec\": " << snapshot.started_at_sec << ",\n"
         << "  \"finished_at_sec\": " << snapshot.finished_at_sec << ",\n"
         << "  \"run_duration_s\": " << snapshot.run_duration_s << ",\n"
         << "  \"mean_abs_lateral_error\": " << snapshot.mean_abs_lateral_error << ",\n"
         << "  \"mean_abs_heading_error\": " << snapshot.mean_abs_heading_error << ",\n"
         << "  \"sum_abs_lateral_error\": " << snapshot.sum_abs_lateral_error << ",\n"
         << "  \"sum_abs_heading_error\": " << snapshot.sum_abs_heading_error << ",\n"
         << "  \"travelled_distance_m\": " << snapshot.travelled_distance_m << ",\n"
         << "  \"total_goals\": " << snapshot.total_goals << ",\n"
         << "  \"succeeded_goals\": " << snapshot.succeeded_goals << ",\n"
         << "  \"failed_goals\": " << snapshot.failed_goals << ",\n"
         << "  \"success_rate\": " << snapshot.success_rate << ",\n"
         << "  \"last_nearest_path_index\": " << snapshot.last_nearest_path_index << ",\n"
         << "  \"final_message\": \"" << JsonEscape(snapshot.final_message) << "\",\n"
         << "  \"interface_chain\": \"reference_path -> tracking_controller -> tracking_cmd_vel -> "
            "cmd_vel_mux -> cmd_vel -> odom -> tracking_error; /mission/state -> experiment "
            "window\"\n"
         << "}\n";
  }

  std::string output_csv_;
  std::string output_json_;
  std::string controller_name_;
  std::string scenario_name_;
  std::string path_file_;
  std::string odom_topic_;
  double sample_timeout_s_ = 2.0;
  bool mission_state_seen_ = false;
  robot_experiments::ExperimentMetrics metrics_;
  std::ofstream csv_;
  rclcpp::Subscription<robot_interfaces_core::msg::RobotState>::SharedPtr
      mission_state_subscription_;
  rclcpp::Subscription<robot_interfaces_core::msg::TrackingError>::SharedPtr
      tracking_subscription_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  rclcpp::Publisher<robot_interfaces_core::msg::NavigationStatistics>::SharedPtr
      stats_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ExperimentRunnerNode>());
  rclcpp::shutdown();
  return 0;
}
