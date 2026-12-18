/**
 * @file cmd_vel_mux_node.cpp
 * @brief 速度指令仲裁节点（指令仲裁层）。
 * @details 所属包：`robot_teleop`；所在层次：指令仲裁层。
 */

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces_navigation/msg/safety_state.hpp"
#include "robot_interfaces_core/srv/set_control_mode.hpp"
#include "robot_teleop/safety/cmd_vel_safety.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "robot_utils/config/topic_names.hpp"
#include "robot_utils/config/service_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;

using namespace std::chrono_literals;

namespace
{

  geometry_msgs::msg::Twist ZeroTwist()
  {
    return robot_teleop::MakeZeroTwist();
  }

}  // namespace

class CmdVelMuxNode final : public rclcpp::Node
{
public:
  CmdVelMuxNode()
      : Node("cmd_vel_mux_node")
  {
    active_source_ = declare_parameter<std::string>("default_source", "teleop");
    watchdog_timeout_ms_ = declare_parameter<int>("watchdog_timeout_ms", 500);
    dynamic_angular_limit_radps_ = declare_parameter<double>("dynamic_angular_limit_radps", 0.6);
    takeover_timeout_ms_ = declare_parameter<int>("takeover_timeout_ms", 500);
    require_safety_state_ = declare_parameter<bool>("require_safety_state", true);
    safety_state_timeout_ms_ = declare_parameter<int>("safety_state_timeout_ms", 1000);
    safety_state_startup_grace_ms_ =
        declare_parameter<int>("safety_state_startup_grace_ms", 2000);
    if (watchdog_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "watchdog_timeout_ms must be > 0, using 500");
      watchdog_timeout_ms_ = 500;
    }
    if (takeover_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "takeover_timeout_ms must be > 0, using 500");
      takeover_timeout_ms_ = 500;
    }
    if (safety_state_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "safety_state_timeout_ms must be > 0, using 1000");
      safety_state_timeout_ms_ = 1000;
    }
    if (safety_state_startup_grace_ms_ < 0)
    {
      RCLCPP_WARN(get_logger(), "safety_state_startup_grace_ms must be >= 0, using 2000");
      safety_state_startup_grace_ms_ = 2000;
    }
    started_stamp_ = now();

    cmd_publisher_ = create_publisher<geometry_msgs::msg::Twist>(topics::kCmdVel, 10);
    active_publisher_ = create_publisher<std_msgs::msg::String>(topics::kTeleopActiveSource, 10);
    estop_state_publisher_ =
        create_publisher<std_msgs::msg::Bool>(topics::kSystemEmergencyStop, 10);
    takeover_state_publisher_ = create_publisher<std_msgs::msg::Bool>(topics::kTeleopTakeover, 10);

    // 订阅 Nav2、路径跟踪、遥控速度指令；优先级与 twist_mux.yaml 保持一致。
    const int nav2_priority = declare_parameter<int>("nav2_priority", 40);
    const int tracking_priority = declare_parameter<int>("tracking_priority", 60);
    const int teleop_priority = declare_parameter<int>("teleop_priority", 100);
    AddInput("nav2", topics::kNav2CmdVel, nav2_priority);
    AddInput("tracking", topics::kTrackingCmdVel, tracking_priority);
    AddInput("teleop", topics::kTeleopCmdVel, teleop_priority);
    // 订阅人工接管状态
    takeover_subscription_ =
        create_subscription<std_msgs::msg::Bool>(topics::kTeleopManualState, 10,
                                                 [this](std_msgs::msg::Bool::SharedPtr msg)
                                                 {
                                                   manual_takeover_ = msg->data;
                                                   manual_takeover_stamp_ = now();
                                                   manual_takeover_received_ = true;
                                                 });
    // 订阅导航安全状态
    safety_subscription_ = create_subscription<robot_interfaces_navigation::msg::SafetyState>(
        topics::kNavigationSafetyState, 10,
        [this](robot_interfaces_navigation::msg::SafetyState::SharedPtr msg)
        {
          runtime_safety_stop_ = msg->safety_stop;
          dynamic_speed_limit_mps_ = msg->effective_speed_limit_mps;
          safety_state_seen_ = true;
          safety_state_stamp_ = now();
        });

    // 创建指令来源切换服务
    set_source_service_ = create_service<robot_interfaces_core::srv::SetControlMode>(
        services::kTeleopSetSource,
        [this](const std::shared_ptr<robot_interfaces_core::srv::SetControlMode::Request> request,
               std::shared_ptr<robot_interfaces_core::srv::SetControlMode::Response> response)
        {
          SetSource(request, response);
        });

    // 创建急停开启/解除服务
    enable_estop_service_ = create_service<std_srvs::srv::SetBool>(
        services::kTeleopEnableEmergencyStop,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
          SetEmergencyStop(request, response, true);
        });
    clear_estop_service_ = create_service<std_srvs::srv::SetBool>(
        services::kTeleopClearEmergencyStop,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
          SetEmergencyStop(request, response, false);
        });

    timer_ = create_wall_timer(50ms,
                               [this]()
                               {
                                 Tick();
                               });
  }

private:
  struct InputState
  {
    geometry_msgs::msg::Twist last_twist;
    rclcpp::Time last_stamp;
    bool received = false;
    int priority = 0;
  };

  void AddInput(const std::string &name, const std::string &topic, const int priority)
  {
    inputs_[name] = InputState{ZeroTwist(), now(), false, priority};
    subscriptions_.push_back(create_subscription<geometry_msgs::msg::Twist>(
        topic, 10,
        [this, name](geometry_msgs::msg::Twist::SharedPtr msg)
        {
          inputs_[name].last_twist = *msg;
          inputs_[name].last_stamp = now();
          inputs_[name].received = true;
        }));
  }

  template <typename RequestT, typename ResponseT>
  void SetSource(const std::shared_ptr<RequestT> &request,
                 const std::shared_ptr<ResponseT> &response)
  {
    if (inputs_.find(request->mode) == inputs_.end())
    {
      response->success = false;
      response->message = "unknown cmd source: " + request->mode;
      return;
    }
    active_source_ = request->mode;
    response->success = true;
    response->message = "preferred cmd source set to " + active_source_;
  }

  void SetEmergencyStop(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                        std::shared_ptr<std_srvs::srv::SetBool::Response> response,
                        const bool target_state)
  {
    // 置位与解除严格分离：两个服务只接受 data=true，
    // 避免 enable 服务传 false 变成“隐藏解锁通道”。
    if (!request->data)
    {
      response->success = false;
      response->message =
          std::string(target_state ? "enable" : "clear") + " service requires data=true; use " +
          (target_state ? "/teleop/clear_emergency_stop" : "/teleop/enable_emergency_stop") +
          " instead";
      return;
    }
    const bool changed = emergency_stop_ != target_state;
    emergency_stop_ = target_state;
    response->success = true;
    response->message =
        target_state ? "emergency stop active"
                     : (changed ? "emergency stop cleared" : "emergency stop already cleared");
  }

  bool WatchdogExpired(const InputState &input) const
  {
    if (!input.received)
    {
      return true;
    }
    const auto age_ms = (now() - input.last_stamp).nanoseconds() / 1000000;
    return age_ms > watchdog_timeout_ms_;
  }

  bool SafetyStateAllowsMotion() const
  {
    const auto stamp = now();
    robot_teleop::SafetyStateGuardRequest request;
    request.require_safety_state = require_safety_state_;
    request.seen = safety_state_seen_;
    request.safety_stop = runtime_safety_stop_;
    request.uptime_ms = (stamp - started_stamp_).nanoseconds() / 1000000.0;
    request.age_ms = safety_state_seen_
                         ? (stamp - safety_state_stamp_).nanoseconds() / 1000000.0
                         : 0.0;
    request.timeout_ms = static_cast<double>(safety_state_timeout_ms_);
    request.startup_grace_ms = static_cast<double>(safety_state_startup_grace_ms_);
    return robot_teleop::SafetyStateGuardAllowsMotion(request);
  }

  // 接管状态过期即视为“未接管”，避免发布者异常退出后导航被永久压制。
  bool ManualTakeoverActive() const
  {
    if (!manual_takeover_received_ || !manual_takeover_)
    {
      return false;
    }
    const auto age_ms = (now() - manual_takeover_stamp_).nanoseconds() / 1000000;
    return age_ms <= takeover_timeout_ms_;
  }

  std::string SelectSourceByPriority(const bool takeover_active) const
  {
    std::vector<robot_teleop::CommandSourceCandidate> candidates;
    candidates.reserve(inputs_.size());
    for (const auto &entry : inputs_)
    {
      candidates.push_back(
          robot_teleop::CommandSourceCandidate{entry.first, entry.second.priority,
                                               !WatchdogExpired(entry.second)});
    }
    return robot_teleop::SelectActiveCommandSource(active_source_, takeover_active, candidates);
  }

  void Tick()
  {
    // 正常导航控制：按新鲜度与优先级自动仲裁 Nav2 / tracking / teleop；
    // 人工接管：锁定 teleop，超时后自动恢复低优先级输入。
    const bool takeover_active = ManualTakeoverActive();
    const std::string selected_source = SelectSourceByPriority(takeover_active);
    const bool runtime_safety_stop = !SafetyStateAllowsMotion();
    if (runtime_safety_stop)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "navigation safety state unavailable, stale, or stopped; "
                           "forcing zero velocity");
    }

    std_msgs::msg::String active_msg;
    active_msg.data = robot_teleop::DescribeCommandState(emergency_stop_, runtime_safety_stop,
                                                         takeover_active, selected_source);
    active_publisher_->publish(active_msg);
    std_msgs::msg::Bool estop_msg;
    estop_msg.data = emergency_stop_;
    estop_state_publisher_->publish(estop_msg);
    std_msgs::msg::Bool takeover_msg;
    takeover_msg.data = takeover_active;
    takeover_state_publisher_->publish(takeover_msg);

    const auto input_it = inputs_.find(selected_source);
    const bool input_available = input_it != inputs_.end();
    const bool input_fresh = input_available && !WatchdogExpired(input_it->second);

    robot_teleop::CmdVelSafetyGateRequest gate_request;
    gate_request.input_twist = input_available ? input_it->second.last_twist : ZeroTwist();
    gate_request.emergency_stop = emergency_stop_;
    gate_request.runtime_safety_stop = runtime_safety_stop;
    gate_request.input_available = input_available;
    gate_request.input_fresh = input_fresh;
    gate_request.dynamic_speed_limit_mps = dynamic_speed_limit_mps_;
    gate_request.dynamic_angular_limit_radps = dynamic_angular_limit_radps_;
    const auto gate_decision = robot_teleop::EvaluateCmdVelSafetyGate(gate_request);

    if (gate_decision.stop_reason == robot_teleop::CmdVelStopReason::kInputUnavailable)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "cmd_vel source '%s' is not registered; publishing zero twist",
                           selected_source.c_str());
    }
    else if (gate_decision.stop_reason == robot_teleop::CmdVelStopReason::kInputStale)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "cmd_vel source '%s' watchdog expired; publishing zero twist",
                           selected_source.c_str());
    }
    cmd_publisher_->publish(gate_decision.output_twist);
  }

  std::string active_source_;
  int watchdog_timeout_ms_;
  int takeover_timeout_ms_;
  bool require_safety_state_ = true;
  int safety_state_timeout_ms_ = 1000;
  int safety_state_startup_grace_ms_ = 2000;
  bool emergency_stop_ = false;
  bool manual_takeover_ = false;
  bool manual_takeover_received_ = false;
  bool runtime_safety_stop_ = false;
  bool safety_state_seen_ = false;
  double dynamic_speed_limit_mps_ = 0.0;
  double dynamic_angular_limit_radps_ = 0.6;
  std::unordered_map<std::string, InputState> inputs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> subscriptions_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr takeover_subscription_;
  rclcpp::Time manual_takeover_stamp_;
  rclcpp::Time safety_state_stamp_;
  rclcpp::Time started_stamp_;
  rclcpp::Subscription<robot_interfaces_navigation::msg::SafetyState>::SharedPtr
      safety_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr active_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr takeover_state_publisher_;
  rclcpp::Service<robot_interfaces_core::srv::SetControlMode>::SharedPtr set_source_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_estop_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr clear_estop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelMuxNode>());
  rclcpp::shutdown();
  return 0;
}
