/**
 * @file fault_supervisor_node.cpp
 * @brief 故障监督器节点（节点入口层）：把 /system/health 转成急停动作。
 * @details 所属包：`robot_utils`；所在层次：节点入口层。
 *
 * 分工：1. system_monitor_node   负责 机器人现在是否健康？哪里出现了问题？
 *      2. fault_supervisor_node 负责 如果机器人不健康，应该采取什么措施？
 *       二者分开，避免一处既判定又执行、难以单独测试。
 *
 * 输入：/system/health（robot_interfaces_core/RobotState，state ∈ OK|WARN|ERROR）
 * 输出：/system/fault_state（同样的 RobotState，反映监督器自身状态机）
 * 动作：调用 /teleop/enable_emergency_stop / /teleop/clear_emergency_stop（data=true）
 *
 * 状态机：
 *   WAITING     启动宽限期内尚未收到 /system/health，或急停服务尚未就绪
 *   ARMING      启动宽限期内等待健康结论，避免启动瞬态误触发
 *   FAULT       健康缺失/断流/ERROR，持续确认急停已置位（recoverable=false）
 *   RECOVERING  健康恢复且允许清除，等待实际急停反馈确认已解除
 *   CLEAR       健康正常且没有未完成的急停故障
 *
 * 设计要点：
 *   * 所有服务调用都带冷却（command_cooldown_ms），并且必须收到成功响应；
 *   * 通过 /system/emergency_stop 确认实际状态，只有确认解除才报告 CLEAR；
 *   * 单线程 spin，状态变量无需加锁；
 *   * 急停是“安全侧”动作：宁可多停一次，也不要在 ERROR 时继续运行。
 */

#include <chrono>
#include <cstdint>
#include <exception>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces_core/msg/robot_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "robot_utils/config/topic_names.hpp"
#include "robot_utils/config/service_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;

using namespace std::chrono_literals;

class FaultSupervisorNode final : public rclcpp::Node
{
public:
  /**
   * @brief 构造节点：声明参数、建立发布/订阅与服务客户端、启动 100 ms 监督定时器。
   * @details 参数：
   *          auto_clear           健康恢复后是否自动解除急停（默认 true）
   *          command_cooldown_ms  两次急停/解除命令之间的最小间隔（毫秒，默认 500）
   *          startup_grace_ms     启动宽限期（毫秒，默认 2000），期间 ERROR 不触发急停
   *          health_timeout_ms    /system/health 断流判定时间（默认 2000）
   *          estop_state_timeout_ms /system/emergency_stop 确认超时（默认同 health_timeout_ms）
   *          command_response_timeout_ms 异步服务响应超时（默认 1000）
   */
  FaultSupervisorNode()
      : Node("fault_supervisor_node")
  {
    // 故障恢复后是否自动请求解除急
    auto_clear_ = declare_parameter<bool>("auto_clear", true);

    // 两次服务命令之间的最小间隔
    command_cooldown_ms_ = declare_parameter<int>("command_cooldown_ms", 500);
    
    // 启动宽限期（毫秒），期间 ERROR 不触发急停
    startup_grace_ms_ = declare_parameter<int>("startup_grace_ms", 2000);

    // 健康消息超时时间（毫秒），超过这个时间没收到 /system/health 就判定为 stale
    health_timeout_ms_ = declare_parameter<int>("health_timeout_ms", 2000);
    if (health_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "health_timeout_ms must be > 0, using 2000");
      health_timeout_ms_ = 2000;
    }
    if (command_cooldown_ms_ < 0)
    {
      RCLCPP_WARN(get_logger(), "command_cooldown_ms must be >= 0, using 500");
      command_cooldown_ms_ = 500;
    }
    if (startup_grace_ms_ < 0)
    {
      RCLCPP_WARN(get_logger(), "startup_grace_ms must be >= 0, using 2000");
      startup_grace_ms_ = 2000;
    }
    command_response_timeout_ms_ =
        declare_parameter<int>("command_response_timeout_ms", 1000);
    if (command_response_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "command_response_timeout_ms must be > 0, using 1000");
      command_response_timeout_ms_ = 1000;
    }
    estop_state_timeout_ms_ = declare_parameter<int>("estop_state_timeout_ms", health_timeout_ms_);
    if (estop_state_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "estop_state_timeout_ms must be > 0, using health_timeout_ms");
      estop_state_timeout_ms_ = health_timeout_ms_;
    }
    started_stamp_ = now();

    // 状态发布 发布监督器自身的状态 发布到 /system/fault_state，供诊断面板显示 
    state_publisher_ =
        create_publisher<robot_interfaces_core::msg::RobotState>(topics::kSystemFaultState, 10);

    // 订阅 /system/health  来着 system_monitor_node 的健康结论
    health_subscription_ = create_subscription<robot_interfaces_core::msg::RobotState>(
        topics::kSystemHealth, 10,
        [this](robot_interfaces_core::msg::RobotState::SharedPtr msg)
        {
          last_health_ = *msg;
          health_seen_ = true;
          last_health_stamp_ = now();
        });

    // 实际急停状态反馈：用于确认安全闸门是否真的置位/解除，而不是假定请求已生效。
    estop_subscription_ = create_subscription<std_msgs::msg::Bool>(
        topics::kSystemEmergencyStop, 10,
        [this](std_msgs::msg::Bool::SharedPtr msg)
        {
          actual_emergency_stop_ = msg->data;
          actual_emergency_stop_seen_ = true;
          last_emergency_stop_stamp_ = now();
        });

    // 服务客户端：调用安全闸门的急停/解除服务
    enable_estop_client_ =
        create_client<std_srvs::srv::SetBool>(services::kTeleopEnableEmergencyStop);
    clear_estop_client_ =
        create_client<std_srvs::srv::SetBool>(services::kTeleopClearEmergencyStop);

    // 100 ms 周期监督定时器
    timer_ = create_wall_timer(100ms,
                               [this]()
                               {
                                 Tick();
                               });
  }

private:
  /**
   * @brief 冷却是否结束（可否再发一次急停/解除命令）。
   * @return 从未发过命令，或距上次命令已超过 command_cooldown_ms_ 时返回 true
   */
  bool CooldownReady() const
  {
    if (last_command_stamp_.nanoseconds() == 0)
    {
      return true;
    }
    return ((now() - last_command_stamp_).nanoseconds() / 1000000) >= command_cooldown_ms_;
  }

  /**
   * @brief 健康是否进入必须触发急停处置的状态。
   * @details 启动宽限结束后仍未收到健康、健康断流或健康为 ERROR 时返回 true。
   */
  bool HealthFaultActive() const
  {
    if (!health_seen_)
    {
      return !InStartupGrace();
    }
    if (HealthStale())
    {
      return true;
    }
    return last_health_.state == "ERROR";
  }

  bool EstopStateFresh() const
  {
    if (!actual_emergency_stop_seen_)
    {
      return false;
    }
    const auto age_ms =
        (now() - last_emergency_stop_stamp_).nanoseconds() / 1000000;
    return age_ms <= estop_state_timeout_ms_;
  }

  bool EstopActiveConfirmed() const
  {
    return EstopStateFresh() && actual_emergency_stop_;
  }

  bool EstopClearConfirmed() const
  {
    return EstopStateFresh() && !actual_emergency_stop_;
  }

  /**
   * @brief 监督主循环（每 100 ms 一次），按状态机决定是否动作。
   * @details 健康缺失/超时/ERROR 均进入故障；只有实际急停反馈确认后才允许回到
   *          CLEAR。服务调用采用异步回调，不等待响应，失败时在冷却后重试。
   */
  void Tick()
  {
    if (!health_seen_ && InStartupGrace())
    {
      SetState("ARMING", "waiting for /system/health", true);
      return;
    }

    if (HealthFaultActive())
    {
      fault_active_ = true;
      if (!EstopActiveConfirmed())
      {
        RequestEmergencyStop();
      }

      if (!health_seen_)
      {
        SetState("FAULT", "system health unavailable after startup grace", false);
      }
      else if (HealthStale())
      {
        SetState("FAULT",
                 "system health stale: no /system/health within " +
                     std::to_string(health_timeout_ms_) + " ms",
                 false);
      }
      else
      {
        SetState("FAULT", "emergency stop requested: " + last_health_.message, false);
      }
      return;
    }

    if (fault_active_)
    {
      if (auto_clear_ && HealthAllowsClear())
      {
        if (EstopClearConfirmed())
        {
          fault_active_ = false;
          SetState("CLEAR", "emergency stop confirmed cleared", true);
          return;
        }
        RequestEmergencyClear();
        SetState("RECOVERING", "waiting for confirmed emergency stop clear", true);
        return;
      }

      if (!EstopActiveConfirmed())
      {
        RequestEmergencyStop();
      }
      SetState("FAULT", "emergency stop remains required: " + last_health_.message, false);
      return;
    }

    SetState("CLEAR", "system health " + last_health_.state, true);
  }

  void RefreshCommandInFlightTimeout()
  {
    if (!command_in_flight_)
    {
      return;
    }
    const auto age_ms =
        (now() - last_command_stamp_).nanoseconds() / 1000000;
    if (age_ms > command_response_timeout_ms_)
    {
      command_in_flight_ = false;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "emergency stop response timed out after %d ms; retrying",
                           command_response_timeout_ms_);
    }
  }

  void RequestEmergencyStop()
  {
    RefreshCommandInFlightTimeout();
    if (command_in_flight_ || !CooldownReady())
    {
      return;
    }
    if (!enable_estop_client_->service_is_ready())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "waiting for %s", services::kTeleopEnableEmergencyStop);
      return;
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = true;
    last_command_stamp_ = now();
    command_in_flight_ = true;
    const auto sequence = ++command_sequence_;
    enable_estop_client_->async_send_request(
        request,
        [this, sequence](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
          HandleCommandResponse(future, "enable", sequence);
        });
  }

  void RequestEmergencyClear()
  {
    RefreshCommandInFlightTimeout();
    if (command_in_flight_ || !CooldownReady())
    {
      return;
    }
    if (!clear_estop_client_->service_is_ready())
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "waiting for %s", services::kTeleopClearEmergencyStop);
      return;
    }
    auto request = std::make_shared<std_srvs::srv::SetBool::Request>();
    request->data = true;
    last_command_stamp_ = now();
    command_in_flight_ = true;
    const auto sequence = ++command_sequence_;
    clear_estop_client_->async_send_request(
        request,
        [this, sequence](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
          HandleCommandResponse(future, "clear", sequence);
        });
  }

  void HandleCommandResponse(
      const rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture &future,
      const char *action, const std::uint64_t sequence)
  {
    if (sequence == command_sequence_)
    {
      command_in_flight_ = false;
    }
    try
    {
      const auto response = future.get();
      if (!response || !response->success)
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "emergency stop %s rejected: %s", action,
                             response ? response->message.c_str() : "empty response");
        return;
      }
      RCLCPP_DEBUG(get_logger(), "emergency stop %s command accepted", action);
    }
    catch (const std::exception &error)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "emergency stop %s response failed: %s", action,
                           error.what());
    }
  }

  /**
   * @brief 是否仍处于启动宽限期。
   * @return 距节点启动不足 startup_grace_ms_ 时返回 true
   * @details 启动瞬间各节点尚未发布数据，健康结论可能是 ERROR；
   *          宽限期内只报 ARMING，不真的拉急停。
   */
  bool InStartupGrace() const
  {
    return ((now() - started_stamp_).nanoseconds() / 1000000) < startup_grace_ms_;
  }

  /**
   * @brief /system/health 是否已断流。
   * @return 已收到过健康消息且超过 health_timeout_ms_ 未更新时返回 true
   * @details 从未收到过返回 false：启动阶段由 WAITING 负责，不把“尚未开始”当成“断流”。
   */
  bool HealthStale() const
  {
    if (!health_seen_)
    {
      return false;
    }
    const auto age_ms = (now() - last_health_stamp_).nanoseconds() / 1000000;
    return age_ms > health_timeout_ms_;
  }

  /**
   * @brief 当前健康状态是否允许解除急停。
   * @return 健康为 OK 时 true；健康为 WARN 且原因**只是**“急停激活”时也 true
   * @details 后者是必须的特例：急停激活会让 health 变成 WARN，
   *          若不排除这一点，解除急停后又被判“可清除”的条件永远无法满足，
   *          会卡在 FAULT 里出不来。
   */
  bool HealthAllowsClear() const
  {
    if (last_health_.state == "OK")
    {
      return true;
    }
    return last_health_.state == "WARN" &&
           last_health_.message.find("emergency stop active") != std::string::npos;
  }

  /**
   * @brief 更新内部状态并立即发布。
   * @param state 状态机状态（WAITING/ARMING/FAULT/RECOVERING/CLEAR）
   * @param message 人类可读原因（含触发该项的健康摘要）
   * @param recoverable 是否可自动恢复
   */
  void SetState(const std::string &state, const std::string &message, const bool recoverable)
  {
    current_state_ = state;
    current_message_ = message;
    recoverable_ = recoverable;
    PublishState();
  }

  /**
   * @brief 发布 /system/fault_state。
   * @details active_goal_id 恒为空（监督器不承载任务）；previous_state 记录上一拍状态，
   *          便于用 topic echo 观察状态跳变。
   */
  void PublishState()
  {
    robot_interfaces_core::msg::RobotState state;
    state.header.stamp = now();
    state.state = current_state_;
    state.previous_state = previous_state_;
    state.active_goal_id = "";
    state.message = current_message_;
    state.recoverable = recoverable_;
    state_publisher_->publish(state);
    previous_state_ = current_state_;
  }

  // ---- 参数 ----
  bool auto_clear_ = true;
  int command_cooldown_ms_ = 500;
  int startup_grace_ms_ = 2000;
  int health_timeout_ms_ = 2000;
  int command_response_timeout_ms_ = 1000;
  int estop_state_timeout_ms_ = 2000;
  // ---- 运行状态 ----
  bool health_seen_ = false;
  bool fault_active_ = false;
  bool command_in_flight_ = false;
  std::uint64_t command_sequence_ = 0;
  bool actual_emergency_stop_seen_ = false;
  bool actual_emergency_stop_ = false;
  bool recoverable_ = true;
  std::string current_state_ = "WAITING";
  std::string previous_state_ = "UNKNOWN";
  std::string current_message_ = "waiting for /system/health";
  // ---- 输入快照与时间戳 ----
  robot_interfaces_core::msg::RobotState last_health_;
  rclcpp::Time started_stamp_;
  rclcpp::Time last_health_stamp_;
  rclcpp::Time last_emergency_stop_stamp_;
  rclcpp::Time last_command_stamp_;
  rclcpp::Publisher<robot_interfaces_core::msg::RobotState>::SharedPtr state_publisher_;
  rclcpp::Subscription<robot_interfaces_core::msg::RobotState>::SharedPtr health_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr estop_subscription_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr enable_estop_client_;
  rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr clear_estop_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FaultSupervisorNode>());
  rclcpp::shutdown();
  return 0;
}


