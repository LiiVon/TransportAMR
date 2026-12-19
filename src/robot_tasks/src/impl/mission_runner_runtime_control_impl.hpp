/**
 * @file mission_runner_runtime_control_impl.hpp
 * @brief 任务运行器运行时模板实现。
 * @details 提供恢复状态与事件查询接口的模板成员定义。
 */

#pragma once

#include "mission_runner_node.hpp"

template <typename ResponseT>
void MissionRunnerNode::GetMissionRecoveryState(const std::shared_ptr<ResponseT> &response) const
{
  response->success = true;
  response->message = "mission recovery state";
  response->enabled = failure_recovery_enabled_;
  response->policy = failure_recovery_policy_;
  response->retry_limit = std::max(0, failure_retry_limit_);
  response->retry_count = current_failure_retry_count_;
  response->last_failed_mission_id = last_failed_mission_id_;
  response->last_failure_message = last_failure_message_;
  response->last_recovery_action = last_recovery_action_;
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::ListMissionEvents(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response) const
{
  const auto limit = robot_tasks::NormalizeEventLimit(request->limit, 20U, 200U);
  const auto events = robot_tasks::SelectRecentMissionEvents(
      mission_events_, limit, request->state_filter, request->mission_id_filter);
  for (const auto &event : events)
  {
    response->stamp.push_back(event.stamp);
    response->mission_ids.push_back(event.mission_id);
    response->states.push_back(event.state);
    response->previous_states.push_back(event.previous_state);
    response->messages.push_back(event.message);
    response->recoverable.push_back(event.recoverable);
  }
  response->success = true;
  response->message = "loaded " + std::to_string(events.size()) + " mission event(s)";
}

template <typename ServiceT>
bool MissionRunnerNode::SendControlRequest(const typename rclcpp::Client<ServiceT>::SharedPtr &client,
                        const std::string &service_name)
{
  if (!client->service_is_ready())
  {
    RCLCPP_WARN(get_logger(), "control service %s is not ready", service_name.c_str());
    return false;
  }
  client->async_send_request(std::make_shared<typename ServiceT::Request>());
  return true;
}
