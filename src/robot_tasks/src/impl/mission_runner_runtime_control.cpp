/**
 * @file mission_runner_runtime_control.cpp
 * @brief 任务运行器运行时控制。
 * @details 负责导航 action 生命周期、恢复、资源清理、心跳与状态发布。
 */

#include "mission_runner_node.hpp"

void MissionRunnerNode::SendMissionGoal(const NavigateSequence::Goal &goal,
                     const std::shared_ptr<std_srvs::srv::Trigger::Response> &response,
                     const std::string &accepted_message)
{
  auto options = rclcpp_action::Client<NavigateSequence>::SendGoalOptions();
  options.goal_response_callback = [this](GoalHandleNavigateSequence::SharedPtr goal_handle)
  {
    if (!goal_handle)
    {
      mission_active_ = false;
      current_goal_handle_.reset();
      SetState("ERROR", "navigate sequence rejected mission profile", true);
      return;
    }
    current_goal_handle_ = goal_handle;
    if (cancellation_requested_)
    {
      // 取消发生在“goal 已发出、尚未被接受”的窗口内：
      // 必须在此刻撤销，否则任务会照常执行（用户感知为“取消失效”）。
      action_client_->async_cancel_goal(goal_handle);
      SetState("CANCELING", "cancellation applied right after goal acceptance", true);
      return;
    }
    SetState("RUNNING", "mission accepted by navigate sequence", true);
  };
  options.result_callback = [this](const GoalHandleNavigateSequence::WrappedResult &result)
  {
    const auto dock_profile = LoadDockProfile(nullptr);
    const std::string completed_mission_id = profile_.has_value() ? profile_->mission_id : "";
    const bool completed_dock =
        !completed_mission_id.empty() &&
        ((dock_profile.has_value() && completed_mission_id == dock_profile->mission_id) ||
         dock_by_mission_.find(completed_mission_id) != dock_by_mission_.end());
    mission_active_ = false;
    paused_ = false;
    current_goal_handle_.reset();
    robot_tasks::MissionResultWorkflowInput result_input;
    result_input.code = ToMissionActionResultCode(result.code);
    result_input.result_success = result.result && result.result->success;
    result_input.result_message = result.result ? result.result->message : "";
    result_input.cancellation_requested = cancellation_requested_;
    result_input.completed_dock = completed_dock;
    const auto mission_result = robot_tasks::TickMissionResultBehaviorTree(result_input);
    if (!mission_result.success)
    {
      SetState("ERROR", "mission result behavior tree failed", true);
      return;
    }
    const auto &result_decision = mission_result.decision;

    if (!ApplyMissionResultDecision(result_decision, completed_mission_id, completed_dock))
    {
      return;
    }
    ApplyMissionResultPostActions(result_decision, completed_dock, dock_profile);
  };
  options.feedback_callback =
      [this](GoalHandleNavigateSequence::SharedPtr,
             const std::shared_ptr<const NavigateSequence::Feedback> feedback)
  {
    current_goal_index_ = feedback->current_goal_index;
    if (feedback->state == "paused")
    {
      paused_ = true;
      SetState("PAUSED", feedback->message, true);
    }
    else if (paused_)
    {
      SetState("PAUSED", feedback->state + ": " + feedback->message, true);
    }
    else
    {
      SetState("RUNNING", feedback->state + ": " + feedback->message, true);
    }
  };

  mission_active_ = true;
  autostart_sent_ = true;
  SetState("STARTING", "sending mission profile to navigate sequence", true);
  try
  {
    action_client_->async_send_goal(goal, options);
  }
  catch (const std::exception &error)
  {
    mission_active_ = false;
    current_goal_handle_.reset();
    SetState("ERROR", std::string("failed to send navigate sequence goal: ") + error.what(),
             true);
    if (response != nullptr)
    {
      response->success = false;
      response->message = "failed to submit navigate sequence goal";
    }
    return;
  }
  if (response != nullptr)
  {
    response->success = true;
    // action 接受结果由 goal_response_callback 异步更新到 /mission/state 与事件日志。
    response->message = accepted_message + "; goal submitted, awaiting navigate sequence acceptance";
  }
}

bool MissionRunnerNode::ApplyMissionResultDecision(const robot_tasks::MissionResultWorkflowDecision &result_decision,
                                const std::string &completed_mission_id,
                                const bool completed_dock)
{
  if (result_decision.clear_cancellation_requested)
  {
    cancellation_requested_ = false;
  }
  if (result_decision.mark_docking_terminal)
  {
    MarkDockingMissionTerminal(completed_mission_id, result_decision.docking_terminal_state,
                               result_decision.docking_terminal_message);
  }
  if (result_decision.release_all_resources)
  {
    ReleaseAllResourcesForMission(completed_mission_id);
  }
  else if (result_decision.release_route_locks)
  {
    ReleaseRouteLocksForMission(completed_mission_id);
  }

  if (result_decision.probe_docking_contact_failure)
  {
    if (HandleDockingContactFailure(completed_mission_id))
    {
      HandleMissionFailure("docking contact failed", false);
      return false;
    }
  }
  if (result_decision.reset_failure_retry_count)
  {
    current_failure_retry_count_ = 0;
  }
  if (result_decision.mark_resource_occupied)
  {
    MarkResourceOccupiedForMission(completed_mission_id);
  }
  if (result_decision.complete_docking)
  {
    CompleteDockingMission(completed_mission_id);
  }

  if (result_decision.handle_failure)
  {
    HandleMissionFailure(result_decision.failure_message, completed_dock);
  }
  else
  {
    SetState(result_decision.state, result_decision.state_message, result_decision.recoverable);
  }

  return true;
}

void
MissionRunnerNode::ApplyMissionResultPostActions(const robot_tasks::MissionResultWorkflowDecision &result_decision,
                              const bool completed_dock,
                              const std::optional<robot_tasks::MissionProfile> &dock_profile)
{
  robot_tasks::MissionResultPostActionRequest request;
  request.mission_succeeded = result_decision.mission_succeeded;
  request.return_to_dock_after_mission = return_to_dock_after_mission_;
  request.completed_dock = completed_dock;
  request.mission_queue_empty = mission_queue_.empty();
  request.dock_profile_available = dock_profile.has_value();
  request.existing_queue_start_requested = queue_start_requested_;
  request.auto_start_queue = auto_start_queue_;
  request.queue_running = queue_running_;
  const auto post_actions = robot_tasks::PlanMissionResultPostActions(request);
  if (post_actions.queue_dock_after_result)
  {
    QueueDockMission(*dock_profile, "mission queue completed");
  }
  queue_start_requested_ = post_actions.queue.queue_start_requested;
  queue_running_ = post_actions.queue.queue_running;
}

void MissionRunnerNode::PauseMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  // 站点运输执行期间 mission_active_ 可能为 false（由 active_station_transport_id_
  // 表示），必须用 RunnerBusy() 判定，否则操作台无法暂停运输任务。
  if (!RunnerBusy())
  {
    response->success = false;
    response->message = "no active mission profile to pause";
    return;
  }
  if (!SendControlRequest<std_srvs::srv::Trigger>(pause_client_, pause_service_name_))
  {
    response->success = false;
    response->message = "navigate sequence pause service is unavailable";
    return;
  }
  paused_ = true;
  SetState("PAUSED", "mission profile pause requested", true);
  response->success = true;
  response->message = "mission profile pause requested";
}

void MissionRunnerNode::ResumeMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  if (!RunnerBusy() || !paused_)
  {
    response->success = false;
    response->message = "no paused mission profile to resume";
    return;
  }
  if (!SendControlRequest<std_srvs::srv::Trigger>(resume_client_, resume_service_name_))
  {
    response->success = false;
    response->message = "navigate sequence resume service is unavailable";
    return;
  }
  paused_ = false;
  SetState("RUNNING", "mission profile resume requested", true);
  response->success = true;
  response->message = "mission profile resume requested";
}

void MissionRunnerNode::CancelMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  if (!RunnerBusy())
  {
    response->success = false;
    response->message = "no active mission profile to cancel";
    return;
  }
  if (!RequestActiveMissionCancel("mission profile cancellation requested"))
  {
    response->success = false;
    response->message = "no active navigation goal or cancel service available";
    return;
  }
  response->success = true;
  response->message = "mission profile cancellation requested";
}

void MissionRunnerNode::ResetMissionRecoveryState(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  const auto *transport = FindActiveStationTransport();
  if (transport != nullptr &&
      transport->state.phase == robot_tasks::StationTransportPhase::kNeedsOperator)
  {
    response->success = false;
    response->message =
        "clear the physical payload with /facility/set_payload_loaded before resetting recovery";
    return;
  }
  current_failure_retry_count_ = 0;
  active_recovery_mission_id_.clear();
  last_failed_mission_id_.clear();
  last_failure_message_.clear();
  last_recovery_action_.clear();
  if (current_state_ == "NEEDS_OPERATOR")
  {
    SetState("READY", "mission recovery state reset", true);
  }
  response->success = true;
  response->message = "mission recovery state reset";
}

void MissionRunnerNode::MarkResourceOccupiedForMission(const std::string &mission_id)
{
  robot_tasks::MarkResourceOccupiedForMission(facility_reservations_,
                                              facility_resource_by_mission_, mission_id);
}

void MissionRunnerNode::ReleaseResourceForMission(const std::string &mission_id)
{
  robot_tasks::ReleaseResourceForMission(facility_reservations_, facility_resource_by_mission_,
                                         mission_id);
}

void MissionRunnerNode::ReleaseAllResourcesForMission(const std::string &mission_id)
{
  robot_tasks::TickMissionResourceCleanupBehaviorTree(
      robot_tasks::MissionResourceCleanupBehaviorTreeInput{
          facility_reservations_, facility_resource_by_mission_, route_locks_,
          route_locks_by_mission_, mission_id});
}

void MissionRunnerNode::CompleteDockingMission(const std::string &mission_id)
{
  const auto transition =
      robot_tasks::CompleteDockingSubflow(dock_states_, dock_by_mission_, facility_reservations_,
                                          facility_resource_by_mission_, mission_id);
  if (!transition.changed)
  {
    return;
  }
  RecordMissionEventFor(mission_id, transition.event_state, transition.previous_state,
                        transition.event_message, transition.event_recoverable);
}

bool MissionRunnerNode::HandleDockingContactFailure(const std::string &mission_id)
{
  const auto transition = robot_tasks::StageDockingContactRetry(
      dock_states_, dock_by_mission_, facility_reservations_, facility_resource_by_mission_,
      mission_id);
  if (!transition.changed)
  {
    return false;
  }
  RecordMissionEventFor(mission_id, transition.event_state, transition.previous_state,
                        transition.event_message, transition.event_recoverable);
  return true;
}

void MissionRunnerNode::MarkDockingMissionTerminal(const std::string &mission_id, const std::string &state,
                                const std::string &message)
{
  const auto transition = robot_tasks::MarkDockingSubflowTerminal(dock_states_, dock_by_mission_,
                                                                  mission_id, state, message);
  if (!transition.changed)
  {
    return;
  }
  RecordMissionEventFor(mission_id, transition.event_state, transition.previous_state,
                        transition.event_message, transition.event_recoverable);
}

void MissionRunnerNode::HandleMissionFailure(const std::string &failure_message, const bool completed_dock)
{
  const std::string mission_id = profile_.has_value() ? profile_->mission_id : "";
  last_failed_mission_id_ = mission_id;
  last_failure_message_ = failure_message;

  robot_tasks::MissionRecoveryConfig config;
  config.enabled = failure_recovery_enabled_;
  config.policy = failure_recovery_policy_;
  config.retry_limit = std::max(0, failure_retry_limit_);

  robot_tasks::MissionRecoveryBehaviorTreeInput input;
  input.config = config;
  input.retry_count = current_failure_retry_count_;
  input.is_dock_mission = completed_dock;
  input.mission_id = mission_id;
  input.failure_message = failure_message;
  input.mission_file = mission_file_;
  input.recovery_priority = failure_recovery_priority_;
  input.next_queue_sequence = next_queue_sequence_;
  if (profile_.has_value())
  {
    input.active_profile = *profile_;
  }

  const auto recovery = robot_tasks::TickMissionRecoveryBehaviorTree(input);
  current_failure_retry_count_ = recovery.retry_count;
  next_queue_sequence_ = recovery.next_queue_sequence;
  last_recovery_action_ = recovery.decision.action;

  if (recovery.retry_mission.has_value())
  {
    mission_queue_.push_back(*recovery.retry_mission);
    SortMissionQueue();
    queue_running_ = recovery.queue_running;
    queue_start_requested_ = recovery.queue_start_requested;
    SetState(recovery.state, recovery.state_message, recovery.recoverable);
    return;
  }
  if (recovery.request_dock_return)
  {
    SetState(recovery.state, recovery.state_message, recovery.recoverable);
    RequestDockReturn("mission failure recovery for " + mission_id, nullptr);
    return;
  }
  if (recovery.stop_queue)
  {
    queue_running_ = false;
    queue_start_requested_ = false;
    SetState(recovery.state, recovery.state_message, recovery.recoverable);
    return;
  }
  SetState(recovery.state, recovery.state_message, recovery.recoverable);
}

bool MissionRunnerNode::RequestActiveMissionCancel(const std::string &message)
{
  auto *transport = FindActiveStationTransport();
  if (transport != nullptr && !mission_active_)
  {
    const std::string mission_id = transport->state.mission_id;
    const auto transition = robot_tasks::PlanStationTransportCancel(transport->state);
    if (!transition.accepted)
    {
      SetState("ERROR", transition.message, false);
      return false;
    }
    transport->state = transition.next_state;
    if (transition.release_resources)
    {
      ReleaseAllResourcesForMission(mission_id);
      FinishStationTransportTerminal(mission_id, "CANCELED", transition.message, false);
    }
    else
    {
      SetState("NEEDS_OPERATOR", transition.message, false);
    }
    return true;
  }

  cancellation_requested_ = true;
  paused_ = false;
  SetState("CANCELING", message, true);
  bool requested = false;
  if (current_goal_handle_)
  {
    action_client_->async_cancel_goal(current_goal_handle_);
    requested = true;
  }
  if (SendControlRequest<std_srvs::srv::Trigger>(cancel_client_, cancel_service_name_))
  {
    requested = true;
  }
  return requested;
}

void MissionRunnerNode::Tick()
{
  robot_tasks::MissionRuntimeBehaviorTreeInput input;
  input.tick.autostart = autostart_;
  input.tick.autostart_sent = autostart_sent_;
  input.tick.mission_active = RunnerBusy();
  input.tick.queue_start_requested = queue_start_requested_;
  const auto runtime_tick = robot_tasks::TickMissionRuntimeBehaviorTree(input);
  if (!runtime_tick.success)
  {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "mission runtime behavior tree failed");
  }
  if (runtime_tick.success && runtime_tick.decision.start_default_mission)
  {
    StartMission(nullptr);
  }
  if (runtime_tick.success && runtime_tick.decision.start_queued_mission && !RunnerBusy())
  {
    if (runtime_tick.decision.clear_queue_start_request)
    {
      queue_start_requested_ = false;
    }
    StartNextQueuedMission(nullptr);
  }
  PublishState();
  PublishPayloadState();
  PublishLocalizationHealth();
  PublishSafetyState();
  ExpireStationConfirmations();
}

void MissionRunnerNode::SetState(const std::string &state, const std::string &message, const bool recoverable)
{
  previous_state_ = current_state_;
  current_state_ = state;
  last_message_ = message;
  recoverable_ = recoverable;
  RecordMissionEvent();
  PublishState();
}

void MissionRunnerNode::RecordMissionEventFor(const std::string &mission_id, const std::string &state,
                           const std::string &previous_state, const std::string &message,
                           const bool recoverable)
{
  robot_tasks::AppendMissionEvent(mission_events_,
                                  robot_tasks::MakeMissionEvent(std::to_string(now().seconds()),
                                                                mission_id, state, previous_state,
                                                                message, recoverable),
                                  500U);
}

void MissionRunnerNode::RecordMissionEvent()
{
  robot_tasks::AppendMissionEvent(
      mission_events_,
      robot_tasks::MakeMissionEvent(std::to_string(now().seconds()),
                                    profile_.has_value() ? profile_->mission_id : "",
                                    current_state_, previous_state_, last_message_, recoverable_),
      500U);
}

void MissionRunnerNode::PublishState()
{
  robot_interfaces_core::msg::RobotState state;
  state.header.stamp = now();
  state.state = current_state_;
  state.previous_state = previous_state_;
  state.active_goal_id = profile_.has_value() ? profile_->mission_id : "";
  state.message = last_message_;
  state.recoverable = recoverable_;
  state_publisher_->publish(state);
}

void MissionRunnerNode::PublishPayloadState()
{
  robot_interfaces_facility::msg::PayloadState state;
  state.header.stamp = now();
  state.loaded = payload_loaded_;
  state.payload_id = payload_id_;
  state.weight_kg = payload_weight_kg_;
  state.capacity_kg = payload_capacity_kg_;
  state.top_module_type = top_module_type_;
  state.state = payload_state_;
  state.last_action = payload_last_action_;
  state.message = payload_message_;
  payload_state_publisher_->publish(state);
}

void MissionRunnerNode::PublishLocalizationHealth()
{
  robot_interfaces_navigation::msg::LocalizationHealth state;
  state.header.stamp = now();
  state.localized = localization_localized_;
  state.state = localization_state_;
  state.covariance_xy = localization_covariance_xy_;
  state.covariance_threshold = localization_covariance_threshold_;
  state.station_id = localization_station_id_;
  state.message = localization_message_;
  localization_health_publisher_->publish(state);
}

void MissionRunnerNode::PublishSafetyState()
{
  robot_interfaces_navigation::msg::SafetyState state;
  state.header.stamp = now();
  state.obstacle_blocked = safety_obstacle_blocked_;
  state.safety_stop = safety_obstacle_blocked_ || !safety_stop_reason_.empty();
  state.state = SafetyStateName();
  state.runtime_speed_limit_mps = safety_runtime_speed_limit_mps_;
  state.zone_speed_limit_mps = safety_zone_speed_limit_mps_;
  state.effective_speed_limit_mps = EffectiveSafetySpeedLimit();
  state.stop_reason = safety_stop_reason_;
  state.blockage_id = safety_blockage_id_;
  state.mission_id = safety_mission_id_;
  state.message = safety_message_;
  safety_state_publisher_->publish(state);
}
