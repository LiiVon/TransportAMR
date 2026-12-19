/**
 * @file mission_runner_dispatch.cpp
 * @brief 任务运行器调度与派发。
 * @details 负责队列放行、路径锁、站点运输、回桩与导航任务派发。
 */

#include "mission_runner_node.hpp"

robot_tasks::MissionPreflightResult MissionRunnerNode::ValidateStationMissionForQueue(
    const robot_tasks::MissionProfile &profile, const robot_tasks::StationCatalog &catalog,
    const std::string &pickup_station, const std::string &dropoff_station) const
{
  const robot_navigation::ZoneCatalog zone_catalog(preflight_zones_file_);
  return robot_tasks::ValidateStationTransportPreflight(
      profile, catalog, pickup_station, dropoff_station, zone_catalog, MakePreflightConfig(),
      TryComputeNav2PathDistance(profile));
}

bool MissionRunnerNode::MissionIdActiveOrQueued(const std::string &mission_id) const
{
  const auto transport = station_transport_executions_.find(mission_id);
  if (transport != station_transport_executions_.end() &&
      !robot_tasks::IsStationTransportTerminal(transport->second.state.phase))
  {
    return true;
  }
  if (RunnerBusy() && ActiveMissionId() == mission_id)
  {
    return true;
  }
  return robot_tasks::MissionIdQueued(mission_queue_, mission_id);
}

std::unordered_set<std::string> MissionRunnerNode::ActiveOrQueuedMissionIds() const
{
  std::unordered_set<std::string> mission_ids;
  if (RunnerBusy() && !ActiveMissionId().empty())
  {
    mission_ids.insert(ActiveMissionId());
  }
  for (const auto &mission : mission_queue_)
  {
    mission_ids.insert(mission.profile.mission_id);
  }
  for (const auto &item : station_transport_executions_)
  {
    if (!robot_tasks::IsStationTransportTerminal(item.second.state.phase))
    {
      mission_ids.insert(item.first);
    }
  }
  return mission_ids;
}

std::string MissionRunnerNode::RouteLockId(const std::string &from, const std::string &to)
{
  return robot_tasks::RouteLockId(from, to);
}

std::vector<std::string> MissionRunnerNode::BuildRouteLockIds(const std::vector<std::string> &station_path) const
{
  return robot_tasks::BuildRouteLockIds(station_path, traffic_intersection_locks_enabled_);
}

bool MissionRunnerNode::ReserveRouteLocksForMission(const std::string &mission_id,
                                 const std::vector<std::string> &route_lock_ids,
                                 std::string *message)
{
  return robot_tasks::ReserveRouteLocksForMission(route_locks_, route_locks_by_mission_,
                                                  mission_id, route_lock_ids, message);
}

void MissionRunnerNode::ReleaseRouteLocksForMission(const std::string &mission_id)
{
  robot_tasks::ReleaseRouteLocksForMission(route_locks_, route_locks_by_mission_, mission_id);
}

void MissionRunnerNode::SortMissionQueue()
{
  robot_tasks::SortMissionQueue(mission_queue_);
}

void MissionRunnerNode::ApplyQueuedMissionStartPolicy(const bool start_if_idle, const bool preempt_current,
                                   const std::string &active_cancel_message)
{
  robot_tasks::QueuedMissionStartRequest request;
  request.start_if_idle = start_if_idle;
  request.preempt_current = preempt_current;
  request.mission_active = RunnerBusy();
  robot_tasks::QueuedMissionStartBehaviorTreeInput input;
  input.request = request;
  const auto start_result = robot_tasks::TickQueuedMissionStartBehaviorTree(input);
  const auto &decision = start_result.decision;
  if (decision.run_queue)
  {
    queue_running_ = true;
  }
  if (decision.request_queue_start)
  {
    queue_start_requested_ = true;
  }
  if (decision.cancel_active)
  {
    RequestActiveMissionCancel(active_cancel_message);
  }
}

robot_tasks::MissionQueueAdmissionDecision
MissionRunnerNode::AdmitQueuedMissions(const std::vector<QueuedMission> &missions, const bool start_if_idle,
                    const bool preempt_current, const std::string &active_cancel_message,
                    const std::string &response_message, const bool set_state_when_idle)
{
  for (const auto &mission : missions)
  {
    mission_queue_.push_back(mission);
  }
  SortMissionQueue();
  ApplyQueuedMissionStartPolicy(start_if_idle, preempt_current, active_cancel_message);

  robot_tasks::MissionQueueAdmissionRequest request;
  request.mission_active = RunnerBusy();
  request.queue_size = mission_queue_.size();
  request.message = response_message;
  request.set_state_when_idle = set_state_when_idle;
  return robot_tasks::PlanMissionQueueAdmission(request);
}

robot_tasks::MissionQueueAdmissionDecision
MissionRunnerNode::AdmitQueuedMission(const QueuedMission &mission, const bool start_if_idle,
                   const bool preempt_current, const std::string &active_cancel_message,
                   const std::string &response_message, const bool set_state_when_idle)
{
  return AdmitQueuedMissions(std::vector<QueuedMission>{mission}, start_if_idle, preempt_current,
                             active_cancel_message, response_message, set_state_when_idle);
}

void MissionRunnerNode::ApplyMissionQueueAdmissionState(const robot_tasks::MissionQueueAdmissionDecision &decision)
{
  if (decision.set_state)
  {
    SetState(decision.state, decision.state_message, decision.state_recoverable);
  }
}

void MissionRunnerNode::StartNextQueuedMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  robot_tasks::MissionQueueBehaviorTreeInput input;
  input.queue = mission_queue_;
  input.paused_order_ids = paused_workflow_orders_;
  const auto queue_dispatch = robot_tasks::TickMissionQueueBehaviorTree(input);
  const auto &dispatch = queue_dispatch.dispatch;

  if (dispatch.queue_empty)
  {
    queue_running_ = false;
    if (response != nullptr)
    {
      response->success = false;
      response->message = "mission queue is empty";
    }
    return;
  }
  if (dispatch.all_paused)
  {
    queue_start_requested_ = false;
    if (response != nullptr)
    {
      response->success = false;
      response->message = "all queued workflow missions are paused";
    }
    SetState("WORKFLOW_PAUSED", "all queued workflow missions are paused", true);
    return;
  }
  if (!queue_dispatch.success || !dispatch.mission.has_value())
  {
    if (response != nullptr)
    {
      response->success = false;
      response->message =
          dispatch.message.empty() ? "failed to dispatch queued mission" : dispatch.message;
    }
    return;
  }

  const auto transport = station_transport_executions_.find(dispatch.mission->profile.mission_id);
  if (transport != station_transport_executions_.end() &&
      !robot_tasks::IsStationTransportTerminal(transport->second.state.phase))
  {
    if (payload_loaded_)
    {
      queue_running_ = true;
      queue_start_requested_ = false;
      if (response != nullptr)
      {
        response->success = false;
        response->message = "station transport pickup requires an empty robot payload";
      }
      SetState("QUEUED", "station transport waiting for the robot payload to be emptied", true);
      return;
    }

    // 真正开始执行时才占用路径锁；锁被占用时任务保持排队，稍后重试。
    std::string route_lock_message;
    if (!ReserveRouteLocksForMission(transport->first, transport->second.route_lock_ids,
                                     &route_lock_message))
    {
      RequeueMissionAfterDispatchFailure(dispatch, "route resource locked: " + route_lock_message,
                                         response);
      return;
    }

    const auto previous_mission_file = mission_file_;
    mission_queue_ = dispatch.remaining_queue;
    profile_ = transport->second.pickup_profile;
    mission_file_ = dispatch.mission->mission_file;
    active_station_transport_id_ = transport->first;
    std::string dispatch_message;
    const bool sent = DispatchStationTransportLeg(
        transport->first, robot_tasks::StationTransportLeg::kPickup, &dispatch_message);
    if (!sent)
    {
      active_station_transport_id_.clear();
      mission_file_ = previous_mission_file;
      RequeueMissionAfterDispatchFailure(dispatch, dispatch_message, response);
      return;
    }
    if (response != nullptr)
    {
      response->success = sent;
      response->message = dispatch_message;
    }
    return;
  }

  mission_queue_ = dispatch.remaining_queue;
  profile_ = dispatch.mission->profile;
  mission_file_ = dispatch.mission->mission_file;
  if (!DispatchMission(response, "queued mission profile sent"))
  {
    RequeueMissionAfterDispatchFailure(dispatch, last_message_, response);
  }
}

// 派发失败（导航 action server 未就绪、路径锁被占等）时把任务放回队列，
// 并恢复队列启动请求，避免任务静默丢失 + 后续任务永不启动。
void MissionRunnerNode::RequeueMissionAfterDispatchFailure(
    const robot_tasks::MissionQueueDispatchResult &dispatch, const std::string &reason,
    const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  if (dispatch.mission.has_value())
  {
    mission_queue_.push_back(*dispatch.mission);
    SortMissionQueue();
  }
  queue_start_requested_ = true;
  queue_running_ = true;
  RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                       "mission dispatch deferred, will retry: %s", reason.c_str());
  SetState("QUEUED", "dispatch deferred: " + reason, true);
  if (response != nullptr)
  {
    response->success = false;
    response->message = "dispatch deferred: " + reason;
  }
}

std::optional<robot_tasks::MissionProfile> MissionRunnerNode::LoadDockProfile(std::string *message) const
{
  const auto profile = robot_tasks::LoadMissionProfile(dock_mission_file_);
  if (!profile.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load dock mission profile: " + dock_mission_file_;
    }
    return std::nullopt;
  }
  if (message != nullptr)
  {
    *message = "loaded dock mission " + profile->mission_id;
  }
  return profile;
}

bool MissionRunnerNode::DockAlreadyRequestedOrRunning(const std::string &dock_mission_id) const
{
  if (RunnerBusy() && ActiveMissionId() == dock_mission_id)
  {
    return true;
  }
  return std::any_of(mission_queue_.begin(), mission_queue_.end(),
                     [&](const QueuedMission &mission)
                     {
                       return mission.profile.mission_id == dock_mission_id;
                     });
}

void MissionRunnerNode::QueueDockMission(const robot_tasks::MissionProfile &dock_profile, const std::string &reason)
{
  mission_queue_.push_back(
      QueuedMission{dock_profile, dock_mission_file_, dock_priority_, next_queue_sequence_++});
  SortMissionQueue();
  queue_running_ = true;
  queue_start_requested_ = true;
  SetState("QUEUED", reason + ": return to dock queued", true);
}

void MissionRunnerNode::RequestDockReturn(const std::string &reason,
                       const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  std::string message;
  const auto dock_profile = LoadDockProfile(&message);
  robot_tasks::DockReturnRequest request;
  request.dock_profile_available = dock_profile.has_value();
  request.load_error_message = message;
  request.dock_already_requested_or_running =
      dock_profile.has_value() && DockAlreadyRequestedOrRunning(dock_profile->mission_id);
  request.mission_active = RunnerBusy();
  const auto decision = robot_tasks::PlanDockReturn(request);

  if (decision.set_error_state)
  {
    SetState("ERROR", decision.error_message, false);
    if (response != nullptr)
    {
      response->success = decision.response_success;
      response->message = decision.response_message;
    }
    return;
  }
  if (decision.branch == "already_requested")
  {
    if (response != nullptr)
    {
      response->success = decision.response_success;
      response->message = decision.response_message;
    }
    return;
  }

  if (decision.queue_dock_mission)
  {
    QueueDockMission(*dock_profile, reason);
    if (decision.cancel_active_mission)
    {
      RequestActiveMissionCancel(reason + ": canceling active mission before docking");
    }
    if (response != nullptr)
    {
      response->success = decision.response_success;
      response->message = decision.response_message;
    }
    return;
  }

  if (decision.dispatch_dock_mission)
  {
    profile_ = *dock_profile;
    mission_file_ = dock_mission_file_;
    queue_running_ = false;
    queue_start_requested_ = false;
    DispatchMission(response, "return to dock mission sent");
  }
}

void MissionRunnerNode::HandleChassisState(const robot_interfaces_core::msg::ChassisState &state)
{
  current_battery_voltage_ = state.battery_voltage;
  robot_tasks::LowBatteryDockRequest request;
  request.enabled = return_to_dock_on_low_battery_;
  request.battery_voltage = state.battery_voltage;
  request.threshold_voltage = dock_low_battery_voltage_;
  request.request_already_sent = low_battery_dock_request_sent_;
  const auto decision = robot_tasks::PlanLowBatteryDock(request);
  low_battery_dock_request_sent_ = decision.low_battery_request_sent;
  if (decision.request_dock_return)
  {
    RequestDockReturn(decision.reason, nullptr);
  }
}

bool MissionRunnerNode::MatchesActiveStationTransportContext(const StationTransportDispatchContext &context) const
{
  if (context.mission_id.empty() || context.mission_id != active_station_transport_id_)
  {
    return false;
  }
  const auto it = station_transport_executions_.find(context.mission_id);
  return it != station_transport_executions_.end() &&
         it->second.state.active_leg == context.leg &&
         it->second.state.dispatch_token == context.dispatch_token;
}

void MissionRunnerNode::ApplyStationTransportPostActions(const bool mission_succeeded)
{
  robot_tasks::MissionResultWorkflowDecision result;
  result.mission_succeeded = mission_succeeded;
  ApplyMissionResultPostActions(result, false, LoadDockProfile(nullptr));
}

void MissionRunnerNode::FinishStationTransportTerminal(const std::string &mission_id, const std::string &state,
                                    const std::string &message, const bool mission_succeeded)
{
  active_station_transport_id_.clear();
  cancellation_requested_ = false;
  paused_ = false;
  current_goal_handle_.reset();
  mission_active_ = false;
  SetState(state, message, true);
  station_transport_executions_.erase(mission_id);
  ApplyStationTransportPostActions(mission_succeeded);
}

void MissionRunnerNode::CompleteStationTransportSuccess(const std::string &mission_id, const std::string &message)
{
  ReleaseAllResourcesForMission(mission_id);
  FinishStationTransportTerminal(mission_id, "FINISHED", message, true);
}

void MissionRunnerNode::HandleStationTransportNavigationResult(const StationTransportDispatchContext &context,
                                            const bool succeeded, const bool canceled,
                                            const std::string &result_message)
{
  if (!MatchesActiveStationTransportContext(context))
  {
    RCLCPP_WARN(get_logger(), "ignoring stale station transport result for %s leg %s token %llu",
                context.mission_id.c_str(), robot_tasks::StationTransportLegName(context.leg),
                static_cast<unsigned long long>(context.dispatch_token));
    return;
  }

  auto it = station_transport_executions_.find(context.mission_id);
  const auto transition = robot_tasks::PlanStationTransportNavigationResult(
      it->second.state, context.leg, context.dispatch_token, succeeded, canceled);
  if (!transition.accepted)
  {
    RCLCPP_WARN(get_logger(), "station transport result rejected: %s",
                transition.message.c_str());
    return;
  }

  it->second.state = transition.next_state;
  mission_active_ = false;
  paused_ = false;
  current_goal_handle_.reset();
  cancellation_requested_ = false;

  const std::string message = result_message.empty() ? transition.message : result_message;
  if (transition.release_resources)
  {
    ReleaseAllResourcesForMission(context.mission_id);
  }

  switch (transition.next_state.phase)
  {
  case robot_tasks::StationTransportPhase::kWaitLoad:
    SetState("WAIT_LOAD",
             "arrived at pickup station " + transition.next_state.pickup_station_id +
                 "; waiting for load confirmation",
             true);
    return;
  case robot_tasks::StationTransportPhase::kWaitUnload:
    SetState("WAIT_UNLOAD",
             "arrived at dropoff station " + transition.next_state.dropoff_station_id +
                 "; waiting for unload confirmation",
             true);
    return;
  case robot_tasks::StationTransportPhase::kNeedsOperator:
    SetState("NEEDS_OPERATOR", message, false);
    return;
  case robot_tasks::StationTransportPhase::kFailed:
    FinishStationTransportTerminal(context.mission_id, "FAILED", message, false);
    return;
  case robot_tasks::StationTransportPhase::kCanceled:
    FinishStationTransportTerminal(context.mission_id, "CANCELED", message, false);
    return;
  default:
    SetState("ERROR", "unexpected station transport navigation result", false);
    return;
  }
}

void MissionRunnerNode::SendStationTransportGoal(const NavigateSequence::Goal &goal,
                              const StationTransportDispatchContext &context)
{
  auto options = rclcpp_action::Client<NavigateSequence>::SendGoalOptions();
  options.goal_response_callback =
      [this, context](GoalHandleNavigateSequence::SharedPtr goal_handle)
  {
    if (!MatchesActiveStationTransportContext(context))
    {
      if (goal_handle)
      {
        action_client_->async_cancel_goal(goal_handle);
      }
      return;
    }
    if (!goal_handle)
    {
      HandleStationTransportNavigationResult(context, false, cancellation_requested_,
                                             "navigate sequence rejected station transport leg");
      return;
    }
    current_goal_handle_ = goal_handle;
    if (cancellation_requested_)
    {
      action_client_->async_cancel_goal(goal_handle);
      return;
    }
    const auto *transport = FindActiveStationTransport();
    SetState(transport == nullptr
                 ? "ERROR"
                 : robot_tasks::StationTransportPhaseName(transport->state.phase),
             std::string("station transport ") +
                 robot_tasks::StationTransportLegName(context.leg) + " navigation accepted",
             true);
  };
  options.result_callback =
      [this, context](const GoalHandleNavigateSequence::WrappedResult &result)
  {
    if (!MatchesActiveStationTransportContext(context))
    {
      return;
    }
    const bool succeeded = result.code == rclcpp_action::ResultCode::SUCCEEDED && result.result &&
                           result.result->success;
    const bool canceled =
        result.code == rclcpp_action::ResultCode::CANCELED || cancellation_requested_;
    HandleStationTransportNavigationResult(context, succeeded, canceled,
                                           result.result ? result.result->message : "");
  };
  options.feedback_callback =
      [this, context](GoalHandleNavigateSequence::SharedPtr,
                      const std::shared_ptr<const NavigateSequence::Feedback> feedback)
  {
    if (!MatchesActiveStationTransportContext(context))
    {
      return;
    }
    current_goal_index_ = feedback->current_goal_index;
    if (feedback->state == "paused")
    {
      paused_ = true;
      SetState("PAUSED", feedback->message, true);
      return;
    }
    const auto *transport = FindActiveStationTransport();
    if (transport != nullptr && !paused_)
    {
      SetState(robot_tasks::StationTransportPhaseName(transport->state.phase),
               feedback->state + ": " + feedback->message, true);
    }
  };

  mission_active_ = true;
  autostart_sent_ = true;
  action_client_->async_send_goal(goal, options);
}

bool MissionRunnerNode::DispatchStationTransportLeg(const std::string &mission_id,
                                 const robot_tasks::StationTransportLeg leg, std::string *message)
{
  const auto it = station_transport_executions_.find(mission_id);
  if (it == station_transport_executions_.end())
  {
    if (message != nullptr)
    {
      *message = "station transport execution not found: " + mission_id;
    }
    return false;
  }

  const std::uint64_t dispatch_token = it->second.state.dispatch_token + 1U;
  const auto transition =
      robot_tasks::PlanStationTransportDispatch(it->second.state, leg, dispatch_token);
  if (!transition.accepted)
  {
    if (message != nullptr)
    {
      *message = transition.message;
    }
    return false;
  }

  it->second.state = transition.next_state;
  active_station_transport_id_ = mission_id;
  profile_ = leg == robot_tasks::StationTransportLeg::kPickup ? it->second.pickup_profile
                                                              : it->second.dropoff_profile;
  paused_ = false;
  cancellation_requested_ = false;
  current_goal_handle_.reset();

  const StationTransportDispatchContext context{mission_id, leg, dispatch_token};
  SetState(robot_tasks::StationTransportPhaseName(it->second.state.phase), transition.message,
           true);

  if (!action_client_->action_server_is_ready())
  {
    HandleStationTransportNavigationResult(context, false, false,
                                           "navigate sequence action server unavailable");
    if (message != nullptr)
    {
      *message = "navigate sequence action server unavailable";
    }
    return false;
  }

  NavigateSequence::Goal goal;
  goal.loop = false;
  for (const auto &waypoint : profile_->waypoints)
  {
    goal.goals.push_back(PoseStampedFromWaypoint(waypoint, profile_->frame_id, now()));
  }
  SendStationTransportGoal(goal, context);
  if (message != nullptr)
  {
    *message = transition.message;
  }
  return true;
}

bool MissionRunnerNode::DispatchMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response,
                     const std::string &accepted_message)
{
  paused_ = false;
  cancellation_requested_ = false;
  current_goal_handle_.reset();
  if (!profile_.has_value())
  {
    LoadProfile(nullptr);
  }
  if (!profile_.has_value())
  {
    if (response != nullptr)
    {
      response->success = false;
      response->message = last_message_;
    }
    return false;
  }
  if (active_recovery_mission_id_ != profile_->mission_id)
  {
    active_recovery_mission_id_ = profile_->mission_id;
    current_failure_retry_count_ = 0;
  }
  if (!action_client_->action_server_is_ready())
  {
    SetState("ERROR", "navigate sequence action server unavailable", true);
    if (response != nullptr)
    {
      response->success = false;
      response->message = last_message_;
    }
    return false;
  }

  NavigateSequence::Goal goal;
  goal.loop = profile_->loop;
  for (const auto &waypoint : profile_->waypoints)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = profile_->frame_id;
    pose.pose.position.x = waypoint.x;
    pose.pose.position.y = waypoint.y;
    pose.pose.orientation = QuaternionFromYaw(waypoint.yaw);
    goal.goals.push_back(pose);
  }
  SendMissionGoal(goal, response, accepted_message);
  return true;
}
