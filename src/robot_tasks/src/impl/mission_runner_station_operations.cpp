/**
 * @file mission_runner_station_operations.cpp
 * @brief 任务运行器站点作业服务。
 * @details 负责 docking、载荷、定位、安全、站控确认与履约流程。
 */

#include "mission_runner_node.hpp"
#include "mission_runner_estimation_charging_impl.hpp"

bool MissionRunnerNode::ValidateDockReferences(const robot_tasks::Dock &dock,
                            const robot_tasks::FacilityCatalog &facilities,
                            const robot_tasks::StationCatalog &stations,
                            std::string *message) const
{
  const auto *charger = robot_tasks::FindFacilityResource(facilities, dock.charger_resource_id);
  if (charger == nullptr || charger->type != "charger")
  {
    if (message != nullptr)
    {
      *message = "dock charger resource not found or not charger: " + dock.charger_resource_id;
    }
    return false;
  }
  if (robot_tasks::FindStation(stations, dock.approach_station_id) == nullptr)
  {
    if (message != nullptr)
    {
      *message = "dock approach station not found: " + dock.approach_station_id;
    }
    return false;
  }
  return true;
}

robot_tasks::PayloadWorkflowState MissionRunnerNode::CurrentPayloadWorkflowState() const
{
  robot_tasks::PayloadWorkflowState state;
  state.loaded = payload_loaded_;
  state.payload_id = payload_id_;
  state.state = payload_state_;
  state.last_action = payload_last_action_;
  state.message = payload_message_;
  state.weight_kg = payload_weight_kg_;
  state.capacity_kg = payload_capacity_kg_;
  state.top_module_type = top_module_type_;
  return state;
}

void MissionRunnerNode::ApplyPayloadWorkflowDecision(const robot_tasks::PayloadWorkflowDecision &decision)
{
  if (!decision.mutate_state)
  {
    return;
  }
  payload_loaded_ = decision.loaded;
  payload_id_ = decision.payload_id;
  payload_weight_kg_ = decision.weight_kg;
  payload_state_ = decision.state;
  payload_last_action_ = decision.last_action;
  payload_message_ = decision.message;
}

void MissionRunnerNode::RecordPayloadWorkflowEvent(const robot_tasks::PayloadWorkflowDecision &decision)
{
  if (decision.event_mission_id.empty())
  {
    return;
  }
  RecordMissionEventFor(decision.event_mission_id, decision.event_state,
                        decision.event_previous_state, decision.event_message,
                        decision.event_recoverable);
}

robot_tasks::MissionLocalizationState MissionRunnerNode::CurrentLocalizationState() const
{
  robot_tasks::MissionLocalizationState state;
  state.localized = localization_localized_;
  state.state = localization_state_;
  state.station_id = localization_station_id_;
  state.message = localization_message_;
  state.covariance_xy = localization_covariance_xy_;
  state.paused_mission = localization_paused_mission_;
  return state;
}

void MissionRunnerNode::ApplyLocalizationDecision(const robot_tasks::MissionLocalizationDecision &decision)
{
  localization_localized_ = decision.localization.localized;
  localization_state_ = decision.localization.state;
  localization_station_id_ = decision.localization.station_id;
  localization_message_ = decision.localization.message;
  localization_covariance_xy_ = decision.localization.covariance_xy;
  localization_paused_mission_ = decision.localization.paused_mission;

  if (decision.event.emit)
  {
    RecordMissionEventFor(decision.event.mission_id, decision.event.state,
                          decision.event.previous_state, decision.event.message,
                          decision.event.recoverable);
  }
  if (decision.side_effects.request_pause)
  {
    paused_ = true;
    SendControlRequest<std_srvs::srv::Trigger>(pause_client_, pause_service_name_);
  }
  if (decision.side_effects.request_resume)
  {
    paused_ = false;
    SendControlRequest<std_srvs::srv::Trigger>(resume_client_, resume_service_name_);
  }
  if (decision.side_effects.set_runner_state)
  {
    SetState(decision.side_effects.runner_state, decision.side_effects.runner_message,
             decision.side_effects.runner_recoverable);
  }
}

void MissionRunnerNode::HandleLocalizationPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose)
{
  const auto decision =
      robot_tasks::PlanLocalizationPoseUpdate(robot_tasks::MissionLocalizationPoseUpdateRequest{
          CurrentLocalizationState(), pose.pose.covariance[0], pose.pose.covariance[7],
          localization_covariance_threshold_, localization_pause_on_lost_, mission_active_,
          paused_});
  ApplyLocalizationDecision(decision);
  PublishLocalizationHealth();
}

robot_tasks::MissionSafetyState MissionRunnerNode::CurrentMissionSafetyState() const
{
  robot_tasks::MissionSafetyState state;
  state.obstacle_blocked = safety_obstacle_blocked_;
  state.blockage_paused_mission = safety_blockage_paused_mission_;
  state.runtime_speed_limit_mps = safety_runtime_speed_limit_mps_;
  state.zone_speed_limit_mps = safety_zone_speed_limit_mps_;
  state.stop_reason = safety_stop_reason_;
  state.blockage_id = safety_blockage_id_;
  state.mission_id = safety_mission_id_;
  state.message = safety_message_;
  return state;
}

double MissionRunnerNode::EffectiveSafetySpeedLimit() const
{
  return robot_tasks::EffectiveSafetySpeedLimit(CurrentMissionSafetyState());
}

std::string MissionRunnerNode::SafetyStateName() const
{
  return robot_tasks::MissionSafetyStateName(CurrentMissionSafetyState());
}

void MissionRunnerNode::ApplyMissionSafetyDecision(const robot_tasks::MissionSafetyDecision &decision)
{
  if (decision.mutate_state)
  {
    safety_obstacle_blocked_ = decision.safety.obstacle_blocked;
    safety_blockage_paused_mission_ = decision.safety.blockage_paused_mission;
    safety_runtime_speed_limit_mps_ = decision.safety.runtime_speed_limit_mps;
    safety_zone_speed_limit_mps_ = decision.safety.zone_speed_limit_mps;
    safety_stop_reason_ = decision.safety.stop_reason;
    safety_blockage_id_ = decision.safety.blockage_id;
    safety_mission_id_ = decision.safety.mission_id;
    safety_message_ = decision.safety.message;
  }
  if (decision.event.emit)
  {
    RecordMissionEventFor(decision.event.mission_id, decision.event.state,
                          decision.event.previous_state, decision.event.message,
                          decision.event.recoverable);
  }
  if (decision.side_effects.request_pause)
  {
    paused_ = true;
    SendControlRequest<std_srvs::srv::Trigger>(pause_client_, pause_service_name_);
  }
  if (decision.side_effects.request_resume)
  {
    paused_ = false;
    SendControlRequest<std_srvs::srv::Trigger>(resume_client_, resume_service_name_);
  }
  if (decision.side_effects.set_runner_state)
  {
    SetState(decision.side_effects.runner_state, decision.side_effects.runner_message,
             decision.side_effects.runner_recoverable);
  }
}

void MissionRunnerNode::ExpireStationConfirmations()
{
  const auto current_time = now().seconds();
  for (auto &[confirmation_id, confirmation] : station_confirmations_)
  {
    if (confirmation.state != "PENDING" || confirmation.timeout_sec <= 0)
    {
      continue;
    }
    if (current_time - confirmation.created_at_sec < confirmation.timeout_sec)
    {
      continue;
    }
    ApplyStationConfirmationTimeout(confirmation_id, confirmation);
  }
}

void MissionRunnerNode::ApplyStationConfirmationTimeout(const std::string &confirmation_id,
                                     StationConfirmation &confirmation)
{
  confirmation.confirmation_id = confirmation_id;
  const auto decision =
      robot_tasks::PlanStationConfirmationTimeout(confirmation, now().seconds());
  if (!decision.timed_out)
  {
    return;
  }
  if (decision.update_created_at)
  {
    confirmation.created_at_sec = decision.new_created_at_sec;
  }
  if (decision.update_state)
  {
    confirmation.state = decision.state;
  }
  RecordMissionEventFor(decision.event_mission_id, decision.event_state,
                        decision.event_previous_state, decision.event_message,
                        decision.event_recoverable);
  if (decision.request_dock_return)
  {
    RequestDockReturn("station confirmation timeout " + confirmation_id, nullptr);
  }
  if (decision.set_runner_state)
  {
    SetState(decision.runner_state, decision.runner_message, decision.runner_recoverable);
  }
}

void MissionRunnerNode::AddStationConfirmation(const std::string &confirmation_id, const std::string &station_id,
                            const std::string &action, const std::string &mission_id,
                            const std::string &operator_hint)
{
  robot_tasks::StationConfirmationRequest workflow_request;
  workflow_request.confirmation_id = confirmation_id;
  workflow_request.station_id = station_id;
  workflow_request.action = action;
  workflow_request.mission_id = mission_id;
  workflow_request.operator_hint = operator_hint;
  workflow_request.created_at_sec = now().seconds();
  workflow_request.station_known = true;
  const auto decision =
      robot_tasks::PlanStationConfirmationRequest(workflow_request, station_confirmations_);
  if (!decision.mutate_state)
  {
    return;
  }
  station_confirmations_[decision.confirmation_id] = decision.confirmation;
  RecordMissionEventFor(decision.event_mission_id, decision.event_state,
                        decision.event_previous_state, decision.event_message,
                        decision.event_recoverable);
}

bool MissionRunnerNode::ResolveFulfillmentConfirmation(const std::string &confirmation_id, const std::string &state,
                                    const std::string &operator_id, const std::string &note)
{
  const auto decision =
      ResolveStationConfirmationForRunner(confirmation_id, state, operator_id, note);
  return decision.success;
}

robot_tasks::StationConfirmationResolveDecision
MissionRunnerNode::ResolveStationConfirmationForRunner(const std::string &confirmation_id, const std::string &state,
                                    const std::string &operator_id, const std::string &note)
{
  robot_tasks::StationConfirmationResolveRequest request;
  request.confirmation_id = confirmation_id;
  request.state = state;
  request.operator_id = operator_id;
  request.note = note;
  const auto decision =
      robot_tasks::PlanStationConfirmationResolve(request, station_confirmations_);
  if (decision.mutate_state)
  {
    station_confirmations_[decision.confirmation_id].state = decision.state;
    RecordMissionEventFor(decision.event_mission_id, decision.event_state,
                          decision.event_previous_state, decision.event_message,
                          decision.event_recoverable);
  }
  return decision;
}

std::optional<std::vector<std::string>>
MissionRunnerNode::QueueFulfillmentStationSequence(const std::string &fulfillment_id,
                                const std::vector<std::string> &station_ids, const int priority,
                                const bool start_if_idle, std::string *message, int *queue_size)
{
  if (station_ids.size() < 2U)
  {
    *message = "fulfillment station sequence requires at least two stations";
    *queue_size = static_cast<int>(mission_queue_.size());
    return std::nullopt;
  }
  auto sequence_request =
      std::make_shared<robot_interfaces_mission::srv::SubmitStationSequenceTask::Request>();
  sequence_request->order_id = fulfillment_id;
  sequence_request->station_ids = station_ids;
  sequence_request->priority = priority;
  sequence_request->start_if_idle = start_if_idle;
  sequence_request->preempt_current = false;
  auto sequence_response =
      std::make_shared<robot_interfaces_mission::srv::SubmitStationSequenceTask::Response>();
  SubmitStationSequenceTask(sequence_request, sequence_response);
  *message = sequence_response->message;
  *queue_size = sequence_response->queue_size;
  if (!sequence_response->success)
  {
    return std::nullopt;
  }
  return sequence_response->mission_ids;
}

bool MissionRunnerNode::FulfillmentExists(const std::string &fulfillment_id) const
{
  return fulfillment_orders_.find(fulfillment_id) != fulfillment_orders_.end();
}

robot_tasks::FulfillmentSubmitDecision
MissionRunnerNode::PlanFulfillmentSubmitForRunner(const std::string &fulfillment_id, const std::string &order_type,
                               const std::size_t station_count,
                               const bool require_two_stations) const
{
  robot_tasks::FulfillmentSubmitRequest request;
  request.fulfillment_id = fulfillment_id;
  request.order_type = order_type;
  request.station_count = station_count;
  request.duplicate = FulfillmentExists(fulfillment_id);
  request.require_two_stations = require_two_stations;
  return robot_tasks::PlanFulfillmentSubmit(request);
}

MissionRunnerNode::FulfillmentOrder *MissionRunnerNode::FindFulfillment(const std::string &fulfillment_id, std::string *message)
{
  const auto it = fulfillment_orders_.find(fulfillment_id);
  if (it == fulfillment_orders_.end())
  {
    *message = "unknown fulfillment order: " + fulfillment_id;
    return nullptr;
  }
  return &it->second;
}
