/**
 * @file mission_runner_queue_control_impl.hpp
 * @brief 任务运行器订单与队列模板实现。
 * @details 提供订单、工作流与队列接口的模板成员定义。
 */

#pragma once

#include "mission_runner_node.hpp"
#include "mission_runner_estimation_charging_impl.hpp"

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::EnqueueMission(const std::shared_ptr<RequestT> &request,
                    const std::shared_ptr<ResponseT> &response)
{
  const auto profile = robot_tasks::LoadMissionProfile(request->mission_file);
  if (!profile.has_value())
  {
    response->success = false;
    response->message = "failed to load mission profile: " + request->mission_file;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }
  const auto duplicate_gate = robot_tasks::PlanMissionSubmitGate(
      robot_tasks::MissionSubmitGateRequest{profile->mission_id, "mission", "mission",
                                            MissionIdActiveOrQueued(profile->mission_id)});
  if (!duplicate_gate.accepted)
  {
    response->success = false;
    response->message = duplicate_gate.message;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }
  const auto preflight = ValidateMissionForQueue(*profile);
  const auto gate = robot_tasks::PlanMissionSubmitGate(robot_tasks::MissionSubmitGateRequest{
      profile->mission_id, "mission", "mission", false, preflight});
  if (!gate.accepted)
  {
    response->success = false;
    response->message = gate.message;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  const auto admission = AdmitQueuedMission(
      QueuedMission{*profile, request->mission_file, request->priority, next_queue_sequence_++},
      request->start_if_idle, false, "",
      "queued mission " + profile->mission_id + " priority " + std::to_string(request->priority));
  response->success = admission.success;
  response->queue_size = admission.queue_size;
  response->message = admission.message;
  ApplyMissionQueueAdmissionState(admission);
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::CancelQueuedMission(const std::shared_ptr<RequestT> &request,
                         const std::shared_ptr<ResponseT> &response)
{
  const auto mission_id = SanitizeId(request->mission_id);
  if (mission_id.empty())
  {
    response->success = false;
    response->message = "mission_id is empty";
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  robot_tasks::QueuedMissionCancelRequest cancel_request;
  cancel_request.queue = mission_queue_;
  cancel_request.mission_id = mission_id;
  cancel_request.cancel_active = request->cancel_active;
  cancel_request.mission_active = RunnerBusy();
  cancel_request.active_mission_id = ActiveMissionId();
  const auto decision = robot_tasks::PlanQueuedMissionCancel(cancel_request);
  mission_queue_ = decision.remaining_queue;
  for (const auto &released_mission_id : decision.release_mission_ids)
  {
    ReleaseAllResourcesForMission(released_mission_id);
    station_transport_executions_.erase(released_mission_id);
  }
  if (decision.active_cancel_requested)
  {
    RequestActiveMissionCancel("active mission cancellation requested by id");
  }

  response->success = decision.success;
  response->message = decision.message;
  response->queue_size = decision.queue_size;
  if (decision.set_state)
  {
    SetState(decision.state, decision.state_message, decision.state_recoverable);
  }
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::CancelWorkflow(const std::shared_ptr<RequestT> &request,
                    const std::shared_ptr<ResponseT> &response)
{
  const auto order_id = SanitizeId(request->order_id);
  if (order_id.empty())
  {
    response->success = false;
    response->message = "order_id is empty";
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  const auto decision = robot_tasks::PlanWorkflowCancel(robot_tasks::WorkflowCancelRequest{
      order_id, request->cancel_active, mission_queue_,
      robot_tasks::WorkflowActiveMission{RunnerBusy(), paused_, ActiveMissionId()}});
  mission_queue_ = decision.remaining_queue;
  response->canceled_mission_ids = decision.canceled_mission_ids;
  response->active_cancel_requested = decision.active_cancel_requested;
  for (const auto &mission_id : response->canceled_mission_ids)
  {
    if (decision.active_cancel_requested && mission_id == ActiveMissionId())
    {
      continue;
    }
    ReleaseAllResourcesForMission(mission_id);
    station_transport_executions_.erase(mission_id);
  }

  if (decision.active_cancel_requested)
  {
    RequestActiveMissionCancel("workflow cancellation requested for " + order_id);
  }

  response->queue_size = static_cast<int>(mission_queue_.size());
  response->success = decision.success;
  response->message = decision.message;
  if (response->success)
  {
    // 取消后必须清除暂停标记：否则同名单再提交时任务会被永久跳过
    // （FindNextRunnableMissionIndex 会把它当作仍处于暂停的工作流）。
    paused_workflow_orders_.erase(order_id);
  }
  if (response->success && !RunnerBusy())
  {
    SetState("QUEUED", response->message, true);
  }
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::PauseWorkflow(const std::shared_ptr<RequestT> &request,
                   const std::shared_ptr<ResponseT> &response)
{
  const auto order_id = SanitizeId(request->order_id);
  if (order_id.empty())
  {
    response->success = false;
    response->message = "order_id is empty";
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  const auto decision = robot_tasks::PlanWorkflowPause(robot_tasks::WorkflowPauseRequest{
      order_id, request->pause_active, mission_queue_, paused_workflow_orders_,
      robot_tasks::WorkflowActiveMission{RunnerBusy(), paused_, ActiveMissionId()}});
  paused_workflow_orders_ = decision.paused_order_ids;
  response->affected_mission_ids = decision.affected_mission_ids;
  response->active_pause_requested = decision.active_pause_requested;

  if (decision.active_pause_requested)
  {
    paused_ = decision.runner_paused;
    SendControlRequest<std_srvs::srv::Trigger>(pause_client_, pause_service_name_);
    SetState("PAUSED", "workflow pause requested for " + order_id, true);
  }

  if (decision.success)
  {
    if (decision.clear_queue_start_requested)
    {
      queue_start_requested_ = false;
    }
    response->success = true;
    response->message = decision.message;
  }
  else
  {
    response->success = false;
    response->message = decision.message;
  }
  response->queue_size = static_cast<int>(mission_queue_.size());
  if (response->success && !RunnerBusy())
  {
    SetState("WORKFLOW_PAUSED", response->message, true);
  }
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::ResumeWorkflow(const std::shared_ptr<RequestT> &request,
                    const std::shared_ptr<ResponseT> &response)
{
  const auto order_id = SanitizeId(request->order_id);
  if (order_id.empty())
  {
    response->success = false;
    response->message = "order_id is empty";
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  const auto decision = robot_tasks::PlanWorkflowResume(robot_tasks::WorkflowResumeRequest{
      order_id, request->resume_active, mission_queue_, paused_workflow_orders_,
      robot_tasks::WorkflowActiveMission{RunnerBusy(), paused_, ActiveMissionId()}});
  paused_workflow_orders_ = decision.paused_order_ids;
  response->affected_mission_ids = decision.affected_mission_ids;
  response->active_resume_requested = decision.active_resume_requested;

  if (decision.active_resume_requested)
  {
    paused_ = decision.runner_paused;
    SendControlRequest<std_srvs::srv::Trigger>(resume_client_, resume_service_name_);
    SetState("RUNNING", "workflow resume requested for " + order_id, true);
  }

  if (decision.success)
  {
    queue_running_ = queue_running_ || decision.queue_running;
    queue_start_requested_ = queue_start_requested_ || decision.queue_start_requested;
    response->success = true;
    response->message = decision.message;
  }
  else
  {
    response->success = false;
    response->message = decision.message;
  }
  response->queue_size = static_cast<int>(mission_queue_.size());
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::GetWorkflowStatus(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response) const
{
  const auto order_id = SanitizeId(request->order_id);
  response->order_id = order_id;
  if (order_id.empty())
  {
    response->success = false;
    response->message = "order_id is empty";
    response->state = "INVALID";
    return;
  }

  const auto snapshot =
      robot_tasks::BuildWorkflowStatusSnapshot(robot_tasks::WorkflowStatusRequest{
          order_id, mission_queue_,
          robot_tasks::WorkflowActiveMission{RunnerBusy(), paused_, ActiveMissionId()},
          paused_workflow_orders_, mission_events_, current_state_});
  response->queued_mission_ids = snapshot.queued_mission_ids;
  response->running_mission_id = snapshot.running_mission_id;
  response->finished_mission_ids = snapshot.finished_mission_ids;
  response->paused = snapshot.paused;
  response->total_steps = snapshot.total_steps;
  response->finished_steps = snapshot.finished_steps;
  response->queued_steps = snapshot.queued_steps;
  response->state = snapshot.state;
  response->success = snapshot.success;
  response->message = snapshot.message;
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::ReprioritizeQueuedMission(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response)
{
  const auto mission_id = SanitizeId(request->mission_id);
  if (mission_id.empty())
  {
    response->success = false;
    response->message = "mission_id is empty";
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }
  robot_tasks::QueuedMissionReprioritizeRequest reprioritize_request;
  reprioritize_request.queue = mission_queue_;
  reprioritize_request.mission_id = mission_id;
  reprioritize_request.priority = request->priority;
  reprioritize_request.mission_active = RunnerBusy();
  const auto decision = robot_tasks::PlanQueuedMissionReprioritize(reprioritize_request);
  mission_queue_ = decision.remaining_queue;
  response->success = decision.success;
  response->queue_size = decision.queue_size;
  response->message = decision.message;
  if (decision.set_state)
  {
    SetState(decision.state, decision.state_message, decision.state_recoverable);
  }
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::ReprioritizeBatch(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response)
{
  std::vector<std::string> mission_ids;
  mission_ids.reserve(request->mission_ids.size());
  for (const auto &mission_id : request->mission_ids)
  {
    mission_ids.push_back(SanitizeId(mission_id));
  }
  robot_tasks::QueuedMissionBatchReprioritizeRequest reprioritize_request;
  reprioritize_request.queue = mission_queue_;
  reprioritize_request.mission_ids = mission_ids;
  reprioritize_request.priorities = request->priorities;
  reprioritize_request.mission_active = RunnerBusy();
  const auto decision = robot_tasks::PlanQueuedMissionBatchReprioritize(reprioritize_request);
  mission_queue_ = decision.remaining_queue;
  response->updated_mission_ids = decision.updated_mission_ids;
  response->success = decision.success;
  response->queue_size = decision.queue_size;
  response->message = decision.message;
  if (decision.set_state)
  {
    SetState(decision.state, decision.state_message, decision.state_recoverable);
  }
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::PreemptMission(const std::shared_ptr<RequestT> &request,
                    const std::shared_ptr<ResponseT> &response)
{
  const auto profile = robot_tasks::LoadMissionProfile(request->mission_file);
  if (!profile.has_value())
  {
    response->success = false;
    response->message = "failed to load mission profile: " + request->mission_file;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }
  const auto duplicate_gate = robot_tasks::PlanMissionSubmitGate(
      robot_tasks::MissionSubmitGateRequest{profile->mission_id, "mission", "mission",
                                            MissionIdActiveOrQueued(profile->mission_id)});
  if (!duplicate_gate.accepted)
  {
    response->success = false;
    response->mission_id = duplicate_gate.mission_id;
    response->message = duplicate_gate.message;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }
  const auto preflight = ValidateMissionForQueue(*profile);
  const auto gate = robot_tasks::PlanMissionSubmitGate(robot_tasks::MissionSubmitGateRequest{
      profile->mission_id, "mission", "mission", false, preflight});
  if (!gate.accepted)
  {
    response->success = false;
    response->mission_id = gate.mission_id;
    response->message = gate.message;
    response->queue_size = static_cast<int>(mission_queue_.size());
    return;
  }

  const bool had_active_mission = RunnerBusy();
  const auto admission = AdmitQueuedMission(
      QueuedMission{*profile, request->mission_file, request->priority, next_queue_sequence_++},
      true, true, "preempting active mission for " + profile->mission_id,
      had_active_mission ? "preempt mission queued and active cancel requested"
                         : "preempt mission queued to start",
      false);
  response->success = admission.success;
  response->mission_id = profile->mission_id;
  response->message = admission.message;
  response->queue_size = admission.queue_size;
}

template <typename RequestT, typename ResponseT>
void MissionRunnerNode::EstimateMission(const std::shared_ptr<RequestT> &request,
                     const std::shared_ptr<ResponseT> &response)
{
  std::optional<robot_tasks::MissionProfile> profile;
  if (request->mission_file.empty())
  {
    if (!profile_.has_value())
    {
      LoadProfile(nullptr);
    }
    profile = profile_;
  }
  else
  {
    profile = robot_tasks::LoadMissionProfile(request->mission_file);
  }
  if (!profile.has_value())
  {
    response->success = false;
    response->message = "failed to load mission profile for estimate";
    return;
  }
  FillEstimateResponse(*profile, request->nominal_speed_mps, request->battery_voltage,
                       response.get());
}

template <typename ResponseT>
void MissionRunnerNode::RejectSubmitOrder(const std::shared_ptr<ResponseT> &response,
                       const std::string &message) const
{
  response->accepted = false;
  response->reject_reason = message;
  response->message = message;
  response->queue_size = static_cast<int>(mission_queue_.size());
}

template <typename ResponseT>
void MissionRunnerNode::FillSubmitOrderResponse(const std::shared_ptr<ResponseT> &response, const bool success,
                             const std::string &message, const std::string &mission_id,
                             const std::vector<std::string> &mission_ids,
                             const int queue_size) const
{
  response->accepted = success;
  response->reject_reason = success ? "" : message;
  response->message = message;
  response->mission_id =
      !mission_id.empty() ? mission_id : (mission_ids.empty() ? "" : mission_ids.front());
  response->mission_ids = mission_ids;
  if (response->mission_ids.empty() && !response->mission_id.empty())
  {
    response->mission_ids.push_back(response->mission_id);
  }
  response->queue_size = queue_size;
}
