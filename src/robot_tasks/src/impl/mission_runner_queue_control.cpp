/**
 * @file mission_runner_queue_control.cpp
 * @brief 任务运行器订单与队列控制。
 * @details 负责订单提交、工作流控制、队列操作和任务生命周期入口。
 */

#include "mission_runner_node.hpp"

bool MissionRunnerNode::RunnerBusy() const
{
  if (mission_active_)
  {
    return true;
  }
  const auto it = station_transport_executions_.find(active_station_transport_id_);
  return it != station_transport_executions_.end() &&
         robot_tasks::IsStationTransportBusy(it->second.state.phase);
}

std::string MissionRunnerNode::ActiveMissionId() const
{
  if (!active_station_transport_id_.empty())
  {
    return active_station_transport_id_;
  }
  return profile_.has_value() ? profile_->mission_id : "";
}

bool MissionRunnerNode::HasPendingStationTransport() const
{
  return std::any_of(station_transport_executions_.begin(), station_transport_executions_.end(),
                     [](const auto &item)
                     {
                       return !robot_tasks::IsStationTransportTerminal(item.second.state.phase);
                     });
}

void MissionRunnerNode::RequestPendingStationTransportStartAfterPayloadCleared()
{
  if (!payload_loaded_ && queue_running_ && HasPendingStationTransport())
  {
    queue_start_requested_ = true;
  }
}

MissionRunnerNode::StationTransportExecutionRecord *MissionRunnerNode::FindActiveStationTransport()
{
  const auto it = station_transport_executions_.find(active_station_transport_id_);
  return it == station_transport_executions_.end() ? nullptr : &it->second;
}

const MissionRunnerNode::StationTransportExecutionRecord *MissionRunnerNode::FindActiveStationTransport() const
{
  const auto it = station_transport_executions_.find(active_station_transport_id_);
  return it == station_transport_executions_.end() ? nullptr : &it->second;
}

void MissionRunnerNode::LoadProfile(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  const auto profile = robot_tasks::LoadMissionProfile(mission_file_);
  if (!profile.has_value())
  {
    profile_.reset();
    SetState("ERROR", "failed to load mission profile: " + mission_file_, false);
    if (response != nullptr)
    {
      response->success = false;
      response->message = last_message_;
    }
    return;
  }
  profile_ = *profile;
  SetState("READY",
           "loaded mission " + profile_->mission_id + " with " +
               std::to_string(profile_->waypoints.size()) + " waypoint(s)",
           true);
  if (response != nullptr)
  {
    response->success = true;
    response->message = last_message_;
  }
}

void MissionRunnerNode::StartMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response)
{
  if (RunnerBusy())
  {
    if (response != nullptr)
    {
      response->success = false;
      response->message = "mission already active";
    }
    return;
  }
  if (!mission_queue_.empty())
  {
    queue_running_ = true;
    StartNextQueuedMission(response);
    return;
  }
  DispatchMission(response, "mission profile sent");
}

bool MissionRunnerNode::MissionBelongsToWorkflowOrder(const std::string &mission_id,
                                   const std::string &order_id) const
{
  return robot_tasks::MissionBelongsToWorkflowOrder(mission_id, order_id);
}

bool MissionRunnerNode::MissionBelongsToStationOrderBatch(const std::string &mission_id,
                                       const std::string &batch_id) const
{
  return robot_tasks::MissionBelongsToStationOrderBatch(mission_id, batch_id);
}
