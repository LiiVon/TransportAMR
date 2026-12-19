/**
 * @file mission_runner_dispatch_impl.hpp
 * @brief 任务运行器调度模板实现。
 * @details 提供调度与站点运输相关模板成员定义。
 */

#pragma once

#include "mission_runner_node.hpp"

template <typename ResponseT>
std::optional<robot_tasks::StationCatalog>
MissionRunnerNode::LoadStations(const std::shared_ptr<ResponseT> &response)
{
  const auto catalog = robot_tasks::LoadStationCatalog(station_file_);
  if (!catalog.has_value())
  {
    if (response != nullptr)
    {
      response->success = false;
      response->message = "failed to load station catalog: " + station_file_;
    }
    return std::nullopt;
  }
  return catalog;
}

template <typename RequestT, typename ResponseT>
std::optional<robot_tasks::MissionProfile>
MissionRunnerNode::CreateStationTransportOrderProfile(const RequestT &request,
                                   const std::shared_ptr<ResponseT> &response)
{
  const auto catalog = robot_tasks::LoadStationCatalog(station_file_);
  if (!catalog.has_value())
  {
    response->success = false;
    response->message = "failed to load station catalog: " + station_file_;
    return std::nullopt;
  }

  std::string message;
  const auto stations = robot_tasks::ResolveStationPair(*catalog, request.pickup_station,
                                                        request.dropoff_station, &message);
  if (!stations.has_value())
  {
    response->success = false;
    response->message = message;
    return std::nullopt;
  }

  const auto sanitized_order_id = SanitizeId(request.order_id);
  std::string mission_id;
  if (sanitized_order_id.empty())
  {
    mission_id = "station_order_" + std::to_string(next_station_order_sequence_++);
  }
  else
  {
    mission_id = "station_order_" + sanitized_order_id;
  }
  auto profile = robot_tasks::BuildTwoWaypointProfile(
      mission_id, stations->pickup.frame_id, stations->pickup.x, stations->pickup.y,
      stations->pickup.yaw, stations->dropoff.x, stations->dropoff.y, stations->dropoff.yaw);

  if (!robot_tasks::ValidateMissionProfile(profile, &message))
  {
    response->success = false;
    response->mission_id = profile.mission_id;
    response->message = "invalid station transport mission: " + message;
    return std::nullopt;
  }
  return profile;
}

template <typename RequestT, typename ResponseT>
std::optional<robot_tasks::MissionProfile>
MissionRunnerNode::CreateStationEstimateProfile(const RequestT &request, const std::shared_ptr<ResponseT> &response)
{
  const auto catalog = robot_tasks::LoadStationCatalog(station_file_);
  if (!catalog.has_value())
  {
    response->success = false;
    response->message = "failed to load station catalog: " + station_file_;
    return std::nullopt;
  }

  std::string message;
  const auto stations = robot_tasks::ResolveStationPair(*catalog, request.pickup_station,
                                                        request.dropoff_station, &message);
  if (!stations.has_value())
  {
    response->success = false;
    response->message = message;
    return std::nullopt;
  }

  return robot_tasks::BuildTwoWaypointProfile(
      "estimate_" + SanitizeId(request.pickup_station) + "_to_" +
          SanitizeId(request.dropoff_station),
      stations->pickup.frame_id, stations->pickup.x, stations->pickup.y, stations->pickup.yaw,
      stations->dropoff.x, stations->dropoff.y, stations->dropoff.yaw);
}

template <typename RequestT>
std::optional<std::vector<robot_tasks::StationSequenceLeg>>
MissionRunnerNode::BuildStationSequenceProfiles(const RequestT &request, const robot_tasks::StationCatalog &catalog,
                             std::string *message)
{
  const auto order_id = SanitizeId(request.order_id);
  const auto base_id =
      order_id.empty()
          ? "station_sequence_" + std::to_string(next_station_sequence_order_sequence_++)
          : "station_sequence_" + order_id;
  return robot_tasks::BuildStationSequenceProfiles(catalog, request.station_ids, base_id,
                                                   message);
}

template <typename RequestT>
std::optional<robot_tasks::MissionProfile>
MissionRunnerNode::BuildStationSequenceEstimateProfile(const RequestT &request,
                                    const robot_tasks::StationCatalog &catalog,
                                    std::string *message) const
{
  return robot_tasks::BuildStationSequenceEstimateProfile(catalog, request.station_ids, message);
}

template <typename RequestT, typename ResponseT>
std::optional<robot_tasks::MissionProfile>
MissionRunnerNode::CreateTransportOrderProfile(const RequestT &request, const std::shared_ptr<ResponseT> &response)
{
  if (!std::isfinite(request.pickup_x) || !std::isfinite(request.pickup_y) ||
      !std::isfinite(request.pickup_yaw) || !std::isfinite(request.dropoff_x) ||
      !std::isfinite(request.dropoff_y) || !std::isfinite(request.dropoff_yaw))
  {
    response->success = false;
    response->message = "transport order contains non-finite waypoint values";
    return std::nullopt;
  }

  robot_tasks::MissionProfile profile;
  const auto sanitized_order_id = SanitizeId(request.order_id);
  if (sanitized_order_id.empty())
  {
    profile.mission_id = "transport_order_" + std::to_string(next_transport_order_sequence_++);
  }
  else
  {
    profile.mission_id = "transport_order_" + sanitized_order_id;
  }
  profile = robot_tasks::BuildTwoWaypointProfile(
      profile.mission_id, request.frame_id.empty() ? "map" : request.frame_id, request.pickup_x,
      request.pickup_y, request.pickup_yaw, request.dropoff_x, request.dropoff_y,
      request.dropoff_yaw);

  std::string message;
  if (!robot_tasks::ValidateMissionProfile(profile, &message))
  {
    response->success = false;
    response->mission_id = profile.mission_id;
    response->message = "invalid transport order mission: " + message;
    return std::nullopt;
  }
  return profile;
}
