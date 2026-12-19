/**
 * @file mission_runner_catalog_services.cpp
 * @brief 任务运行器目录与业务服务。
 * @details 负责站点、车队、业务场景、设施资源和码头目录类接口。
 */

#include "mission_runner_node.hpp"

std::optional<robot_tasks::FleetCatalog> MissionRunnerNode::LoadFleet(std::string *message) const
{
  auto catalog = robot_tasks::LoadFleetCatalog(fleet_file_);
  if (!catalog.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load fleet catalog: " + fleet_file_;
    }
    return std::nullopt;
  }
  ApplyRuntimeFleetState(*catalog);
  return catalog;
}

void MissionRunnerNode::ApplyRuntimeFleetState(robot_tasks::FleetCatalog &catalog) const
{
  robot_tasks::ApplyRuntimeFleetState(catalog, runtime_fleet_state_);
}

std::string MissionRunnerNode::JoinIds(const std::vector<std::string> &ids) const
{
  std::string result;
  for (const auto &id : ids)
  {
    if (!result.empty())
    {
      result += ",";
    }
    result += id;
  }
  return result;
}

std::optional<robot_tasks::FleetRobotTaskScore>
MissionRunnerNode::SelectFleetStationTaskCandidate(const std::string &required_capability,
                                const std::string &pickup_station,
                                const std::string &dropoff_station,
                                std::string *selected_robot_id, std::string *message) const
{
  const auto catalog = LoadFleet(message);
  if (!catalog.has_value())
  {
    return std::nullopt;
  }
  const auto stations = robot_tasks::LoadStationCatalog(station_file_);
  if (!stations.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load station catalog: " + station_file_;
    }
    return std::nullopt;
  }
  robot_tasks::FleetRobotTaskScore selected_score;
  const auto *selected = robot_tasks::SelectFleetRobotForStationTask(
      *catalog, *stations, required_capability, pickup_station, dropoff_station, {},
      &selected_score);
  if (selected == nullptr)
  {
    if (message != nullptr)
    {
      *message = "no available fleet robot with capability: " + required_capability;
    }
    return std::nullopt;
  }
  if (selected_robot_id != nullptr)
  {
    *selected_robot_id = selected->id;
  }
  if (selected_score.robot_id.empty())
  {
    selected_score.robot_id = selected->id;
    selected_score.battery_voltage = selected->battery_voltage;
  }
  return selected_score;
}

std::optional<robot_tasks::BusinessOrderCatalog> MissionRunnerNode::LoadBusinessOrders(std::string *message) const
{
  const auto catalog = robot_tasks::LoadBusinessOrderCatalog(business_order_file_);
  if (!catalog.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load business order catalog: " + business_order_file_;
    }
    return std::nullopt;
  }
  return catalog;
}

std::optional<robot_tasks::ScenarioCatalog> MissionRunnerNode::LoadScenarios(std::string *message) const
{
  const auto catalog = robot_tasks::LoadScenarioCatalog(scenario_file_);
  if (!catalog.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load scenario catalog: " + scenario_file_;
    }
    return std::nullopt;
  }
  return catalog;
}

std::optional<robot_tasks::FacilityCatalog> MissionRunnerNode::LoadFacilities(std::string *message) const
{
  const auto catalog = robot_tasks::LoadFacilityCatalog(facility_file_);
  if (!catalog.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load facility catalog: " + facility_file_;
    }
    return std::nullopt;
  }
  return catalog;
}

bool MissionRunnerNode::ResourceAvailable(const robot_tasks::FacilityResource &resource) const
{
  return robot_tasks::FacilityResourceAvailable(resource, facility_reservations_);
}

std::string MissionRunnerNode::ResourceStatus(const robot_tasks::FacilityResource &resource) const
{
  return robot_tasks::FacilityResourceStatus(resource, facility_reservations_);
}

void MissionRunnerNode::ReleaseResourcesForHolder(const std::string &holder_id)
{
  robot_tasks::ReleaseResourcesForHolder(facility_reservations_, holder_id);
}

const robot_tasks::FacilityResource *
MissionRunnerNode::FindFacilityByType(const robot_tasks::FacilityCatalog &catalog, const std::string &resource_id,
                   const std::string &resource_type, std::string *message) const
{
  const auto *resource = robot_tasks::FindFacilityResource(catalog, resource_id);
  if (resource == nullptr)
  {
    if (message != nullptr)
    {
      *message = "unknown " + resource_type + " resource: " + resource_id;
    }
    return nullptr;
  }
  if (resource->type != resource_type)
  {
    if (message != nullptr)
    {
      *message = resource_id + " is not a " + resource_type;
    }
    return nullptr;
  }
  return resource;
}

std::optional<robot_tasks::DockCatalog> MissionRunnerNode::LoadDocks(std::string *message) const
{
  const auto catalog = robot_tasks::LoadDockCatalog(dock_file_);
  if (!catalog.has_value())
  {
    if (message != nullptr)
    {
      *message = "failed to load dock catalog: " + dock_file_;
    }
    return std::nullopt;
  }
  return catalog;
}

const robot_tasks::Dock *MissionRunnerNode::ResolveDock(const robot_tasks::DockCatalog &catalog,
                                     const std::string &requested_dock_id,
                                     std::string *message) const
{
  if (!requested_dock_id.empty())
  {
    const auto *dock = robot_tasks::FindDock(catalog, requested_dock_id);
    if (dock == nullptr && message != nullptr)
    {
      *message = "unknown dock: " + requested_dock_id;
    }
    return dock;
  }
  const auto *dock = robot_tasks::FindFirstEnabledDock(catalog);
  if (dock == nullptr && message != nullptr)
  {
    *message = "no enabled dock";
  }
  return dock;
}
