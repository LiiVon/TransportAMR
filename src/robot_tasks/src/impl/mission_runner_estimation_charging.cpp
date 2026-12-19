/**
 * @file mission_runner_estimation_charging.cpp
 * @brief 任务运行器估算与充电服务。
 * @details 负责任务成本估算、预检参数与充电请求。
 */

#include "mission_runner_node.hpp"

std::vector<std::string> MissionRunnerNode::ReservedResourceIds() const
{
  return robot_tasks::ReservedResourceIds(facility_reservations_);
}

const robot_tasks::FacilityResource *
MissionRunnerNode::SelectChargingResource(const robot_tasks::FacilityCatalog &catalog,
                       const std::string &requested_charger_id, std::string *message) const
{
  if (!requested_charger_id.empty())
  {
    const auto *resource = robot_tasks::FindFacilityResource(catalog, requested_charger_id);
    if (resource == nullptr)
    {
      if (message != nullptr)
      {
        *message = "unknown charger resource: " + requested_charger_id;
      }
      return nullptr;
    }
    if (resource->type != "charger")
    {
      if (message != nullptr)
      {
        *message = "facility resource is not a charger: " + requested_charger_id;
      }
      return nullptr;
    }
    if (!ResourceAvailable(*resource))
    {
      if (message != nullptr)
      {
        *message = "charger unavailable: " + requested_charger_id;
      }
      return nullptr;
    }
    return resource;
  }
  const auto *resource =
      robot_tasks::FindFirstAvailableResource(catalog, "charger", ReservedResourceIds());
  if (resource == nullptr && message != nullptr)
  {
    *message = "no available charger resource";
  }
  return resource;
}

std::optional<double>
MissionRunnerNode::PreferredPathDistanceOverride(const robot_tasks::MissionProfile &profile,
                              const std::optional<double> fallback_distance_m) const
{
  const auto nav2_distance_m = TryComputeNav2PathDistance(profile);
  if (nav2_distance_m.has_value())
  {
    return nav2_distance_m;
  }
  return fallback_distance_m;
}

std::optional<double> MissionRunnerNode::TryComputeNav2PathDistance(const robot_tasks::MissionProfile &profile) const
{
  if (!estimate_use_nav2_path_ || profile.waypoints.size() < 2U || !nav2_path_estimator_)
  {
    return std::nullopt;
  }
  return nav2_path_estimator_->TryGetPathDistance(profile);
}

double MissionRunnerNode::RequestedOrDefaultSpeed(const double requested_speed_mps) const
{
  return requested_speed_mps > 0.0 ? requested_speed_mps : estimate_nominal_speed_mps_;
}

double MissionRunnerNode::RequestedOrDefaultBattery(const double requested_battery_voltage) const
{
  return requested_battery_voltage > 0.0 ? requested_battery_voltage
                                         : dock_low_battery_voltage_ + 2.0;
}

robot_tasks::MissionPreflightConfig MissionRunnerNode::MakePreflightConfig() const
{
  return MakePreflightConfig(0.0, 0.0);
}

robot_tasks::MissionPreflightConfig
MissionRunnerNode::MakePreflightConfig(const double requested_speed_mps,
                    const double requested_battery_voltage) const
{
  robot_tasks::MissionPreflightConfig config;
  config.enabled = preflight_enabled_;
  config.map_name = preflight_map_name_;
  config.default_speed_limit_mps = preflight_default_speed_limit_mps_;
  config.nominal_speed_mps = RequestedOrDefaultSpeed(requested_speed_mps);
  config.battery_voltage =
      requested_battery_voltage > 0.0
          ? requested_battery_voltage
          : (current_battery_voltage_ > 0.0 ? current_battery_voltage_
                                            : dock_low_battery_voltage_ + 2.0);
  config.battery_drop_per_meter = estimate_battery_drop_per_meter_;
  config.minimum_battery_voltage = estimate_min_battery_voltage_;
  config.require_station_route = preflight_require_station_route_;
  return config;
}

robot_tasks::MissionPreflightResult
MissionRunnerNode::ValidateMissionForQueue(const robot_tasks::MissionProfile &profile) const
{
  const robot_navigation::ZoneCatalog zone_catalog(preflight_zones_file_);
  return robot_tasks::ValidateMissionPreflight(
      profile, zone_catalog, MakePreflightConfig(),
      PreferredPathDistanceOverride(profile, std::nullopt));
}
