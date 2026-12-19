/**
 * @file mission_runner_node.hpp
 * @brief MissionRunnerNode 声明与共享状态。
 * @details 节点内部头：集中声明任务运行器状态，具体实现按业务域拆分到 src/impl。
 */

#pragma once

/**
 * @file mission_runner_node.cpp
 * @brief 任务运行器节点（节点入口层）。
 * @details 所属包：`robot_tasks`；所在层次：节点入口层。
 */

#include <chrono>
#include <cmath>
#include <algorithm>
#include <cctype>
#include <cstddef>
#include <filesystem>
#include <cstdint>
#include <exception>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_set>
#include <unordered_map>
#include <utility>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/compute_path_to_pose.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/executors/single_threaded_executor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_interfaces_navigation/action/navigate_sequence.hpp"
#include "robot_interfaces_core/msg/chassis_state.hpp"
#include "robot_interfaces_navigation/msg/localization_health.hpp"
#include "robot_interfaces_facility/msg/payload_state.hpp"
#include "robot_interfaces_core/msg/robot_state.hpp"
#include "robot_interfaces_navigation/msg/safety_state.hpp"
#include "robot_interfaces_business/srv/cancel_workflow.hpp"
#include "robot_interfaces_business/srv/confirm_dropoff.hpp"
#include "robot_interfaces_business/srv/confirm_pick.hpp"
#include "robot_interfaces_business/srv/get_operator_snapshot.hpp"
#include "robot_interfaces_business/srv/get_order_fulfillment_status.hpp"
#include "robot_interfaces_business/srv/get_workflow_status.hpp"
#include "robot_interfaces_business/srv/list_business_order_types.hpp"
#include "robot_interfaces_business/srv/list_scenario_tasks.hpp"
#include "robot_interfaces_business/srv/list_scenario_workflows.hpp"
#include "robot_interfaces_business/srv/pause_workflow.hpp"
#include "robot_interfaces_business/srv/report_short_pick.hpp"
#include "robot_interfaces_business/srv/resume_workflow.hpp"
#include "robot_interfaces_business/srv/submit_business_order.hpp"
#include "robot_interfaces_business/srv/submit_milk_run.hpp"
#include "robot_interfaces_business/srv/submit_order.hpp"
#include "robot_interfaces_business/srv/submit_picking_wave.hpp"
#include "robot_interfaces_business/srv/submit_replenishment_order.hpp"
#include "robot_interfaces_business/srv/submit_scenario_task.hpp"
#include "robot_interfaces_business/srv/submit_scenario_workflow.hpp"
#include "robot_interfaces_business/srv/submit_transport_order.hpp"
#include "robot_interfaces_business/srv/submit_vda5050_order.hpp"
#include "robot_interfaces_facility/srv/confirm_load.hpp"
#include "robot_interfaces_facility/srv/confirm_station_action.hpp"
#include "robot_interfaces_facility/srv/confirm_unload.hpp"
#include "robot_interfaces_facility/srv/execute_facility_action.hpp"
#include "robot_interfaces_facility/srv/execute_top_module_action.hpp"
#include "robot_interfaces_facility/srv/get_door_state.hpp"
#include "robot_interfaces_facility/srv/get_lift_state.hpp"
#include "robot_interfaces_facility/srv/get_pending_confirmations.hpp"
#include "robot_interfaces_facility/srv/list_facility_resources.hpp"
#include "robot_interfaces_facility/srv/reject_station_action.hpp"
#include "robot_interfaces_facility/srv/release_facility_resource.hpp"
#include "robot_interfaces_facility/srv/release_lift_session.hpp"
#include "robot_interfaces_facility/srv/request_lift_session.hpp"
#include "robot_interfaces_facility/srv/request_station_confirmation.hpp"
#include "robot_interfaces_facility/srv/reserve_facility_resource.hpp"
#include "robot_interfaces_facility/srv/set_payload_loaded.hpp"
#include "robot_interfaces_fleet/srv/list_fleet_robots.hpp"
#include "robot_interfaces_fleet/srv/preview_fleet_station_task.hpp"
#include "robot_interfaces_fleet/srv/submit_fleet_station_task.hpp"
#include "robot_interfaces_fleet/srv/update_fleet_robot_state.hpp"
#include "robot_interfaces_fleet/srv/update_remote_task_state.hpp"
#include "robot_interfaces_mission/srv/block_station_route.hpp"
#include "robot_interfaces_mission/srv/cancel_queued_mission.hpp"
#include "robot_interfaces_mission/srv/cancel_station_order_batch.hpp"
#include "robot_interfaces_mission/srv/clear_traffic_reservation.hpp"
#include "robot_interfaces_mission/srv/detect_traffic_deadlock.hpp"
#include "robot_interfaces_mission/srv/enqueue_mission.hpp"
#include "robot_interfaces_mission/srv/estimate_mission_cost.hpp"
#include "robot_interfaces_mission/srv/estimate_station_sequence.hpp"
#include "robot_interfaces_mission/srv/estimate_station_transport.hpp"
#include "robot_interfaces_mission/srv/get_dock_state.hpp"
#include "robot_interfaces_mission/srv/get_mission_recovery_state.hpp"
#include "robot_interfaces_mission/srv/list_docks.hpp"
#include "robot_interfaces_mission/srv/list_mission_events.hpp"
#include "robot_interfaces_mission/srv/list_station_routes.hpp"
#include "robot_interfaces_mission/srv/list_stations.hpp"
#include "robot_interfaces_mission/srv/list_traffic_reservations.hpp"
#include "robot_interfaces_mission/srv/preempt_mission.hpp"
#include "robot_interfaces_mission/srv/reprioritize_batch.hpp"
#include "robot_interfaces_mission/srv/reprioritize_queued_mission.hpp"
#include "robot_interfaces_mission/srv/request_charging.hpp"
#include "robot_interfaces_mission/srv/request_docking.hpp"
#include "robot_interfaces_mission/srv/request_opportunity_charging.hpp"
#include "robot_interfaces_mission/srv/request_undocking.hpp"
#include "robot_interfaces_mission/srv/submit_station_order_batch.hpp"
#include "robot_interfaces_mission/srv/submit_station_sequence_task.hpp"
#include "robot_interfaces_mission/srv/submit_station_transport_order.hpp"
#include "robot_interfaces_mission/srv/unblock_station_route.hpp"
#include "robot_interfaces_navigation/srv/clear_obstacle_blockage.hpp"
#include "robot_interfaces_navigation/srv/report_obstacle_blockage.hpp"
#include "robot_interfaces_navigation/srv/request_relocalization.hpp"
#include "robot_interfaces_navigation/srv/set_dynamic_speed_limit.hpp"
#include "robot_interfaces_navigation/srv/set_initial_pose_from_station.hpp"
#include "robot_navigation/model/zone_catalog.hpp"
#include "robot_tasks/model/business_order_catalog.hpp"
#include "robot_tasks/model/dock_catalog.hpp"
#include "robot_tasks/workflow/docking_workflow.hpp"
#include "robot_tasks/model/facility_catalog.hpp"
#include "robot_tasks/model/facility_reservation.hpp"
#include "robot_tasks/workflow/facility_workflow.hpp"
#include "robot_tasks/model/fleet_catalog.hpp"
#include "robot_tasks/model/fleet_runtime_state.hpp"
#include "robot_tasks/workflow/fulfillment_workflow.hpp"
#include "robot_tasks/workflow/mission_charging_workflow.hpp"
#include "robot_tasks/model/mission_event_log.hpp"
#include "robot_tasks/model/mission_estimator.hpp"
#include "robot_tasks/workflow/mission_localization_workflow.hpp"
#include "robot_tasks/policy/mission_preflight.hpp"
#include "robot_tasks/model/mission_profile.hpp"
#include "robot_tasks/model/mission_profile_builders.hpp"
#include "robot_tasks/behavior/mission_queue_behavior_tree.hpp"
#include "robot_tasks/model/mission_queue.hpp"
#include "robot_tasks/behavior/mission_recovery_behavior_tree.hpp"
#include "robot_tasks/policy/mission_recovery_policy.hpp"
#include "robot_tasks/behavior/mission_resource_cleanup_behavior_tree.hpp"
#include "robot_tasks/workflow/mission_resource_cleanup.hpp"
#include "robot_tasks/behavior/mission_result_behavior_tree.hpp"
#include "robot_tasks/workflow/mission_result_workflow.hpp"
#include "robot_tasks/behavior/mission_runtime_behavior_tree.hpp"
#include "robot_tasks/workflow/mission_safety_workflow.hpp"
#include "robot_tasks/report/operator_snapshot.hpp"
#include "robot_tasks/workflow/payload_workflow.hpp"
#include "robot_tasks/behavior/queued_mission_start_behavior_tree.hpp"
#include "robot_tasks/estimator/nav2_path_estimator.hpp"

#include "robot_utils/config/action_names.hpp"
#include "robot_utils/config/service_names.hpp"
#include "robot_utils/config/topic_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;
namespace actions = robot_utils::actions;
#include "robot_tasks/model/scenario_catalog.hpp"
#include "robot_tasks/workflow/station_confirmation_workflow.hpp"
#include "robot_tasks/workflow/station_sequence_workflow.hpp"
#include "robot_tasks/model/station_catalog.hpp"
#include "robot_tasks/workflow/station_transport_workflow.hpp"
#include "robot_tasks/behavior/submit_order_behavior_tree.hpp"
#include "robot_tasks/routing/submit_order_router.hpp"
#include "robot_tasks/model/traffic_reservation.hpp"
#include "robot_tasks/workflow/workflow_control.hpp"
#include "std_srvs/srv/trigger.hpp"

using namespace std::chrono_literals;

using NavigateSequence = robot_interfaces_navigation::action::NavigateSequence;
using GoalHandleNavigateSequence = rclcpp_action::ClientGoalHandle<NavigateSequence>;
using ComputePathToPose = nav2_msgs::action::ComputePathToPose;

class MissionRunnerNode final : public rclcpp::Node
{
public:
  MissionRunnerNode();

private:
  using QueuedMission = robot_tasks::QueuedMission;
  using DockRuntimeState = robot_tasks::DockingRuntimeState;
  using StationConfirmation = robot_tasks::StationConfirmationRuntimeState;
  using FulfillmentOrder = robot_tasks::FulfillmentOrderRuntimeState;
  using RemoteTaskState = robot_tasks::RemoteFleetTaskState;
  struct StationTransportExecutionRecord
  {
    robot_tasks::StationTransportRuntimeState state;
    robot_tasks::MissionProfile pickup_profile;
    robot_tasks::MissionProfile dropoff_profile;
    // 路径锁在“真正派发”时才获取；提交阶段只把需要的锁清单存下来，
    // 否则排队中的订单会一直占着整条走廊，后续同走廊订单必然被拒。
    std::vector<std::string> route_lock_ids;
  };
  struct StationTransportDispatchContext
  {
    std::string mission_id;
    robot_tasks::StationTransportLeg leg = robot_tasks::StationTransportLeg::kNone;
    std::uint64_t dispatch_token = 0;
  };

  static geometry_msgs::msg::Quaternion QuaternionFromYaw(double yaw);
  static geometry_msgs::msg::PoseStamped PoseStampedFromWaypoint(
      const robot_tasks::MissionWaypoint &waypoint, const std::string &frame_id,
      const rclcpp::Time &stamp);
  static std::string SanitizeId(const std::string &value);
  static robot_tasks::MissionActionResultCode
  ToMissionActionResultCode(rclcpp_action::ResultCode code);

  bool RunnerBusy() const;

  std::string ActiveMissionId() const;

  bool HasPendingStationTransport() const;

  void RequestPendingStationTransportStartAfterPayloadCleared();

  StationTransportExecutionRecord *FindActiveStationTransport();

  const StationTransportExecutionRecord *FindActiveStationTransport() const;

  void LoadProfile(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void StartMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  template <typename RequestT, typename ResponseT>
    void EnqueueMission(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void CancelQueuedMission(const std::shared_ptr<RequestT> &request,
                             const std::shared_ptr<ResponseT> &response);

  bool MissionBelongsToWorkflowOrder(const std::string &mission_id,
                                       const std::string &order_id) const;

  bool MissionBelongsToStationOrderBatch(const std::string &mission_id,
                                           const std::string &batch_id) const;

  template <typename RequestT, typename ResponseT>
    void CancelWorkflow(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void PauseWorkflow(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ResumeWorkflow(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetWorkflowStatus(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void ReprioritizeQueuedMission(const std::shared_ptr<RequestT> &request,
                                   const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ReprioritizeBatch(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void PreemptMission(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void EstimateMission(const std::shared_ptr<RequestT> &request,
                         const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void RejectSubmitOrder(const std::shared_ptr<ResponseT> &response,
                           const std::string &message) const;

  template <typename ResponseT>
    void FillSubmitOrderResponse(const std::shared_ptr<ResponseT> &response, const bool success,
                                 const std::string &message, const std::string &mission_id,
                                 const std::vector<std::string> &mission_ids,
                                 const int queue_size) const;

  template <typename RequestT, typename ResponseT>
    void SubmitOrder(const std::shared_ptr<RequestT> &request,
                     const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitTransportOrder(const std::shared_ptr<RequestT> &request,
                              const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT> void ListStations(const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT> void ListStationRoutes(const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void BlockStationRoute(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void UnblockStationRoute(const std::shared_ptr<RequestT> &request,
                             const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void ListTrafficReservations(const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void ClearTrafficReservation(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void DetectTrafficDeadlock(const std::shared_ptr<ResponseT> &response) const;

  std::optional<robot_tasks::FleetCatalog> LoadFleet(std::string *message) const;

  void ApplyRuntimeFleetState(robot_tasks::FleetCatalog &catalog) const;

  std::string JoinIds(const std::vector<std::string> &ids) const;

  template <typename RequestT, typename ResponseT>
    void ListFleetRobots(const std::shared_ptr<RequestT> &request,
                         const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void UpdateFleetRobotState(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void UpdateRemoteTaskState(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  std::optional<robot_tasks::FleetRobotTaskScore>
    SelectFleetStationTaskCandidate(const std::string &required_capability,
                                    const std::string &pickup_station,
                                    const std::string &dropoff_station,
                                    std::string *selected_robot_id, std::string *message) const;

  template <typename RequestT, typename ResponseT>
    void PreviewFleetStationTask(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitFleetStationTask(const std::shared_ptr<RequestT> &request,
                                const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitVda5050Order(const std::shared_ptr<RequestT> &request,
                            const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitBusinessOrder(const std::shared_ptr<RequestT> &request,
                             const std::shared_ptr<ResponseT> &response);

  std::optional<robot_tasks::BusinessOrderCatalog> LoadBusinessOrders(std::string *message) const;

  template <typename ResponseT>
    void ListBusinessOrderTypes(const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void GetOperatorSnapshot(const std::shared_ptr<RequestT> &request,
                             const std::shared_ptr<ResponseT> &response) const;

  std::optional<robot_tasks::ScenarioCatalog> LoadScenarios(std::string *message) const;

  template <typename RequestT, typename ResponseT>
    void ListScenarioTasks(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitScenarioTask(const std::shared_ptr<RequestT> &request,
                            const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ListScenarioWorkflows(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitScenarioWorkflow(const std::shared_ptr<RequestT> &request,
                                const std::shared_ptr<ResponseT> &response);

  std::optional<robot_tasks::FacilityCatalog> LoadFacilities(std::string *message) const;

  bool ResourceAvailable(const robot_tasks::FacilityResource &resource) const;

  std::string ResourceStatus(const robot_tasks::FacilityResource &resource) const;

  template <typename RequestT, typename ResponseT>
    void ListFacilityResources(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  void ReleaseResourcesForHolder(const std::string &holder_id);

  template <typename RequestT, typename ResponseT>
    void ReserveFacilityResource(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ReleaseFacilityResource(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  const robot_tasks::FacilityResource *
    FindFacilityByType(const robot_tasks::FacilityCatalog &catalog, const std::string &resource_id,
                       const std::string &resource_type, std::string *message) const;

  template <typename ResponseT>
    void FillLiftStateResponse(const robot_tasks::FacilityResource &resource,
                               const std::shared_ptr<ResponseT> &response) const;

  template <typename ResponseT>
    void FillDoorStateResponse(const robot_tasks::FacilityResource &resource,
                               const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void RequestLiftSession(const std::shared_ptr<RequestT> &request,
                            const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ReleaseLiftSession(const std::shared_ptr<RequestT> &request,
                            const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetLiftState(const std::shared_ptr<RequestT> &request,
                      const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetDoorState(const std::shared_ptr<RequestT> &request,
                      const std::shared_ptr<ResponseT> &response);

  std::optional<robot_tasks::DockCatalog> LoadDocks(std::string *message) const;

  const robot_tasks::Dock *ResolveDock(const robot_tasks::DockCatalog &catalog,
                                         const std::string &requested_dock_id,
                                         std::string *message) const;

  template <typename RequestT, typename ResponseT>
    void ListDocks(const std::shared_ptr<RequestT> &request,
                   const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetDockState(const std::shared_ptr<RequestT> &request,
                      const std::shared_ptr<ResponseT> &response);

  bool ValidateDockReferences(const robot_tasks::Dock &dock,
                                const robot_tasks::FacilityCatalog &facilities,
                                const robot_tasks::StationCatalog &stations,
                                std::string *message) const;

  template <typename RequestT, typename ResponseT>
    void RequestDocking(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void RequestUndocking(const std::shared_ptr<RequestT> &request,
                          const std::shared_ptr<ResponseT> &response);

  robot_tasks::PayloadWorkflowState CurrentPayloadWorkflowState() const;

  void ApplyPayloadWorkflowDecision(const robot_tasks::PayloadWorkflowDecision &decision);

  void RecordPayloadWorkflowEvent(const robot_tasks::PayloadWorkflowDecision &decision);

  template <typename RequestT, typename ResponseT>
    void ConfirmLoad(const std::shared_ptr<RequestT> &request,
                     const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ConfirmUnload(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SetPayloadLoaded(const std::shared_ptr<RequestT> &request,
                          const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ExecuteTopModuleAction(const std::shared_ptr<RequestT> &request,
                                const std::shared_ptr<ResponseT> &response);

  robot_tasks::MissionLocalizationState CurrentLocalizationState() const;

  void ApplyLocalizationDecision(const robot_tasks::MissionLocalizationDecision &decision);

  void HandleLocalizationPose(const geometry_msgs::msg::PoseWithCovarianceStamped &pose);

  template <typename RequestT, typename ResponseT>
    void RequestRelocalization(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SetInitialPoseFromStation(const std::shared_ptr<RequestT> &request,
                                   const std::shared_ptr<ResponseT> &response);

  robot_tasks::MissionSafetyState CurrentMissionSafetyState() const;

  double EffectiveSafetySpeedLimit() const;

  std::string SafetyStateName() const;

  void ApplyMissionSafetyDecision(const robot_tasks::MissionSafetyDecision &decision);

  template <typename RequestT, typename ResponseT>
    void SetDynamicSpeedLimit(const std::shared_ptr<RequestT> &request,
                              const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ReportObstacleBlockage(const std::shared_ptr<RequestT> &request,
                                const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ClearObstacleBlockage(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ExecuteFacilityAction(const std::shared_ptr<RequestT> &request,
                               const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void RequestStationConfirmation(const std::shared_ptr<RequestT> &request,
                                    const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetPendingConfirmations(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void ConfirmStationAction(const std::shared_ptr<RequestT> &request,
                              const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void RejectStationAction(const std::shared_ptr<RequestT> &request,
                             const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void ResolveStationConfirmation(const std::string &confirmation_id, const std::string &state,
                                    const std::string &operator_id, const std::string &note,
                                    const std::shared_ptr<ResponseT> &response);

  void ExpireStationConfirmations();

  void ApplyStationConfirmationTimeout(const std::string &confirmation_id,
                                         StationConfirmation &confirmation);

  void AddStationConfirmation(const std::string &confirmation_id, const std::string &station_id,
                                const std::string &action, const std::string &mission_id,
                                const std::string &operator_hint);

  bool ResolveFulfillmentConfirmation(const std::string &confirmation_id, const std::string &state,
                                        const std::string &operator_id, const std::string &note);

  robot_tasks::StationConfirmationResolveDecision
    ResolveStationConfirmationForRunner(const std::string &confirmation_id, const std::string &state,
                                        const std::string &operator_id, const std::string &note);

  std::optional<std::vector<std::string>>
    QueueFulfillmentStationSequence(const std::string &fulfillment_id,
                                    const std::vector<std::string> &station_ids, const int priority,
                                    const bool start_if_idle, std::string *message, int *queue_size);

  bool FulfillmentExists(const std::string &fulfillment_id) const;

  robot_tasks::FulfillmentSubmitDecision
    PlanFulfillmentSubmitForRunner(const std::string &fulfillment_id, const std::string &order_type,
                                   const std::size_t station_count,
                                   const bool require_two_stations) const;

  template <typename ResponseT>
    bool ApplyFulfillmentSubmitDecision(const robot_tasks::FulfillmentSubmitDecision &decision,
                                        ResponseT *response) const;

  FulfillmentOrder *FindFulfillment(const std::string &fulfillment_id, std::string *message);

  template <typename RequestT, typename ResponseT>
    void SubmitPickingWave(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitReplenishmentOrder(const std::shared_ptr<RequestT> &request,
                                  const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitMilkRun(const std::shared_ptr<RequestT> &request,
                       const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void SubmitFulfillmentOrder(const std::string &fulfillment_id, const std::string &order_type,
                                const std::string &sku_id, const std::string &tote_id,
                                const std::string &pick_station, const std::string &dropoff_station,
                                const int quantity, const int priority, const bool start_if_idle,
                                ResponseT *response);

  template <typename RequestT, typename ResponseT>
    void ConfirmPick(const std::shared_ptr<RequestT> &request,
                     const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ConfirmDropoff(const std::shared_ptr<RequestT> &request,
                        const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void ReportShortPick(const std::shared_ptr<RequestT> &request,
                         const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void GetOrderFulfillmentStatus(const std::shared_ptr<RequestT> &request,
                                   const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitStationTransportOrder(const std::shared_ptr<RequestT> &request,
                                     const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitStationOrderBatch(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void CancelStationOrderBatch(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void EstimateStationTransport(const std::shared_ptr<RequestT> &request,
                                  const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void SubmitStationSequenceTask(const std::shared_ptr<RequestT> &request,
                                   const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void EstimateStationSequence(const std::shared_ptr<RequestT> &request,
                                 const std::shared_ptr<ResponseT> &response);

  std::vector<std::string> ReservedResourceIds() const;

  const robot_tasks::FacilityResource *
    SelectChargingResource(const robot_tasks::FacilityCatalog &catalog,
                           const std::string &requested_charger_id, std::string *message) const;

  template <typename RequestT, typename ResponseT>
    void RequestCharging(const std::shared_ptr<RequestT> &request,
                         const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    void RequestOpportunityCharging(const std::shared_ptr<RequestT> &request,
                                    const std::shared_ptr<ResponseT> &response);

  template <typename ResponseT>
    void FillEstimateResponse(const robot_tasks::MissionProfile &profile,
                              const double requested_speed_mps,
                              const double requested_battery_voltage, ResponseT *response);

  template <typename ResponseT>
    void
    FillStationEstimateResponse(const robot_tasks::MissionProfile &profile,
                                const robot_tasks::StationCatalog &catalog,
                                const std::string &pickup_station, const std::string &dropoff_station,
                                const double requested_speed_mps,
                                const double requested_battery_voltage, ResponseT *response);

  template <typename ResponseT>
    void FillStationSequenceEstimateResponse(const robot_tasks::MissionProfile &profile,
                                             const robot_tasks::StationCatalog &catalog,
                                             const std::vector<std::string> &station_ids,
                                             const double requested_speed_mps,
                                             const double requested_battery_voltage,
                                             ResponseT *response);

  std::optional<double>
    PreferredPathDistanceOverride(const robot_tasks::MissionProfile &profile,
                                  const std::optional<double> fallback_distance_m) const;

  std::optional<double> TryComputeNav2PathDistance(const robot_tasks::MissionProfile &profile) const;

  double RequestedOrDefaultSpeed(const double requested_speed_mps) const;

  double RequestedOrDefaultBattery(const double requested_battery_voltage) const;

  template <typename ResponseT>
    void FillEstimateFields(const robot_tasks::MissionProfile &profile,
                            const robot_tasks::MissionPreflightResult &preflight, ResponseT *response,
                            const std::string &accepted_message) const;

  robot_tasks::MissionPreflightConfig MakePreflightConfig() const;

  robot_tasks::MissionPreflightConfig
    MakePreflightConfig(const double requested_speed_mps,
                        const double requested_battery_voltage) const;

  robot_tasks::MissionPreflightResult
    ValidateMissionForQueue(const robot_tasks::MissionProfile &profile) const;

  robot_tasks::MissionPreflightResult ValidateStationMissionForQueue(
        const robot_tasks::MissionProfile &profile, const robot_tasks::StationCatalog &catalog,
        const std::string &pickup_station, const std::string &dropoff_station) const;

  template <typename ResponseT>
    std::optional<robot_tasks::StationCatalog>
    LoadStations(const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    std::optional<robot_tasks::MissionProfile>
    CreateStationTransportOrderProfile(const RequestT &request,
                                       const std::shared_ptr<ResponseT> &response);

  template <typename RequestT, typename ResponseT>
    std::optional<robot_tasks::MissionProfile>
    CreateStationEstimateProfile(const RequestT &request, const std::shared_ptr<ResponseT> &response);

  template <typename RequestT>
    std::optional<std::vector<robot_tasks::StationSequenceLeg>>
    BuildStationSequenceProfiles(const RequestT &request, const robot_tasks::StationCatalog &catalog,
                                 std::string *message);

  template <typename RequestT>
    std::optional<robot_tasks::MissionProfile>
    BuildStationSequenceEstimateProfile(const RequestT &request,
                                        const robot_tasks::StationCatalog &catalog,
                                        std::string *message) const;

  template <typename RequestT, typename ResponseT>
    std::optional<robot_tasks::MissionProfile>
    CreateTransportOrderProfile(const RequestT &request, const std::shared_ptr<ResponseT> &response);

  bool MissionIdActiveOrQueued(const std::string &mission_id) const;

  std::unordered_set<std::string> ActiveOrQueuedMissionIds() const;

  static std::string RouteLockId(const std::string &from, const std::string &to);

  std::vector<std::string> BuildRouteLockIds(const std::vector<std::string> &station_path) const;

  bool ReserveRouteLocksForMission(const std::string &mission_id,
                                     const std::vector<std::string> &route_lock_ids,
                                     std::string *message);

  void ReleaseRouteLocksForMission(const std::string &mission_id);

  void SortMissionQueue();

  void ApplyQueuedMissionStartPolicy(const bool start_if_idle, const bool preempt_current,
                                       const std::string &active_cancel_message);

  robot_tasks::MissionQueueAdmissionDecision
    AdmitQueuedMissions(const std::vector<QueuedMission> &missions, const bool start_if_idle,
                        const bool preempt_current, const std::string &active_cancel_message,
                        const std::string &response_message, const bool set_state_when_idle = true);

  robot_tasks::MissionQueueAdmissionDecision
    AdmitQueuedMission(const QueuedMission &mission, const bool start_if_idle,
                       const bool preempt_current, const std::string &active_cancel_message,
                       const std::string &response_message, const bool set_state_when_idle = true);

  void ApplyMissionQueueAdmissionState(const robot_tasks::MissionQueueAdmissionDecision &decision);

  void StartNextQueuedMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void RequeueMissionAfterDispatchFailure(
        const robot_tasks::MissionQueueDispatchResult &dispatch, const std::string &reason,
        const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  std::optional<robot_tasks::MissionProfile> LoadDockProfile(std::string *message) const;

  bool DockAlreadyRequestedOrRunning(const std::string &dock_mission_id) const;

  void QueueDockMission(const robot_tasks::MissionProfile &dock_profile, const std::string &reason);

  void RequestDockReturn(const std::string &reason,
                           const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void HandleChassisState(const robot_interfaces_core::msg::ChassisState &state);

  bool MatchesActiveStationTransportContext(const StationTransportDispatchContext &context) const;

  void ApplyStationTransportPostActions(const bool mission_succeeded);

  void FinishStationTransportTerminal(const std::string &mission_id, const std::string &state,
                                        const std::string &message, const bool mission_succeeded);

  void CompleteStationTransportSuccess(const std::string &mission_id, const std::string &message);

  void HandleStationTransportNavigationResult(const StationTransportDispatchContext &context,
                                                const bool succeeded, const bool canceled,
                                                const std::string &result_message);

  void SendStationTransportGoal(const NavigateSequence::Goal &goal,
                                  const StationTransportDispatchContext &context);

  bool DispatchStationTransportLeg(const std::string &mission_id,
                                     const robot_tasks::StationTransportLeg leg, std::string *message);

  bool DispatchMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response,
                         const std::string &accepted_message);

  void SendMissionGoal(const NavigateSequence::Goal &goal,
                         const std::shared_ptr<std_srvs::srv::Trigger::Response> &response,
                         const std::string &accepted_message);

  bool ApplyMissionResultDecision(const robot_tasks::MissionResultWorkflowDecision &result_decision,
                                    const std::string &completed_mission_id,
                                    const bool completed_dock);

  void
    ApplyMissionResultPostActions(const robot_tasks::MissionResultWorkflowDecision &result_decision,
                                  const bool completed_dock,
                                  const std::optional<robot_tasks::MissionProfile> &dock_profile);

  void PauseMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void ResumeMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void CancelMission(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  template <typename ResponseT>
    void GetMissionRecoveryState(const std::shared_ptr<ResponseT> &response) const;

  template <typename RequestT, typename ResponseT>
    void ListMissionEvents(const std::shared_ptr<RequestT> &request,
                           const std::shared_ptr<ResponseT> &response) const;

  void ResetMissionRecoveryState(const std::shared_ptr<std_srvs::srv::Trigger::Response> &response);

  void MarkResourceOccupiedForMission(const std::string &mission_id);

  void ReleaseResourceForMission(const std::string &mission_id);

  void ReleaseAllResourcesForMission(const std::string &mission_id);

  void CompleteDockingMission(const std::string &mission_id);

  bool HandleDockingContactFailure(const std::string &mission_id);

  void MarkDockingMissionTerminal(const std::string &mission_id, const std::string &state,
                                    const std::string &message);

  void HandleMissionFailure(const std::string &failure_message, const bool completed_dock);

  bool RequestActiveMissionCancel(const std::string &message);

  template <typename ServiceT>
    bool SendControlRequest(const typename rclcpp::Client<ServiceT>::SharedPtr &client,
                            const std::string &service_name);

  void Tick();

  void SetState(const std::string &state, const std::string &message, const bool recoverable);

  void RecordMissionEventFor(const std::string &mission_id, const std::string &state,
                               const std::string &previous_state, const std::string &message,
                               const bool recoverable);

  void RecordMissionEvent();

  void PublishState();

  void PublishPayloadState();

  void PublishLocalizationHealth();

  void PublishSafetyState();

  std::string mission_file_;
  std::string dock_mission_file_;
  std::string station_file_;
  std::string facility_file_;
  std::string dock_file_;
  std::string fleet_file_;
  std::string scenario_file_;
  std::string business_order_file_;
  std::string robot_id_;
  std::string top_module_type_;
  std::string preflight_zones_file_;
  std::string preflight_map_name_;
  std::string action_name_;
  std::string pause_service_name_;
  std::string resume_service_name_;
  std::string cancel_service_name_;
  bool auto_start_queue_ = true;
  bool return_to_dock_after_mission_ = false;
  bool return_to_dock_on_low_battery_ = true;
  bool autostart_ = false;
  bool autostart_sent_ = false;
  bool mission_active_ = false;
  bool paused_ = false;
  bool cancellation_requested_ = false;
  bool queue_running_ = false;
  bool queue_start_requested_ = false;
  bool low_battery_dock_request_sent_ = false;
  bool recoverable_ = true;
  bool failure_recovery_enabled_ = true;
  bool preflight_enabled_ = true;
  bool preflight_require_station_route_ = true;
  bool estimate_use_nav2_path_ = true;
  bool opportunity_charge_require_idle_queue_ = true;
  int current_goal_index_ = 0;
  int dock_priority_ = 100;
  int server_timeout_ms_ = 5000;
  int estimate_nav2_server_timeout_ms_ = 50;
  int estimate_nav2_result_timeout_ms_ = 1500;
  int estimate_nav2_total_timeout_ms_ = 500;
  int failure_retry_limit_ = 1;
  int failure_recovery_priority_ = 90;
  int opportunity_charge_priority_ = 75;
  double dock_low_battery_voltage_ = 22.0;
  double opportunity_charge_threshold_voltage_ = 23.2;
  double critical_charge_threshold_voltage_ = 22.0;
  double estimate_nominal_speed_mps_ = 0.35;
  double estimate_battery_drop_per_meter_ = 0.015;
  double estimate_min_battery_voltage_ = 22.0;
  double preflight_default_speed_limit_mps_ = 0.6;
  double current_battery_voltage_ = 0.0;
  double payload_capacity_kg_ = 30.0;
  double payload_weight_kg_ = 0.0;
  double localization_covariance_threshold_ = 0.5;
  double localization_covariance_xy_ = 0.0;
  double safety_runtime_speed_limit_mps_ = 0.0;
  double safety_zone_speed_limit_mps_ = 0.6;
  std::uint64_t next_queue_sequence_ = 0;
  std::uint64_t next_transport_order_sequence_ = 0;
  std::uint64_t next_station_order_sequence_ = 0;
  std::uint64_t next_station_sequence_order_sequence_ = 0;
  std::uint64_t next_charging_request_sequence_ = 0;
  std::uint64_t next_docking_request_sequence_ = 0;
  std::uint64_t next_fleet_task_sequence_ = 0;
  std::string current_state_ = "INITIALIZING";
  std::string previous_state_ = "UNKNOWN";
  std::string last_message_ = "initializing";
  std::string failure_recovery_policy_ = "retry_then_dock";
  std::string estimate_nav2_compute_path_action_ = "/compute_path_to_pose";
  std::string estimate_nav2_planner_id_;
  std::string active_recovery_mission_id_;
  std::string last_failed_mission_id_;
  std::string last_failure_message_;
  std::string last_recovery_action_;
  std::string payload_id_;
  std::string payload_state_ = "EMPTY";
  std::string payload_last_action_ = "none";
  std::string payload_message_ = "payload empty";
  std::string localization_state_ = "UNKNOWN";
  std::string localization_station_id_;
  std::string localization_message_ = "waiting for localization";
  std::string safety_stop_reason_;
  std::string safety_blockage_id_;
  std::string safety_mission_id_;
  std::string safety_message_ = "safety ok";
  int current_failure_retry_count_ = 0;
  bool payload_loaded_ = false;
  bool localization_localized_ = false;
  bool localization_pause_on_lost_ = true;
  bool localization_paused_mission_ = false;
  bool safety_obstacle_blocked_ = false;
  bool safety_obstacle_pause_on_blockage_ = true;
  bool safety_blockage_paused_mission_ = false;
  bool traffic_intersection_locks_enabled_ = true;
  std::optional<robot_tasks::MissionProfile> profile_;
  std::vector<QueuedMission> mission_queue_;
  std::unordered_map<std::string, StationTransportExecutionRecord> station_transport_executions_;
  std::string active_station_transport_id_;
  std::vector<robot_tasks::MissionEvent> mission_events_;
  std::unordered_set<std::string> paused_workflow_orders_;
  std::unordered_map<std::string, robot_tasks::RuntimeFleetRobotState> runtime_fleet_state_;
  std::unordered_map<std::string, RemoteTaskState> remote_tasks_;
  robot_tasks::FacilityReservationMap facility_reservations_;
  robot_tasks::MissionResourceMap facility_resource_by_mission_;
  std::unordered_map<std::string, StationConfirmation> station_confirmations_;
  std::unordered_map<std::string, FulfillmentOrder> fulfillment_orders_;
  robot_tasks::DockingStateMap dock_states_;
  robot_tasks::DockingMissionMap dock_by_mission_;
  robot_tasks::RouteLockMap route_locks_;
  robot_tasks::RouteLockReservationMap route_locks_by_mission_;
  GoalHandleNavigateSequence::SharedPtr current_goal_handle_;
  rclcpp_action::Client<NavigateSequence>::SharedPtr action_client_;
  std::unique_ptr<robot_tasks::Nav2PathEstimator> nav2_path_estimator_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr pause_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr resume_client_;
  rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr cancel_client_;
  rclcpp::Publisher<robot_interfaces_core::msg::RobotState>::SharedPtr state_publisher_;
  rclcpp::Publisher<robot_interfaces_facility::msg::PayloadState>::SharedPtr
      payload_state_publisher_;
  rclcpp::Publisher<robot_interfaces_navigation::msg::LocalizationHealth>::SharedPtr
      localization_health_publisher_;
  rclcpp::Publisher<robot_interfaces_navigation::msg::SafetyState>::SharedPtr
      safety_state_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      initial_pose_publisher_;
  rclcpp::Subscription<robot_interfaces_core::msg::ChassisState>::SharedPtr chassis_subscription_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr
      amcl_pose_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reload_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr pause_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr cancel_service_;
  rclcpp::Service<robot_interfaces_mission::srv::GetMissionRecoveryState>::SharedPtr
      recovery_state_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ListMissionEvents>::SharedPtr
      list_mission_events_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_recovery_service_;
  rclcpp::Service<robot_interfaces_mission::srv::EnqueueMission>::SharedPtr enqueue_service_;
  rclcpp::Service<robot_interfaces_mission::srv::CancelQueuedMission>::SharedPtr
      cancel_queued_service_;
  rclcpp::Service<robot_interfaces_business::srv::CancelWorkflow>::SharedPtr
      cancel_workflow_service_;
  rclcpp::Service<robot_interfaces_business::srv::PauseWorkflow>::SharedPtr pause_workflow_service_;
  rclcpp::Service<robot_interfaces_business::srv::ResumeWorkflow>::SharedPtr
      resume_workflow_service_;
  rclcpp::Service<robot_interfaces_business::srv::GetWorkflowStatus>::SharedPtr
      get_workflow_status_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ReprioritizeQueuedMission>::SharedPtr
      reprioritize_queued_mission_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ReprioritizeBatch>::SharedPtr
      reprioritize_batch_service_;
  rclcpp::Service<robot_interfaces_mission::srv::PreemptMission>::SharedPtr preempt_service_;
  rclcpp::Service<robot_interfaces_mission::srv::EstimateMissionCost>::SharedPtr
      estimate_mission_service_;
  rclcpp::Service<robot_interfaces_business::srv::SubmitOrder>::SharedPtr
      submit_unified_order_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ListStations>::SharedPtr list_stations_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ListStationRoutes>::SharedPtr
      list_station_routes_service_;
  rclcpp::Service<robot_interfaces_mission::srv::BlockStationRoute>::SharedPtr
      block_station_route_service_;
  rclcpp::Service<robot_interfaces_mission::srv::UnblockStationRoute>::SharedPtr
      unblock_station_route_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ListTrafficReservations>::SharedPtr
      list_traffic_reservations_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ClearTrafficReservation>::SharedPtr
      clear_traffic_reservation_service_;
  rclcpp::Service<robot_interfaces_mission::srv::DetectTrafficDeadlock>::SharedPtr
      detect_traffic_deadlock_service_;
  rclcpp::Service<robot_interfaces_fleet::srv::ListFleetRobots>::SharedPtr
      list_fleet_robots_service_;
  rclcpp::Service<robot_interfaces_fleet::srv::UpdateFleetRobotState>::SharedPtr
      update_fleet_robot_state_service_;
  rclcpp::Service<robot_interfaces_fleet::srv::UpdateRemoteTaskState>::SharedPtr
      update_remote_task_state_service_;
  rclcpp::Service<robot_interfaces_fleet::srv::PreviewFleetStationTask>::SharedPtr
      preview_fleet_station_task_service_;
  rclcpp::Service<robot_interfaces_fleet::srv::SubmitFleetStationTask>::SharedPtr
      submit_fleet_station_task_service_;
  rclcpp::Service<robot_interfaces_business::srv::ListBusinessOrderTypes>::SharedPtr
      list_business_order_types_service_;
  rclcpp::Service<robot_interfaces_business::srv::GetOperatorSnapshot>::SharedPtr
      get_operator_snapshot_service_;
  rclcpp::Service<robot_interfaces_business::srv::ListScenarioTasks>::SharedPtr
      list_scenario_tasks_service_;
  rclcpp::Service<robot_interfaces_business::srv::ListScenarioWorkflows>::SharedPtr
      list_scenario_workflows_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ListFacilityResources>::SharedPtr
      list_facility_resources_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ReserveFacilityResource>::SharedPtr
      reserve_facility_resource_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ReleaseFacilityResource>::SharedPtr
      release_facility_resource_service_;
  rclcpp::Service<robot_interfaces_facility::srv::RequestLiftSession>::SharedPtr
      request_lift_session_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ReleaseLiftSession>::SharedPtr
      release_lift_session_service_;
  rclcpp::Service<robot_interfaces_facility::srv::GetLiftState>::SharedPtr get_lift_state_service_;
  rclcpp::Service<robot_interfaces_facility::srv::GetDoorState>::SharedPtr get_door_state_service_;
  rclcpp::Service<robot_interfaces_mission::srv::ListDocks>::SharedPtr list_docks_service_;
  rclcpp::Service<robot_interfaces_mission::srv::RequestDocking>::SharedPtr
      request_docking_service_;
  rclcpp::Service<robot_interfaces_mission::srv::RequestUndocking>::SharedPtr
      request_undocking_service_;
  rclcpp::Service<robot_interfaces_mission::srv::GetDockState>::SharedPtr get_dock_state_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ConfirmLoad>::SharedPtr confirm_load_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ConfirmUnload>::SharedPtr confirm_unload_service_;
  rclcpp::Service<robot_interfaces_facility::srv::SetPayloadLoaded>::SharedPtr
      set_payload_loaded_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ExecuteTopModuleAction>::SharedPtr
      execute_top_module_action_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::RequestRelocalization>::SharedPtr
      request_relocalization_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::SetInitialPoseFromStation>::SharedPtr
      set_initial_pose_from_station_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::SetDynamicSpeedLimit>::SharedPtr
      set_dynamic_speed_limit_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::ReportObstacleBlockage>::SharedPtr
      report_obstacle_blockage_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::ClearObstacleBlockage>::SharedPtr
      clear_obstacle_blockage_service_;
  rclcpp::Service<robot_interfaces_mission::srv::RequestCharging>::SharedPtr
      request_charging_service_;
  rclcpp::Service<robot_interfaces_mission::srv::RequestOpportunityCharging>::SharedPtr
      request_opportunity_charging_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ExecuteFacilityAction>::SharedPtr
      execute_facility_action_service_;
  rclcpp::Service<robot_interfaces_facility::srv::RequestStationConfirmation>::SharedPtr
      request_station_confirmation_service_;
  rclcpp::Service<robot_interfaces_facility::srv::GetPendingConfirmations>::SharedPtr
      get_pending_confirmations_service_;
  rclcpp::Service<robot_interfaces_facility::srv::ConfirmStationAction>::SharedPtr
      confirm_station_action_service_;
  rclcpp::Service<robot_interfaces_facility::srv::RejectStationAction>::SharedPtr
      reject_station_action_service_;
  rclcpp::Service<robot_interfaces_business::srv::ConfirmPick>::SharedPtr confirm_pick_service_;
  rclcpp::Service<robot_interfaces_business::srv::ConfirmDropoff>::SharedPtr
      confirm_dropoff_service_;
  rclcpp::Service<robot_interfaces_business::srv::ReportShortPick>::SharedPtr
      report_short_pick_service_;
  rclcpp::Service<robot_interfaces_business::srv::GetOrderFulfillmentStatus>::SharedPtr
      get_order_fulfillment_status_service_;
  rclcpp::Service<robot_interfaces_mission::srv::SubmitStationTransportOrder>::SharedPtr
      submit_station_order_service_;
  rclcpp::Service<robot_interfaces_mission::srv::SubmitStationOrderBatch>::SharedPtr
      submit_station_order_batch_service_;
  rclcpp::Service<robot_interfaces_mission::srv::CancelStationOrderBatch>::SharedPtr
      cancel_station_order_batch_service_;
  rclcpp::Service<robot_interfaces_mission::srv::SubmitStationSequenceTask>::SharedPtr
      submit_station_sequence_service_;
  rclcpp::Service<robot_interfaces_mission::srv::EstimateStationTransport>::SharedPtr
      estimate_station_transport_service_;
  rclcpp::Service<robot_interfaces_mission::srv::EstimateStationSequence>::SharedPtr
      estimate_station_sequence_service_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr return_to_dock_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};
