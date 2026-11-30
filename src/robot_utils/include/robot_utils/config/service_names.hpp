/**
 * @file service_names.hpp
 * @brief 全项目服务名常量（常量配置层，自动生成）。
 * @details 所属包：`robot_utils`；所在层次：常量配置层。
 *
 * 这里是**服务名的唯一来源**：`create_service` / `create_client` 必须引用本文件常量，
 * 不再手写 `"/business/submit_order"` 这类字面量（由 `tools/check_conventions.py` 把关）。
 *
 * 生成方式：`python3 tools/gen_names.py`，真源是 `config/names.yaml`，**勿手改本文件**。
 * 本文件只放字符串、不含接口类型，因此 `robot_utils` 的依赖方向不变。
 */

#pragma once

namespace robot_utils::services
{

  // ---------------- business ----------------
  constexpr const char *kBusinessCancelWorkflow = "/business/cancel_workflow";
  constexpr const char *kBusinessConfirmDropoff = "/business/confirm_dropoff";
  constexpr const char *kBusinessConfirmPick = "/business/confirm_pick";
  constexpr const char *kBusinessGetFulfillmentStatus = "/business/get_fulfillment_status";
  constexpr const char *kBusinessGetOperatorSnapshot = "/business/get_operator_snapshot";
  constexpr const char *kBusinessGetWorkflowStatus = "/business/get_workflow_status";
  constexpr const char *kBusinessListOrderTypes = "/business/list_order_types";
  constexpr const char *kBusinessListScenarioTasks = "/business/list_scenario_tasks";
  constexpr const char *kBusinessListScenarioWorkflows = "/business/list_scenario_workflows";
  constexpr const char *kBusinessPauseWorkflow = "/business/pause_workflow";
  constexpr const char *kBusinessReportShortPick = "/business/report_short_pick";
  constexpr const char *kBusinessResumeWorkflow = "/business/resume_workflow";
  constexpr const char *kBusinessSubmitOrder =
      "/business/submit_order";  // ---------------- chassis ----------------

  // ---------------- chassis ----------------
  constexpr const char *kChassisClearOdometry = "/chassis/clear_odometry";
  constexpr const char *kChassisResetOdomPath = "/chassis/reset_odom_path";
  constexpr const char *kChassisSetMode =
      "/chassis/set_mode";  // ---------------- facility ----------------

  // ---------------- facility ----------------
  constexpr const char *kFacilityConfirmLoad = "/facility/confirm_load";
  constexpr const char *kFacilityConfirmStationAction = "/facility/confirm_station_action";
  constexpr const char *kFacilityConfirmUnload = "/facility/confirm_unload";
  constexpr const char *kFacilityExecuteAction = "/facility/execute_action";
  constexpr const char *kFacilityExecuteTopModuleAction = "/facility/execute_top_module_action";
  constexpr const char *kFacilityGetDoorState = "/facility/get_door_state";
  constexpr const char *kFacilityGetLiftState = "/facility/get_lift_state";
  constexpr const char *kFacilityGetPendingConfirmations = "/facility/get_pending_confirmations";
  constexpr const char *kFacilityListResources = "/facility/list_resources";
  constexpr const char *kFacilityRejectStationAction = "/facility/reject_station_action";
  constexpr const char *kFacilityReleaseLiftSession = "/facility/release_lift_session";
  constexpr const char *kFacilityReleaseResource = "/facility/release_resource";
  constexpr const char *kFacilityRequestLiftSession = "/facility/request_lift_session";
  constexpr const char *kFacilityRequestStationConfirmation =
      "/facility/request_station_confirmation";
  constexpr const char *kFacilityReserveResource = "/facility/reserve_resource";
  constexpr const char *kFacilitySetPayloadLoaded =
      "/facility/set_payload_loaded";  // ---------------- fleet ----------------

  // ---------------- fleet ----------------
  constexpr const char *kFleetListRobots = "/fleet/list_robots";
  constexpr const char *kFleetPreviewStationTask = "/fleet/preview_station_task";
  constexpr const char *kFleetSubmitStationTask = "/fleet/submit_station_task";
  constexpr const char *kFleetUpdateRemoteTask = "/fleet/update_remote_task";
  constexpr const char *kFleetUpdateRobotState =
      "/fleet/update_robot_state";  // ---------------- mission ----------------

  // ---------------- mission ----------------
  constexpr const char *kMissionBlockRoute = "/mission/block_route";
  constexpr const char *kMissionCancel = "/mission/cancel";
  constexpr const char *kMissionCancelProfile = "/mission/cancel_profile";
  constexpr const char *kMissionCancelQueued = "/mission/cancel_queued";
  constexpr const char *kMissionCancelStationBatch = "/mission/cancel_station_batch";
  constexpr const char *kMissionClearReservation = "/mission/clear_reservation";
  constexpr const char *kMissionDetectDeadlock = "/mission/detect_deadlock";
  constexpr const char *kMissionEnqueue = "/mission/enqueue";
  constexpr const char *kMissionEstimateCost = "/mission/estimate_cost";
  constexpr const char *kMissionEstimateStationSequence = "/mission/estimate_station_sequence";
  constexpr const char *kMissionEstimateStationTransport = "/mission/estimate_station_transport";
  constexpr const char *kMissionGetDockState = "/mission/get_dock_state";
  constexpr const char *kMissionGetRecoveryState = "/mission/get_recovery_state";
  constexpr const char *kMissionListDocks = "/mission/list_docks";
  constexpr const char *kMissionListEvents = "/mission/list_events";
  constexpr const char *kMissionListReservations = "/mission/list_reservations";
  constexpr const char *kMissionListStationRoutes = "/mission/list_station_routes";
  constexpr const char *kMissionListStations = "/mission/list_stations";
  constexpr const char *kMissionPause = "/mission/pause";
  constexpr const char *kMissionPauseProfile = "/mission/pause_profile";
  constexpr const char *kMissionPreempt = "/mission/preempt";
  constexpr const char *kMissionReloadProfile = "/mission/reload_profile";
  constexpr const char *kMissionReprioritize = "/mission/reprioritize";
  constexpr const char *kMissionReprioritizeBatch = "/mission/reprioritize_batch";
  constexpr const char *kMissionRequestCharging = "/mission/request_charging";
  constexpr const char *kMissionRequestDocking = "/mission/request_docking";
  constexpr const char *kMissionRequestOpportunityCharging =
      "/mission/request_opportunity_charging";
  constexpr const char *kMissionRequestUndocking = "/mission/request_undocking";
  constexpr const char *kMissionResetRecoveryState = "/mission/reset_recovery_state";
  constexpr const char *kMissionResume = "/mission/resume";
  constexpr const char *kMissionResumeProfile = "/mission/resume_profile";
  constexpr const char *kMissionReturnToDock = "/mission/return_to_dock";
  constexpr const char *kMissionStartProfile = "/mission/start_profile";
  constexpr const char *kMissionSubmitStationBatch = "/mission/submit_station_batch";
  constexpr const char *kMissionSubmitStationSequence = "/mission/submit_station_sequence";
  constexpr const char *kMissionSubmitStationTransport = "/mission/submit_station_transport";
  constexpr const char *kMissionUnblockRoute =
      "/mission/unblock_route";  // ---------------- navigation ----------------

  // ---------------- navigation ----------------
  constexpr const char *kNavigationClearObstacle = "/navigation/clear_obstacle";
  constexpr const char *kNavigationEvaluatePosition = "/navigation/evaluate_position";
  constexpr const char *kNavigationGetStatistics = "/navigation/get_statistics";
  constexpr const char *kNavigationListMapZones = "/navigation/list_map_zones";
  constexpr const char *kNavigationListMaps = "/navigation/list_maps";
  constexpr const char *kNavigationReportObstacle = "/navigation/report_obstacle";
  constexpr const char *kNavigationRequestRelocalization = "/navigation/request_relocalization";
  constexpr const char *kNavigationSetActiveMap = "/navigation/set_active_map";
  constexpr const char *kNavigationSetInitialPose = "/navigation/set_initial_pose";
  constexpr const char *kNavigationSetSpeedLimit =
      "/navigation/set_speed_limit";  // ---------------- sensors ----------------

  // ---------------- sensors ----------------
  constexpr const char *kSensorsImuStartCalibration = "/sensors/imu/start_calibration";
  constexpr const char *kSensorsImuStopCalibration =
      "/sensors/imu/stop_calibration";  // ---------------- site ----------------

  // ---------------- site ----------------
  constexpr const char *kSiteActivate = "/site/activate";
  constexpr const char *kSiteRollback = "/site/rollback";
  constexpr const char *kSiteValidate =
      "/site/validate";  // ---------------- teleop ----------------

  // ---------------- teleop ----------------
  constexpr const char *kTeleopClearEmergencyStop = "/teleop/clear_emergency_stop";
  constexpr const char *kTeleopEnableEmergencyStop = "/teleop/enable_emergency_stop";
  constexpr const char *kTeleopSetManualTakeover = "/teleop/set_manual_takeover";
  constexpr const char *kTeleopSetSource = "/teleop/set_source";

}  // namespace robot_utils::services
