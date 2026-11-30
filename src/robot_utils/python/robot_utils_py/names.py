"""话题名/服务名常量（自动生成，勿手改）。

真源：`src/robot_utils/config/names.yaml`
生成：`python3 tools/gen_names.py`
与 C++ 侧 `topic_names.hpp` / `service_names.hpp` 一一对应，供 launch 与 Python 工具使用。
"""


class topics:
    # ---------------- 底盘 ----------------
    # 底盘状态：连接/故障码/电压
    kChassisState = "/chassis/state"
    # 里程计轨迹（Path），odom_path_recorder_node 发布
    kChassisOdomPath = "/chassis/odom_path"
    # ---------------- 传感器 ----------------
    # 激光扫描（已过滤），laser_filter_node 发布
    kScan = "/scan"
    # 仿真原始扫描
    kSimScan = "/sim/scan"
    # IMU 数据，供 EKF 融合
    kImu = "/imu/data"
    # 仿真 IMU 原始数据
    kSimImu = "/sim/imu"
    # 100D4 原始字节流（串口桥 → 解析节点）
    kImuRawBytes = "/imu/raw_bytes"
    # 磁力校准状态文本
    kImuCalibrationState = "/imu/calibration_state"
    # ---------------- 里程计 ----------------
    # 里程计位姿与速度（driver 或 EKF 发布，二者互斥）
    kOdom = "/odom"
    # 纯轮速里程计，未经 EKF 融合
    kWheelOdom = "/wheel/odom"
    # EKF（robot_localization）融合后的里程计
    kFilteredOdom = "/odometry/filtered"
    # Gazebo 模型里程计（仿真专用）
    kGazeboOdom = "/model/mobile_robot/odometry"
    # ---------------- 速度指令链路 ----------------
    # 唯一最终速度指令，仅安全闸门发布
    kCmdVel = "/cmd_vel"
    # 仲裁输出，mux → 安全闸门
    kCmdVelMuxed = "/cmd_vel/muxed"
    # 导航源（优先级 40）
    kNav2CmdVel = "/cmd_vel/nav2"
    # 路径跟踪源（优先级 60）
    kTrackingCmdVel = "/cmd_vel/tracking"
    # 遥控源（优先级 100）
    kTeleopCmdVel = "/cmd_vel/teleop"
    # 虚拟遥控输入（键盘/仿真运动）
    kVirtualRcCmdVel = "/cmd_vel/virtual_rc"
    # 仿真第二台车速度指令
    kRobot2CmdVel = "/robot_2/cmd_vel"
    # ---------------- 遥控/接管 ----------------
    # 虚拟摇杆轴值
    kTeleopJoy = "/teleop/joy"
    # 人工接管标志
    kTeleopManualState = "/teleop/manual_state"
    # 接管状态副本
    kTeleopTakeover = "/teleop/takeover"
    # twist_mux 锁通道
    kTeleopTakeoverLock = "/teleop/takeover_lock"
    # 当前生效指令源描述
    kTeleopActiveSource = "/teleop/active_source"
    # ---------------- 系统与安全 ----------------
    # 单一健康结论
    kSystemHealth = "/system/health"
    # 故障监督器状态机输出
    kSystemFaultState = "/system/fault_state"
    # 急停状态
    kSystemEmergencyStop = "/system/emergency_stop"
    # ---------------- 导航 ----------------
    # 导航任务状态
    kNavigationTaskState = "/navigation/task_state"
    # 任务进度（当前/总路点）
    kNavigationTaskStatus = "/navigation/task_status"
    # 当前目标点（transient_local）
    kNavigationCurrentGoal = "/navigation/current_goal"
    # 当前参考路径（transient_local）
    kNavigationCurrentPath = "/navigation/current_path"
    # 运行期安全状态
    kNavigationSafetyState = "/navigation/safety_state"
    # 定位健康度
    kNavigationLocalizationHealth = "/navigation/localization_health"
    # 当前激活地图
    kNavigationMapState = "/navigation/map_state"
    # 可用地图清单
    kNavigationMapCatalog = "/navigation/map_catalog"
    # 语义区域（限速/禁行）
    kNavigationMapZones = "/navigation/map_zones"
    # ---------------- 路径跟踪 ----------------
    # 参考路径，path_publisher → 控制器
    kReferencePath = "/tracking/reference_path"
    # 跟踪误差，控制器 → experiment_runner
    kTrackingError = "/tracking/error"
    # ---------------- 业务与仿真 ----------------
    # 载具状态
    kFacilityPayloadState = "/facility/payload_state"
    # 实验结果统计
    kExperimentStatistics = "/experiment/statistics"
    # 仿真可视化标记
    kSimMarkers = "/sim/markers"
    # 仿真演示时间线文本
    kSimTimeline = "/sim/timeline"
    # 仿真第二台车里程计
    kRobot2Odom = "/robot_2/odom"


class services:
    # ---------------- business ----------------
    kBusinessCancelWorkflow = "/business/cancel_workflow"
    kBusinessConfirmDropoff = "/business/confirm_dropoff"
    kBusinessConfirmPick = "/business/confirm_pick"
    kBusinessGetFulfillmentStatus = "/business/get_fulfillment_status"
    kBusinessGetOperatorSnapshot = "/business/get_operator_snapshot"
    kBusinessGetWorkflowStatus = "/business/get_workflow_status"
    kBusinessListOrderTypes = "/business/list_order_types"
    kBusinessListScenarioTasks = "/business/list_scenario_tasks"
    kBusinessListScenarioWorkflows = "/business/list_scenario_workflows"
    kBusinessPauseWorkflow = "/business/pause_workflow"
    kBusinessReportShortPick = "/business/report_short_pick"
    kBusinessResumeWorkflow = "/business/resume_workflow"
    # ---------------- chassis ----------------
    kBusinessSubmitOrder = "/business/submit_order"
    # ---------------- chassis ----------------
    kChassisClearOdometry = "/chassis/clear_odometry"
    kChassisResetOdomPath = "/chassis/reset_odom_path"
    # ---------------- facility ----------------
    kChassisSetMode = "/chassis/set_mode"
    # ---------------- facility ----------------
    kFacilityConfirmLoad = "/facility/confirm_load"
    kFacilityConfirmStationAction = "/facility/confirm_station_action"
    kFacilityConfirmUnload = "/facility/confirm_unload"
    kFacilityExecuteAction = "/facility/execute_action"
    kFacilityExecuteTopModuleAction = "/facility/execute_top_module_action"
    kFacilityGetDoorState = "/facility/get_door_state"
    kFacilityGetLiftState = "/facility/get_lift_state"
    kFacilityGetPendingConfirmations = "/facility/get_pending_confirmations"
    kFacilityListResources = "/facility/list_resources"
    kFacilityRejectStationAction = "/facility/reject_station_action"
    kFacilityReleaseLiftSession = "/facility/release_lift_session"
    kFacilityReleaseResource = "/facility/release_resource"
    kFacilityRequestLiftSession = "/facility/request_lift_session"
    kFacilityRequestStationConfirmation = "/facility/request_station_confirmation"
    kFacilityReserveResource = "/facility/reserve_resource"
    # ---------------- fleet ----------------
    kFacilitySetPayloadLoaded = "/facility/set_payload_loaded"
    # ---------------- fleet ----------------
    kFleetListRobots = "/fleet/list_robots"
    kFleetPreviewStationTask = "/fleet/preview_station_task"
    kFleetSubmitStationTask = "/fleet/submit_station_task"
    kFleetUpdateRemoteTask = "/fleet/update_remote_task"
    # ---------------- mission ----------------
    kFleetUpdateRobotState = "/fleet/update_robot_state"
    # ---------------- mission ----------------
    kMissionBlockRoute = "/mission/block_route"
    kMissionCancel = "/mission/cancel"
    kMissionCancelProfile = "/mission/cancel_profile"
    kMissionCancelQueued = "/mission/cancel_queued"
    kMissionCancelStationBatch = "/mission/cancel_station_batch"
    kMissionClearReservation = "/mission/clear_reservation"
    kMissionDetectDeadlock = "/mission/detect_deadlock"
    kMissionEnqueue = "/mission/enqueue"
    kMissionEstimateCost = "/mission/estimate_cost"
    kMissionEstimateStationSequence = "/mission/estimate_station_sequence"
    kMissionEstimateStationTransport = "/mission/estimate_station_transport"
    kMissionGetDockState = "/mission/get_dock_state"
    kMissionGetRecoveryState = "/mission/get_recovery_state"
    kMissionListDocks = "/mission/list_docks"
    kMissionListEvents = "/mission/list_events"
    kMissionListReservations = "/mission/list_reservations"
    kMissionListStationRoutes = "/mission/list_station_routes"
    kMissionListStations = "/mission/list_stations"
    kMissionPause = "/mission/pause"
    kMissionPauseProfile = "/mission/pause_profile"
    kMissionPreempt = "/mission/preempt"
    kMissionReloadProfile = "/mission/reload_profile"
    kMissionReprioritize = "/mission/reprioritize"
    kMissionReprioritizeBatch = "/mission/reprioritize_batch"
    kMissionRequestCharging = "/mission/request_charging"
    kMissionRequestDocking = "/mission/request_docking"
    kMissionRequestOpportunityCharging = "/mission/request_opportunity_charging"
    kMissionRequestUndocking = "/mission/request_undocking"
    kMissionResetRecoveryState = "/mission/reset_recovery_state"
    kMissionResume = "/mission/resume"
    kMissionResumeProfile = "/mission/resume_profile"
    kMissionReturnToDock = "/mission/return_to_dock"
    kMissionStartProfile = "/mission/start_profile"
    kMissionSubmitStationBatch = "/mission/submit_station_batch"
    kMissionSubmitStationSequence = "/mission/submit_station_sequence"
    kMissionSubmitStationTransport = "/mission/submit_station_transport"
    # ---------------- navigation ----------------
    kMissionUnblockRoute = "/mission/unblock_route"
    # ---------------- navigation ----------------
    kNavigationClearObstacle = "/navigation/clear_obstacle"
    kNavigationEvaluatePosition = "/navigation/evaluate_position"
    kNavigationGetStatistics = "/navigation/get_statistics"
    kNavigationListMapZones = "/navigation/list_map_zones"
    kNavigationListMaps = "/navigation/list_maps"
    kNavigationReportObstacle = "/navigation/report_obstacle"
    kNavigationRequestRelocalization = "/navigation/request_relocalization"
    kNavigationSetActiveMap = "/navigation/set_active_map"
    kNavigationSetInitialPose = "/navigation/set_initial_pose"
    # ---------------- sensors ----------------
    kNavigationSetSpeedLimit = "/navigation/set_speed_limit"
    # ---------------- sensors ----------------
    kSensorsImuStartCalibration = "/sensors/imu/start_calibration"
    # ---------------- site ----------------
    kSensorsImuStopCalibration = "/sensors/imu/stop_calibration"
    # ---------------- site ----------------
    kSiteActivate = "/site/activate"
    kSiteRollback = "/site/rollback"
    # ---------------- teleop ----------------
    kSiteValidate = "/site/validate"
    # ---------------- teleop ----------------
    kTeleopClearEmergencyStop = "/teleop/clear_emergency_stop"
    kTeleopEnableEmergencyStop = "/teleop/enable_emergency_stop"
    kTeleopSetManualTakeover = "/teleop/set_manual_takeover"
    kTeleopSetSource = "/teleop/set_source"


__all__ = ["topics", "services"]
