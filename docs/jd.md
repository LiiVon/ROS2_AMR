## 项目：室内站点间运输 AMR 全栈系统（ROS 2 / C++）

**项目描述：**
基于 ROS 2 Jazzy 的室内自主移动机器人（AMR）全栈软件系统，覆盖底盘驱动、传感器链路、速度安全、导航与路径跟踪、任务调度、故障监控与仿真评测，实现"接单 → 路径规划 → 导航 → 站点作业 → 资源释放"的完整闭环，可在无硬件条件下用 mock 后端与 Gazebo 全链路联调。

**技术栈：**
C++17、ROS 2 Jazzy（rclcpp / rosidl / ament_cmake / colcon）、Nav2、robot_localization、slam_toolbox、ros2_control、BehaviorTree.CPP、diagnostic_updater / diagnostic_aggregator、Gazebo、twist_mux、Python（rclpy / launch）、gtest / pytest、Git、Linux

**主要成果：**

1. **搭建三层架构与接口契约体系并工程化落地**：按"契约层—能力层—编排层"拆分 18 个包，7 个接口包按业务域拆出 94 个 msg/srv/action 契约，业务包之间只依赖契约、不互相 include；建立话题/服务名唯一常量源，配合自研规范检查脚本在 CI 中强制"禁止手写字符串、禁止版本号前缀、目录分层不堆散装文件"；配套 48 个测试文件、430+ 用例与冒烟脚本，用启动测试守住关键约束。

2. **实现底盘驱动与硬件抽象五级分层**：按协议层—传输层—运动学层—适配层—ros2_control 分层封装，支持 mock / 串口 / UDP 三种通信后端与文本协议、厂商二进制协议两种编码；实现差速与麦轮运动学正逆解互算及里程计积分/清零、里程轨迹回放，使上层导航与跟踪在仿真、模拟后端与真机之间零改动切换，无硬件也能跑通全链路。

3. **完成传感器链路标准化与里程计融合**：实现激光过滤链（角度范围、距离门限、区域掩膜，`/sim/scan` → `/scan`）、IMU 厂商 100D4 二进制帧解析与坐标系/`frame_id` 归一化；用 robot_localization 的 EKF 融合轮速里程计与 IMU 输出 `/odometry/filtered`，并实现无硬件时的假扫描节点供导航联调；滤波后数据是导航唯一输入，原始数据保留用于诊断。

4. **构建"唯一发布者"的速度安全链与三层故障闭环**：nav2 / 路径跟踪 / 遥控三路指令经 twist_mux 按优先级（40/60/100）仲裁后，由安全闸门唯一发布 `/cmd_vel`，闸门实现看门狗判活、急停与运行期安全停、动态限速与角速度限幅、人工接管锁，并用 publisher count 恒为 1 的断言守住该约束；`system_monitor_node` 以 200 ms 周期对底盘、急停、激光、IMU、里程计五路信号做"新鲜度优先"判定并取最坏级别合成 `/system/health`，同时经 diagnostic_updater 输出 6 个诊断项由 aggregator 归并为 `/Robot` 诊断树；`fault_supervisor_node` 用 100 ms 状态机（WAITING/ARMING/FAULT/RECOVERING/CLEAR）通过 `std_srvs/SetBool` 调用急停置位/解除服务，处理启动宽限期、命令冷却、健康断流即判故障与"急停激活导致 WARN 的自由锁"等边界，并用桩服务单测覆盖置位与自动恢复。

5. **实现导航集成、路径跟踪与可信评测**：封装地图目录与切换、区域语义导出（限速/禁行掩膜）与 Nav2 编排，提供基础（RPP + NavFn）与进阶（MPPI + Smac）两套参数集、控制频率 20 Hz → 30 Hz；Pure Pursuit 与 Stanley 控制器以不依赖 rclcpp 的纯函数实现，可脱开 ROS 单测；实验运行器采集横向/航向误差、用真实 odom 位姿差计算行驶里程并输出 CSV/JSON 报告，避免"误差累加冒充里程"的失真指标。

6. **主导任务调度中枢与仿真演示**：实现订单路由、优先级队列（支持重排/抢占/取消）、出发前预检、设施与路段预约、充电对桩与失败恢复的完整闭环，决策逻辑放在不含 ROS 依赖的纯 C++ 层并以 BehaviorTree.CPP 编排，节点层仅做请求适配；导航执行三级降级（FollowWaypoints → NavigateToPose → 基于 `/odom` 的仿真运动闭环），任一级不可用即显式失败而非静默成功；仿真侧完成 Gazebo 场景、ROS⇄Gazebo 实体桥接、平面里程计真值与 40+ 阶段自动演示导演（含双车会车），并用 Python 标准库 + rclpy 实现 REST 网关，把 13 个 ROS 服务一对一映射为 HTTP（不可达统一返回 503）。

---

## 精简版（一页纸简历用，每条 1–2 行）

**项目：室内站点间运输 AMR 全栈系统**

**项目描述：**
基于 ROS 2 Jazzy 的室内自主移动机器人软件系统，打通底盘驱动、传感器、速度安全、导航跟踪、任务调度、故障监控与仿真评测，实现"接单 → 规划 → 导航 → 站点作业 → 资源释放"全链路闭环。

**技术栈：**
C++17、ROS 2 Jazzy、Nav2、robot_localization、Gazebo、BehaviorTree.CPP、diagnostic_updater/aggregator、ros2_control、Python（rclpy/launch）、gtest、Git

**主要成果：**

1. 按"契约—能力—编排"三层拆分 18 个包，7 个接口包定义 94 个 msg/srv/action，业务包仅依赖契约；建立话题/服务名唯一常量源与规范检查脚本，48 个测试文件、430+ 用例纳入 CI。

2. 底盘驱动支持 mock/串口/UDP 三后端与文本、厂商二进制两套协议，实现差速与麦轮运动学互算、里程计积分与清零，按协议—传输—运动学—适配—ros2_control 五级分层，无硬件即可全链路联调。

3. 传感器链路标准化：激光过滤链（角度/距离/区域掩膜）、IMU 100D4 二进制帧解析与坐标归一化、EKF 融合轮速与 IMU 输出 `/odometry/filtered`，并提供假扫描支撑无硬件联调。

4. 三路速度指令经 twist_mux 按优先级（40/60/100）仲裁，安全闸门唯一发布 `/cmd_vel` 并实现看门狗、急停、动态限幅与接管锁；配套 monitor（五路新鲜度判定 → `/system/health` + 6 项诊断树）与 supervisor（100 ms 状态机驱动急停置位/解除）构成三层安全闭环。

5. 集成 Nav2 并输出区域限速/禁行掩膜，提供 RPP+NavFn 与 MPPI+Smac 两套参数集（控制频率 20 → 30 Hz）；Pure Pursuit、Stanley 以纯函数实现可脱 ROS 单测；评测用真实 odom 位姿差统计横向/航向误差并输出 CSV/JSON。

6. 任务中枢实现订单路由、优先级队列（重排/抢占/取消）、预检、设施预约、充电对桩与失败恢复，决策层不含 ROS 依赖并交由 BehaviorTree.CPP 编排；导航执行三级降级且失败可见；仿真侧完成 Gazebo 桥接、里程计真值与 40+ 阶段演示；REST 网关映射 13 个 ROS 服务，不可达统一 503。
