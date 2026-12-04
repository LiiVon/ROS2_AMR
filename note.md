### robot_interfaces_core --> TrackingError.msg
横向误差和航向误差是什么？  
- 横向：机器人偏离路线有多远  
- 航向：机器人朝向和路线方向差了多少角度

### robot_interfaces_core --> CMakeLists.txt
1. find_package(rosidl_default_generators REQUIRED)是什么？  
找到 ROS 2 提供的接口生成工具，让当前功能包具备将 .msg、.srv、.action 文件转换成 ROS 2 可用接口代码的能力  


2. ament_export_dependencies(rosidl_default_runtime)是什么？  
把当前接口包运行时需要的依赖导出给其他 ROS2 功能包，让依赖当前接口包的下游包能够正确找到并使用生成的消息、服务和动作接口  

3. `rosidl_default_runtime` 和 `rosidl_default_generators` 分别是干啥的？  
- rosidl_default_generators：负责生成接口代码。
- rosidl_default_runtime：负责提供生成后的接口在运行时所需的依赖支持。

### robot_interfaces_core --> package.xml
``` text
  <buildtool_depend>rosidl_default_generators</buildtool_depend>
  <exec_depend>rosidl_default_runtime</exec_depend>
  <member_of_group>rosidl_interface_packages</member_of_group>
```
分别是干啥的？  
- <buildtool_depend>：构建工具依赖，表示当前功能包在构建阶段需要 rosidl_default_generators  
- <exec_depend>：运行时依赖，表示当前功能包在运行时需要 rosidl_default_runtime  
- <member_of_group>：声明接口包身份，告诉ROS2:当前功能包属于 rosidl_interface_packages 这个接口包分组

### robot_interfaces_navigation --> NavigateSequence.msg
geometry_msgs/PoseStamped[] goals是什么？  
- geometry_msgs  官方几何消息包
- PoseStamped  pose位姿 + stamped 时间戳和坐标系   
``` text
lz@lz-VMware-Virtual-Platform:~/TransportAMR$ ros2 interface show geometry_msgs/msg/PoseStamped
# A Pose with reference coordinate frame and timestamp

std_msgs/Header header
        builtin_interfaces/Time stamp
                int32 sec
                uint32 nanosec
        string frame_id
Pose pose
        Point position
                float64 x
                float64 y
                float64 z
        Quaternion orientation
                float64 x 0
                float64 y 0
                float64 z 0
                float64 w 1
```

### 定义了srv，msg，action这些接口包的内容后，后续是怎么使用这些的？举个例子？

#### msg
1. 假设定义了robot_interfaces_core/msg/RobotState.msg
``` text
std_msgs/Header header
float64 linear_velocity
float64 angular_velocity
bool is_moving
uint8 control_mode
```
2. 需要先导入依赖声明
``` text
cmakelists
find_package(robot_interfaces_core REQUIRED)

ament_target_dependencies(
    chassis_node
    rclcpp
    robot_interfaces_core
)

// package.xml
<depend>robot_interfaces_core</depend>

// C++
#include "robot_interfaces_core/msg/robot_state.hpp"
```
3. ROS2 会根据 .msg 自动生成对应的 C++ 类型  
RobotState.msg ---> robot_interfaces_core::msg::RobotState  
开始发布消息:
``` text
class ChassisNode : public rclcpp::Node
{
public:
    ChassisNode() : Node("chassis_node")
    {
        publisher_ =
            create_publisher<
                robot_interfaces_core::msg::RobotState
            >("/robot/state", 10);

        timer_ = create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&ChassisNode::publishState, this)
        );
    }

private:
    void publishState()
    {
        robot_interfaces_core::msg::RobotState msg;

        msg.header.stamp = now();
        msg.linear_velocity = 0.5;
        msg.angular_velocity = 0.0;
        msg.is_moving = true;
        msg.control_mode = 1;

        publisher_->publish(msg);
    }

    rclcpp::Publisher<
        robot_interfaces_core::msg::RobotState
    >::SharedPtr publisher_;

    rclcpp::TimerBase::SharedPtr timer_;
};
```
4. 另一个节点订阅消息
``` text
#include "robot_interfaces_core/msg/robot_state.hpp"

class MonitorNode : public rclcpp::Node
{
public:
    MonitorNode() : Node("monitor_node")
    {
        subscription_ = create_subscription<
            robot_interfaces_core::msg::RobotState
        >(
            "/robot/state",
            10,
            [this](
                const robot_interfaces_core::msg::RobotState::SharedPtr msg
            )
            {
                RCLCPP_INFO(
                    get_logger(),
                    "速度: %.2f, 是否运动: %d",
                    msg->linear_velocity,
                    msg->is_moving
                );
            }
        );
    }

private:
    rclcpp::Subscription<
        robot_interfaces_core::msg::RobotState
    >::SharedPtr subscription_;
};
```

#### srv
1. 假设定义了：robot_interfaces_core/srv/SetControlMode.srv
``` text
uint8 mode
---
bool success
string message
``` 
假设：
- 0：手动模式
- 1：自动模式
- 2：急停模式

2. 服务端：底盘节点提供服务
``` text
#include "robot_interfaces_core/srv/set_control_mode.hpp"

using SetControlMode =
    robot_interfaces_core::srv::SetControlMode;

service_ = create_service<SetControlMode>(
    "/chassis/set_control_mode",
    [this](
        const std::shared_ptr<SetControlMode::Request> request,
        std::shared_ptr<SetControlMode::Response> response
    )
    {
        if (request->mode <= 2)
        {
            // 实际项目中这里还需要调用底盘控制逻辑
            current_mode_ = request->mode;

            response->success = true;
            response->message = "模式切换成功";
        }
        else
        {
            response->success = false;
            response->message = "无效的控制模式";
        }
    }
);
```
3. 客户端：导航节点请求切换模式
``` text
#include "robot_interfaces_core/srv/set_control_mode.hpp"

using SetControlMode =
    robot_interfaces_core::srv::SetControlMode;

auto client = create_client<SetControlMode>(
    "/chassis/set_control_mode"
);

// 等待服务端上线
client->wait_for_service();

// 创建请求
auto request =
    std::make_shared<SetControlMode::Request>();

request->mode = 1;

// 发送请求
client->async_send_request(request);
```

#### action
1. 假设你定义了：robot_interfaces_core/action/NavigateToPose.action
``` text
# Goal
geometry_msgs/PoseStamped target_pose
---
# Result
bool success
string message
---
# Feedback
float64 distance_remaining
float64 estimated_time_remaining
```

例如用户要求 AMR 前往仓库 A 区

2. Action Client：导航任务发起方
``` text
#include "robot_interfaces_core/action/navigate_to_pose.hpp"

using NavigateToPose =
    robot_interfaces_core::action::NavigateToPose;

auto client =
    rclcpp_action::create_client<NavigateToPose>(
        this,
        "/navigate_to_pose"
    );

// 创建目标
NavigateToPose::Goal goal;

goal.target_pose.header.frame_id = "map";
goal.target_pose.pose.position.x = 5.0;
goal.target_pose.pose.position.y = 3.0;
goal.target_pose.pose.orientation.w = 1.0;

// 发送导航目标
client->async_send_goal(goal);
```

3. Action Server：导航任务执行方
``` text
auto server =
    rclcpp_action::create_server<NavigateToPose>(
        this,
        "/navigate_to_pose",

        // 接收目标
        [](const auto &, const auto &)
        {
            return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },

        // 取消目标
        [](const auto &)
        {
            return rclcpp_action::CancelResponse::ACCEPT;
        },

        // 执行目标
        [this](const auto goal_handle)
        {
            // 实际项目中在这里执行路径规划、
            // 路径跟踪等导航逻辑。
        }
    );
```

### robot_interfaces_mission ---> srv
当前这个是mission包，我们整个项目的业务系统中，到底有哪些资源，请一一列举出来，比如充电桩，站点，门禁xxx的？这些的资源的关系又是什么？以及我发现一些队列，都有什么队列也列出来讲解一下

#### 1.资源
- 文件明确定义的资源和业务对象：站点、站点间路段、停靠点、充电桩、任务、订单、批次、交通预约。
- 从接口可以推断出的关联关系：任务占用路段、停靠点关联站点和充电桩、订单生成任务等。
- 文件没有定义的内容：门禁、电梯、自动门、输送线等设施。它们可能出现在完整 AMR 系统中，但不能据此认定你当前 Mission 包已经实现了这些资源。

![完整业务资源关系图](完整业务资源关系图.png)


#### 用一个真实业务流程理解这些资源
例如，生产系统要求：
把原料仓库的物料运输到加工区，完成后前往充电区充电。

实际流程可以是：
1. 生产系统创建订单
   
   创建 Order_001：
   - pickup_station = S001
   - dropoff_station = S002
2. Mission 系统创建任务
   
   Order_001 转换为 Mission_001，放入任务队列。
3. 任务规划
   
   查询 Station 和 Route，确定：
   
   S001 → S003 → S002
   
   检查路段是否可用。
4. 交通资源预约
   
   预约执行过程中需要使用的路段资源，避免与其他机器人发生冲突。
5. 机器人执行运输
   
   AMR 导航到 S001 取货，再导航到 S002 放货。
6. 请求充电
   
   电量不足时调用 RequestCharging.srv，指定 Charger ID，创建新的充电任务。
7. 前往 Dock 对接
   
   通过 RequestDocking.srv 请求前往对应停靠点，先到接近站点，再完成精确对接。
8. 完成充电并离站
   
   通过 RequestUndocking.srv 请求离开停靠点，按需释放充电资源。

#### 2.队列
- 订单任务队列
- 充电排队队列
- 批量订单处理
- 故障恢复重试
- 交通资源等待
- 停靠与充电等待

![Mission队列全景](队列全景.png)


### urdf 与 xacro
- URDF： 机器人模型的描述格式。
- Xacro：urdf + 实用的宏函数等


### robot_utils/math/geometry_utils.hpp
平面移动机器人（AMR）的姿态表示、偏航角（Yaw）和四元数？


### robot_utils/nodes/system_monitor_node
关于ros2中的诊断？
`机器人各个模块定期向外汇报自己的健康状况，系统通过这些汇报判断哪些模块正常、哪些模块存在警告、哪些模块出现故障。`  

假设你有一台 AMR，它在运行过程中可能遇到这些问题：
- 底盘控制器断开连接。
- 电池电压过低。
- 激光雷达停止发布数据。
- IMU 数据长时间没有更新。
- 里程计节点发生异常。
- 急停被触发。
机器人系统通常有几十个节点，每个节点只知道自己负责的那部分事情。

例如：
- 底盘驱动节点知道底盘是否连接。
- 激光雷达驱动节点知道雷达是否正常工作。
- IMU 节点知道 IMU 是否在持续发布数据。
- 电池管理模块知道当前电压。
那么问题来了：  
有没有一种统一的机制，让机器人把各个模块的健康状态汇报出来，方便我们判断整台机器人是否正常？
#### Diagnostics 和普通 ROS 2 Topic 有什么区别
`本质上仍然是建立在 ROS 2 Topic 和 Message 之上的一套诊断规范及工具`
普通 Topic：
``` text
/scan
    └── sensor_msgs/msg/LaserScan

/odom
    └── nav_msgs/msg/Odometry

/imu/data
    └── sensor_msgs/msg/Imu
```  

Diagnostics 主要传递的是:
``` text
/diagnostics
    └── diagnostic_msgs/msg/DiagnosticArray
            ├── system/chassis
            ├── system/battery
            ├── system/scan
            ├── system/imu
            └── system/odom
```

``` Bash
ros2 interface show diagnostic_msgs/msg/DiagnosticStatus   // 一个模块的诊断结果
ros2 interface show diagnostic_msgs/msg/DiagnosticArray    // 多个诊断结果的集合
ros2 interface show diagnostic_msgs/msg/KeyValue
```
#### ROS 2 Diagnostics 中的三个核心功能包
|功能包|主要职责|
|-----|-----|
|diagnostic_msgs|定义诊断消息的数据结构|
|diagnostic_updater|收集、组织并发布诊断信息|
|diagnostic_aggregator|收集多个诊断来源，对诊断信息进行分类和汇总|  

1. diagnostic_msgs：定义数据结构  
``` text
DiagnosticStatus
DiagnosticArray
KeyValue
```
2. diagnostic_updater：诊断信息的收集与发布
``` C++
diagnostic_updater::Updater diagnostics_;

diagnostics_.add(
    "system/chassis",
    [this](diagnostic_updater::DiagnosticStatusWrapper &stat)
    {
        FillDiagnosticStatus(CheckChassis(), stat);
    });
diagnostics_.add(xxxx);
diagnostics_.add(xxxx);
diagnostics_.add(xxxx);
diagnostics_.add(xxxx);
```
主要解决一个问题：
假设你有 20 个需要监控的模块，难道每一个模块都要自己手动创建 DiagnosticArray、填充 DiagnosticStatus、发布 Topic 吗？  
当然可以，但比较麻烦。
diagnostic_updater 帮你封装了这些重复工作。
你只需要：
1. 创建一个 Updater。
2. 注册需要执行的诊断任务。
3. 编写每项任务的诊断逻辑。
4. 让 Updater 执行诊断并发布。
``` text
Updater
  |
  |-- 任务1：检查底盘
  |
  |-- 任务2：检查电池
  |
  |-- 任务3：检查急停
  |
  |-- 任务4：检查雷达
  |
  |-- 任务5：检查IMU
  |
  |-- 任务6：检查里程计
  |
  v
 收集诊断结果
  |
  v
 发布 DiagnosticArray
```

3. diagnostic_aggregator：诊断信息聚合器  
/diagnostics 中可能包含几十甚至上百条诊断信息,那么，如何把它们整理得更容易查看？这就是 diagnostic_aggregator 的作用。  
diagnostic_aggregator 订阅 `/diagnostics`话题，按照配置文件中的 Analyzer 规则，把不同的诊断信息分类，最终发布 `/diagnostics_agg` 话题

#### 整体流程：
``` text
模块产生运行数据
        ↓
诊断逻辑检查运行状况
        ↓
DiagnosticStatus
        ↓
DiagnosticArray
        ↓
/diagnostics
        ↓
diagnostic_aggregator
        ↓
/diagnostics_agg
        ↓
诊断树 / 运维监控
```
#### /system/health 与 /diagnostics 的区别？
| 对比项 | `/system/health` | `/diagnostics` |
|:---|:---|:---|
| 消息类型 | 自定义 `RobotState` | `DiagnosticArray` |
| 发布者 | `SystemMonitorNode` | `Updater` |
| 内容 | 整台机器人的健康结论 | 六项详细诊断结果 |
| 状态 | OK / WARN / ERROR | OK / WARN / ERROR / STALE |
| 主要用途 | 给其他节点提供机器人的整体状态 | 设备监控、故障排查 |
| 后续消费者 | `fault_supervisor` | `diagnostic_aggregator`、监控工具 |

- /system/health：机器人现在整体怎么样  OK WARN ERROR
- /diagnostics：机器人具体哪个地方出了问题  system/battery = battery low system/imu = stale  system/chassis = connected

### robot_utils/nodes/fault_supervisor_node
状态机：
| 状态 | 含义 |
|:---|:---|
| `WAITING` | 等待健康消息或急停服务 |
| `ARMING` | 启动宽限期内，暂不触发急停 |
| `FAULT` | 检测到故障，已请求急停 |
| `RECOVERING` | 故障恢复，正在请求解除急停 |
| `CLEAR` | 当前没有需要处置的故障 |

### robot_hardware/launch/ EKF.launch.py   
把底盘驱动提供的轮式里程计和 IMU 数据融合起来，得到更稳定、更准确的机器人位姿和速度估计
#### 先理解为什么需要 EKF
底盘驱动节点可以提供两类信息：
- 轮式里程计：通过车轮运动推算机器人移动了多远、速度是多少。
- IMU 数据：通过惯性传感器获取角速度、线性加速度等信息。  

但它们各有不足：
- 轮式里程计可能因为轮胎打滑、地面不平等产生误差。
- IMU 的角速度和加速度数据会有噪声，积分后也可能产生漂移。
所以可以让 EKF 将两种传感器的信息融合起来，得到综合的运动状态估计。

``` text
                  chassis_driver_node
                          |
              +-----------+-----------+
              |                       |
              v                       v
         轮式里程计                 IMU 数据
        /wheel/odom               /imu/data
              |                       |
              +-----------+-----------+
                          |
                          v
                    ekf_filter_node
                     (EKF 融合)
                          |
                          v
                  融合后的里程计
                       /odom
                          |
              +-----------+-----------+
              |                       |
              v                       v
       odom_path_recorder_node    其他定位/导航节点
              |
              v
          /odom/path


       fake_scan_node
              |
              v
            /scan
```
### robot_hardware/launch/ros2_controll
什么是ROS2_controll?   
ROS 2 提供的一套机器人硬件控制框架，负责把上层控制器和底层电机、传感器硬件连接起来  
``` text
Nav2
 |
 | 速度指令：向前移动
 v
底盘控制器
 |
 | 计算左右车轮转速
 v
底层硬件接口
 |
 | 发送电机控制指令
 v
实际底盘电机
```  
有两个不同的工作：
- 控制器（Controller）：根据速度指令计算应该如何控制车轮。
- 硬件接口（Hardware Interface）：负责真正与底盘硬件通信，发送指令、读取反馈。
#### ros2_control 里面有哪些核心组成
![ros2_control_part](ros2_control_part.png)  
| 概念 | 职责 |
|:---|:---|
| Controller Manager | 管理控制器、硬件组件，并调度控制循环 |
| Controller | 实现具体控制逻辑，例如差速底盘控制 |
| Hardware Interface | 把 ROS 2 的控制接口连接到底层硬件 |
| Command Interface | 向硬件写入控制命令 |
| State Interface | 从硬件读取状态数据 |  

例如，差速底盘可以提供：
- 命令接口：左轮目标速度、右轮目标速度。
- 状态接口：左轮实际位置、左轮实际速度、右轮实际位置、右轮实际速度。
控制器通过这些接口工作，不需要自己关心底层究竟是串口、UDP 还是其他通信方式。

#### 如何启动launch文件？
``` Bash
source install/setup.bash
ros2 launch robot_hardware bringup.launch.py
```
### 代码中 Publisher、Subscriber 的定义顺序，不等于节点运行时数据的处理顺序 Publisher 创建出来，并不意味着它必须马上发布数据