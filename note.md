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