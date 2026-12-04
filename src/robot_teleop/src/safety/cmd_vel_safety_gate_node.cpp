/**
 * @file cmd_vel_safety_gate_node.cpp
 * @brief 速度指令安全闸门节点（安全逻辑层）。
 * cmd_vel_safety.hpp 负责思考，cmd_vel_safety_gate_node.cpp 负责收集信息、执行决策和发布结果
 * @details 所属包：`robot_teleop`；所在层次：安全逻辑层。
 */

#include <chrono>
#include <memory>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces_navigation/msg/safety_state.hpp"
#include "robot_interfaces_core/srv/set_control_mode.hpp"
#include "robot_teleop/safety/cmd_vel_safety.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/set_bool.hpp"

#include "robot_utils/config/topic_names.hpp"
#include "robot_utils/config/service_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;

using namespace std::chrono_literals;

class CmdVelSafetyGateNode final : public rclcpp::Node
{
public:
  CmdVelSafetyGateNode()
      : Node("cmd_vel_safety_gate_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", topics::kCmdVelMuxed);
    active_source_hint_ = declare_parameter<std::string>("default_source", "twist_mux");
    watchdog_timeout_ms_ = declare_parameter<int>("watchdog_timeout_ms", 500);
    dynamic_angular_limit_radps_ = declare_parameter<double>("dynamic_angular_limit_radps", 0.6);
    takeover_timeout_ms_ = declare_parameter<int>("takeover_timeout_ms", 500);
    if (watchdog_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "watchdog_timeout_ms must be > 0, using 500");
      watchdog_timeout_ms_ = 500;
    }
    if (takeover_timeout_ms_ <= 0)
    {
      RCLCPP_WARN(get_logger(), "takeover_timeout_ms must be > 0, using 500");
      takeover_timeout_ms_ = 500;
    }

    // 发布最终速度指令
    cmd_publisher_ = create_publisher<geometry_msgs::msg::Twist>(topics::kCmdVel, 10);

    //  发布急停状态、接管状态
    active_publisher_ = create_publisher<std_msgs::msg::String>(topics::kTeleopActiveSource, 10);
    estop_state_publisher_ =
        create_publisher<std_msgs::msg::Bool>(topics::kSystemEmergencyStop, 10);
    takeover_state_publisher_ = create_publisher<std_msgs::msg::Bool>(topics::kTeleopTakeover, 10);
    takeover_lock_publisher_ =
        create_publisher<std_msgs::msg::Bool>(topics::kTeleopTakeoverLock, 10);

    // 订阅仲裁后的速度指令 订阅人工接管状态
    cmd_subscription_ = create_subscription<geometry_msgs::msg::Twist>(
        input_topic_, 10,
        [this](geometry_msgs::msg::Twist::SharedPtr msg)
        {
          last_twist_ = *msg;
          last_stamp_ = now();
          received_ = true;
        });
    // 订阅人工接管状态
    takeover_subscription_ =
        create_subscription<std_msgs::msg::Bool>(topics::kTeleopManualState, 10,
                                                 [this](std_msgs::msg::Bool::SharedPtr msg)
                                                 {
                                                   manual_takeover_ = msg->data;
                                                   manual_takeover_stamp_ = now();
                                                   manual_takeover_received_ = true;
                                                 });
    // 订阅导航安全状态
    safety_subscription_ = create_subscription<robot_interfaces_navigation::msg::SafetyState>(
        topics::kNavigationSafetyState, 10,
        [this](robot_interfaces_navigation::msg::SafetyState::SharedPtr msg)
        {
          runtime_safety_stop_ = msg->safety_stop;
          dynamic_speed_limit_mps_ = msg->effective_speed_limit_mps;
        });

    // 创建急停和来源标记服务
    set_source_service_ = create_service<robot_interfaces_core::srv::SetControlMode>(
        services::kTeleopSetSource,
        [this](const std::shared_ptr<robot_interfaces_core::srv::SetControlMode::Request> request,
               std::shared_ptr<robot_interfaces_core::srv::SetControlMode::Response> response)
        {
          SetSourceHint(request, response);
        });
    enable_estop_service_ = create_service<std_srvs::srv::SetBool>(
        services::kTeleopEnableEmergencyStop,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
          SetEmergencyStop(request, response, true);
        });
    clear_estop_service_ = create_service<std_srvs::srv::SetBool>(
        services::kTeleopClearEmergencyStop,
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
               std::shared_ptr<std_srvs::srv::SetBool::Response> response)
        {
          SetEmergencyStop(request, response, false);
        });

    last_stamp_ = now();
    timer_ = create_wall_timer(50ms,
                               [this]()
                               {
                                 Tick();
                               });
  }

private:
  template <typename RequestT, typename ResponseT>
  void SetSourceHint(const std::shared_ptr<RequestT> &request,
                     const std::shared_ptr<ResponseT> &response)
  {
    if (request->mode != "nav2" && request->mode != "tracking" && request->mode != "teleop" &&
        request->mode != "twist_mux")
    {
      response->success = false;
      response->message = "unknown cmd source: " + request->mode;
      return;
    }
    active_source_hint_ = request->mode;
    response->success = true;
    response->message = "cmd source hint set to " + active_source_hint_ +
                        "; twist_mux still arbitrates by priority";
  }

  void SetEmergencyStop(const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
                        std::shared_ptr<std_srvs::srv::SetBool::Response> response,
                        const bool target_state)
  {
    // 置位与解除严格分离：两个服务只接受 data=true，
    // 避免 enable 服务传 false 变成“隐藏解锁通道”。
    if (!request->data)
    {
      response->success = false;
      response->message =
          std::string(target_state ? "enable" : "clear") + " service requires data=true; use " +
          (target_state ? "/teleop/clear_emergency_stop" : "/teleop/enable_emergency_stop") +
          " instead";
      return;
    }
    const bool changed = emergency_stop_ != target_state;
    emergency_stop_ = target_state;
    response->success = true;
    response->message =
        target_state ? "emergency stop active"
                     : (changed ? "emergency stop cleared" : "emergency stop already cleared");
  }

  bool WatchdogExpired() const
  {
    if (!received_)
    {
      return true;
    }
    const auto age_ms = (now() - last_stamp_).nanoseconds() / 1000000;
    return age_ms > watchdog_timeout_ms_;
  }

  // 接管状态同样要看新鲜度：virtual_rc 异常退出后若继续心跳 takeover_lock，
  // twist_mux 会永久压制 nav2/tracking（BUG-05 的回归路径）。
  bool ManualTakeoverActive() const
  {
    if (!manual_takeover_received_ || !manual_takeover_)
    {
      return false;
    }
    const auto age_ms = (now() - manual_takeover_stamp_).nanoseconds() / 1000000;
    return age_ms <= takeover_timeout_ms_;
  }

  void PublishState()
  {
    const bool takeover_active = ManualTakeoverActive();
    std_msgs::msg::String active_msg;
    const std::string state_hint =
        active_source_hint_ == "twist_mux" ? "twist_mux" : "twist_mux:" + active_source_hint_;
    active_msg.data = robot_teleop::DescribeCommandState(emergency_stop_, runtime_safety_stop_,
                                                         takeover_active, state_hint);
    active_publisher_->publish(active_msg);

    std_msgs::msg::Bool estop_msg;
    estop_msg.data = emergency_stop_;
    estop_state_publisher_->publish(estop_msg);

    std_msgs::msg::Bool takeover_msg;
    takeover_msg.data = takeover_active;
    takeover_state_publisher_->publish(takeover_msg);
    takeover_lock_publisher_->publish(takeover_msg);
  }

  void Tick()
  {
    //  发布当前指令来源  发布急停状态  发布人工接管状态
    PublishState();

    // 组装安全检查请求
    robot_teleop::CmdVelSafetyGateRequest gate_request;
    gate_request.input_twist = received_ ? last_twist_ : robot_teleop::MakeZeroTwist();
    gate_request.emergency_stop = emergency_stop_;
    gate_request.runtime_safety_stop = runtime_safety_stop_;
    gate_request.input_available = received_;
    gate_request.input_fresh = !WatchdogExpired();
    gate_request.dynamic_speed_limit_mps = dynamic_speed_limit_mps_;
    gate_request.dynamic_angular_limit_radps = dynamic_angular_limit_radps_;
    const auto gate_decision = robot_teleop::EvaluateCmdVelSafetyGate(gate_request);

    // 得到安全决策
    if (gate_decision.stop_reason == robot_teleop::CmdVelStopReason::kInputUnavailable)
    {
      if (!input_unavailable_warned_)
      {
        RCLCPP_WARN(get_logger(), "no muxed cmd_vel received on '%s'; publishing zero twist",
                    input_topic_.c_str());
        input_unavailable_warned_ = true;
      }
      else
      {
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000,
                              "no muxed cmd_vel received on '%s'; publishing zero twist",
                              input_topic_.c_str());
      }
    }
    else
    {
      input_unavailable_warned_ = false;
    }
    if (gate_decision.stop_reason == robot_teleop::CmdVelStopReason::kInputStale)
    {
      if (!input_stale_warned_)
      {
        RCLCPP_WARN(get_logger(), "muxed cmd_vel on '%s' watchdog expired; publishing zero twist",
                    input_topic_.c_str());
        input_stale_warned_ = true;
      }
      else
      {
        RCLCPP_DEBUG_THROTTLE(get_logger(), *get_clock(), 2000,
                              "muxed cmd_vel on '%s' watchdog expired; publishing zero twist",
                              input_topic_.c_str());
      }
    }
    else
    {
      input_stale_warned_ = false;
    }
    // 发布最终 Twist
    cmd_publisher_->publish(gate_decision.output_twist);
  }

  std::string input_topic_;
  std::string active_source_hint_;
  int watchdog_timeout_ms_;
  int takeover_timeout_ms_;
  bool emergency_stop_ = false;
  bool manual_takeover_ = false;
  bool manual_takeover_received_ = false;
  bool runtime_safety_stop_ = false;
  bool received_ = false;
  bool input_unavailable_warned_ = false;
  bool input_stale_warned_ = false;
  double dynamic_speed_limit_mps_ = 0.0;
  double dynamic_angular_limit_radps_ = 0.6;
  rclcpp::Time last_stamp_;
  rclcpp::Time manual_takeover_stamp_;
  geometry_msgs::msg::Twist last_twist_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_subscription_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr takeover_subscription_;
  rclcpp::Subscription<robot_interfaces_navigation::msg::SafetyState>::SharedPtr
      safety_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr active_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr estop_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr takeover_state_publisher_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr takeover_lock_publisher_;
  rclcpp::Service<robot_interfaces_core::srv::SetControlMode>::SharedPtr set_source_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr enable_estop_service_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr clear_estop_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelSafetyGateNode>());
  rclcpp::shutdown();
  return 0;
}
