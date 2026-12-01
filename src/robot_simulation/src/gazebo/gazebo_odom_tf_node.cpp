/**
 * @file gazebo_odom_tf_node.cpp
 * @brief Gazebo里程计TF节点（仿真桥接层）。
 * 订阅 Gazebo 发布的原始里程计 → 将三维里程计投影到二维机器人底盘 → 重新发布 Odometry → 发布 odom → base_footprint TF
 * @details 所属包：`robot_simulation`；所在层次：仿真桥接层。
 */

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_simulation/core/planar_odometry.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "robot_utils/config/topic_names.hpp"

namespace topics = robot_utils::topics;

class GazeboOdomTfNode final : public rclcpp::Node
{
public:
  GazeboOdomTfNode()
      : Node("gazebo_odom_tf_node")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", topics::kGazeboOdom);
    output_topic_ = declare_parameter<std::string>("output_topic", topics::kOdom);
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    base_frame_ = declare_parameter<std::string>("base_frame", "base_footprint");

    odom_publisher_ = create_publisher<nav_msgs::msg::Odometry>(output_topic_, 10);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    odom_subscription_ =
        create_subscription<nav_msgs::msg::Odometry>(input_topic_, 10,
                                                     [this](nav_msgs::msg::Odometry::SharedPtr msg)
                                                     {
                                                       Publish(*msg);
                                                     });
  }

private:
  void Publish(const nav_msgs::msg::Odometry &input)
  {
    const auto odom =
        robot_simulation::ProjectOdometryToPlanarFootprint(input, odom_frame_, base_frame_);
    odom_publisher_->publish(odom);

    geometry_msgs::msg::TransformStamped transform;
    transform.header = odom.header;
    transform.child_frame_id = base_frame_;
    transform.transform.translation.x = odom.pose.pose.position.x;
    transform.transform.translation.y = odom.pose.pose.position.y;
    transform.transform.translation.z = odom.pose.pose.position.z;
    transform.transform.rotation = odom.pose.pose.orientation;
    tf_broadcaster_->sendTransform(transform);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string odom_frame_;
  std::string base_frame_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscription_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GazeboOdomTfNode>());
  rclcpp::shutdown();
  return 0;
}
