/**
 * @file tracking_math.hpp
 * @brief 跟踪数学（纯算法层）。
 * 假设机器人要沿着一条参考路径行驶,控制器需要不断回答几个问题:
 * 机器人当前相对于路径偏左还是偏右？偏了多少？
参考路径上的某个目标点是在机器人前方还是后方？
机器人当前是否已经到达路径终点？
两个方向角之间的差值应该如何表示？
 * @details 所属包：`robot_path_tracking`；所在层次：纯算法层。
 */

#pragma once 

#include <algorithm>
#include <cstddef>
#include <cmath>

namespace robot_path_tracking
{

  /**
   * @brief 将角度限制在合理范围内
   * @param angle 数值参数
   * @return 计算结果（数值）。
   */
  inline double NormalizeAngle(double angle)
  {
    while (angle > M_PI)
      angle -= 2.0 * M_PI;
    while (angle < -M_PI)
      angle += 2.0 * M_PI;
    return angle;
  }

  /**
   * @brief 计算机器人相对路径的横向偏差
   * @param path_x 数值参数
   * @param path_y 数值参数
   * @param path_yaw 数值参数
   * @param robot_x 数值参数
   * @param robot_y 数值参数
   * @return 计算结果（数值）。
   */
  inline double SignedLateralError(const double path_x, const double path_y, const double path_yaw,
                                   const double robot_x, const double robot_y)
  {
    const double dx = path_x - robot_x;
    const double dy = path_y - robot_y;
    return std::sin(path_yaw) * dx - std::cos(path_yaw) * dy;
  }

  /**
   * @brief 计算目标点在机器人前进方向上的投影
   * @param robot_yaw 数值参数
   * @param dx 数值参数
   * @param dy 数值参数
   * @return 计算结果（数值）。
   */
  inline double ForwardProjection(const double robot_yaw, const double dx, const double dy)
  {
    return std::cos(robot_yaw) * dx + std::sin(robot_yaw) * dy;
  }

  /**
   * @brief 判断机器人是否到达最后一个路径点
   * @param nearest_index 索引
   * @param path_size 数量/尺寸
   * @param distance_to_goal 数值参数
   * @param goal_tolerance 数值参数
   * @return 满足条件返回 true，否则返回 false。
   */
  inline bool IsFinalWaypointReached(const int nearest_index, const std::size_t path_size,
                                     const double distance_to_goal, const double goal_tolerance)
  {
    return path_size > 0 && nearest_index == static_cast<int>(path_size - 1) &&
           distance_to_goal <= std::max(0.0, goal_tolerance);
  }

}  // namespace robot_path_tracking
