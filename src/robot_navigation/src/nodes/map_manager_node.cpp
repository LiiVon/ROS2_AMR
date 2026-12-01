/**
 * @file map_manager_node.cpp
 * @brief 真正对外提供服务的地图管理节点。
 * 主要负责管理地图和区域相关信息，并提供 ROS2 接口
 * @details 所属包：`robot_navigation`；所在层次：节点入口层。
 */

#include <chrono>
#include <filesystem>
#include <memory>
#include <sstream>
#include <string>
#include <type_traits>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "robot_interfaces_navigation/msg/map_zone.hpp"
#include "robot_interfaces_core/msg/robot_state.hpp"
#include "robot_interfaces_navigation/srv/evaluate_map_position.hpp"
#include "robot_interfaces_navigation/srv/list_map_zones.hpp"
#include "robot_interfaces_navigation/srv/list_maps.hpp"
#include "robot_interfaces_navigation/srv/set_active_map.hpp"
#include "robot_navigation/model/map_catalog.hpp"
#include "robot_navigation/model/zone_catalog.hpp"
#include "std_msgs/msg/string.hpp"

#include "robot_utils/config/topic_names.hpp"
#include "robot_utils/config/service_names.hpp"

namespace topics = robot_utils::topics;
namespace services = robot_utils::services;

using namespace std::chrono_literals;

class MapManagerNode final : public rclcpp::Node
{
public:
  MapManagerNode()
      : Node("map_manager_node")
  {
    const auto default_maps_dir =
        std::filesystem::path(ament_index_cpp::get_package_share_directory("robot_navigation")) /
        "maps";
    const auto default_zones_file =
        std::filesystem::path(ament_index_cpp::get_package_share_directory("robot_navigation")) /
        "config" / "map_zones.yaml";
    maps_directory_ = declare_parameter<std::string>("maps_directory", default_maps_dir.string());
    zones_file_ = declare_parameter<std::string>("zones_file", default_zones_file.string());
    active_map_ = declare_parameter<std::string>("active_map", "indoor_room");
    publish_period_ms_ = declare_parameter<int>("publish_period_ms", 1000);
    default_speed_limit_mps_ = declare_parameter<double>("default_speed_limit_mps", 0.6);

    catalog_ = std::make_unique<robot_navigation::MapCatalog>(maps_directory_);
    zone_catalog_ = std::make_unique<robot_navigation::ZoneCatalog>(zones_file_);

    // 对外提供 ROS2 话题和服务接口
    state_publisher_ =
        create_publisher<robot_interfaces_core::msg::RobotState>(topics::kNavigationMapState, 10);
    catalog_publisher_ = create_publisher<std_msgs::msg::String>(topics::kNavigationMapCatalog, 10);
    zones_publisher_ = create_publisher<std_msgs::msg::String>(topics::kNavigationMapZones, 10);

    // 查询系统有哪些可用地图
    list_maps_service_ = create_service<robot_interfaces_navigation::srv::ListMaps>(
        services::kNavigationListMaps,
        [this](const std::shared_ptr<robot_interfaces_navigation::srv::ListMaps::Request>,
               std::shared_ptr<robot_interfaces_navigation::srv::ListMaps::Response> response)
        {
          HandleListMaps(response);
        });

    // 设置当前活动地图
    set_active_map_service_ = create_service<robot_interfaces_navigation::srv::SetActiveMap>(
        services::kNavigationSetActiveMap,
        [this](
            const std::shared_ptr<robot_interfaces_navigation::srv::SetActiveMap::Request> request,
            std::shared_ptr<robot_interfaces_navigation::srv::SetActiveMap::Response> response)
        {
          HandleSetActiveMap(request->name, response);
        });

    // 查询地图上有哪些区域
    list_zones_service_ = create_service<robot_interfaces_navigation::srv::ListMapZones>(
        services::kNavigationListMapZones,
        [this](
            const std::shared_ptr<robot_interfaces_navigation::srv::ListMapZones::Request> request,
            std::shared_ptr<robot_interfaces_navigation::srv::ListMapZones::Response> response)
        {
          HandleListMapZones(request, response);
        });
        
    // 查询某个点在地图上是否允许通行
    evaluate_position_service_ = create_service<
        robot_interfaces_navigation::srv::EvaluateMapPosition>(
        services::kNavigationEvaluatePosition,
        [this](const std::shared_ptr<robot_interfaces_navigation::srv::EvaluateMapPosition::Request>
                   request,
               std::shared_ptr<robot_interfaces_navigation::srv::EvaluateMapPosition::Response>
                   response)
        {
          HandleEvaluateMapPosition(request, response);
        });
    timer_ = create_wall_timer(std::chrono::milliseconds(std::max(200, publish_period_ms_)),
                               [this]()
                               {
                                 PublishState();
                               });
  }

private:
  std::vector<robot_navigation::MapInfo> Maps() const
  {
    return catalog_->Scan();
  }

  template <typename ResponseT> void HandleListMaps(std::shared_ptr<ResponseT> response) const
  {
    const auto maps = Maps();
    response->success = !maps.empty();
    response->message = maps.empty() ? "no valid maps found" : "ok";
    response->active_map = active_map_;
    for (const auto &map : maps)
    {
      response->names.push_back(map.name);
      response->paths.push_back(map.yaml_path.string());
    }
  }

  template <typename ResponseT>
  void HandleSetActiveMap(const std::string &name, std::shared_ptr<ResponseT> response)
  {
    const auto map = catalog_->FindByName(name);
    if (!map.has_value())
    {
      response->success = false;
      response->active_map = active_map_;
      response->message = "map not found or invalid: " + name;
      return;
    }
    active_map_ = map->name;
    response->success = true;
    response->active_map = active_map_;
    response->map_path = map->yaml_path.string();
    response->message = "active map set to " + active_map_;
    PublishState();
  }

  template <typename RequestT, typename ResponseT>
  void HandleListMapZones(const std::shared_ptr<RequestT> request,
                          std::shared_ptr<ResponseT> response) const
  {
    try
    {
      const auto map_name = request->map_name.empty() ? active_map_ : request->map_name;
      const auto zones = zone_catalog_->ForMap(map_name, request->include_disabled);
      response->success = true;
      response->message = "loaded " + std::to_string(zones.size()) + " zone(s)";
      for (const auto &zone : zones)
      {
        using ZoneMessageT = typename std::decay_t<decltype(response->zones)>::value_type;
        response->zones.push_back(ToZoneMessage<ZoneMessageT>(zone));
      }
    }
    catch (const std::exception &error)
    {
      response->success = false;
      response->message = error.what();
    }
  }

  template <typename RequestT, typename ResponseT>
  void HandleEvaluateMapPosition(const std::shared_ptr<RequestT> request,
                                 std::shared_ptr<ResponseT> response) const
  {
    try
    {
      const auto map_name = request->map_name.empty() ? active_map_ : request->map_name;
      const auto evaluation = zone_catalog_->EvaluatePoint(
          map_name, request->point.x, request->point.y, default_speed_limit_mps_);
      response->success = evaluation.config_valid;
      response->message = evaluation.message;
      response->allowed = evaluation.allowed;
      response->speed_limit_mps = evaluation.speed_limit_mps;
      for (const auto &zone : evaluation.matched_zones)
      {
        response->matched_zone_ids.push_back(zone.zone_id);
        response->matched_zone_types.push_back(zone.type);
      }
    }
    catch (const std::exception &error)
    {
      response->success = false;
      response->message = error.what();
      response->allowed = false;
      response->speed_limit_mps = 0.0;
    }
  }

  void PublishState()
  {
    const auto maps = Maps();
    const auto active = catalog_->FindByName(active_map_);
    const auto zones_status = BuildZonesText();

    robot_interfaces_core::msg::RobotState state;
    state.header.stamp = now();
    state.previous_state = previous_state_;
    state.active_goal_id = "";
    state.recoverable = true;
    if (maps.empty())
    {
      state.state = "ERROR";
      state.message = "no valid maps found in " + maps_directory_;
      state.recoverable = false;
    }
    else if (!active.has_value())
    {
      state.state = "WARN";
      state.message = "active map is not valid: " + active_map_;
    }
    else
    {
      state.state = "OK";
      state.message = "active_map=" + active_map_ + ", maps=" + std::to_string(maps.size());
    }
    previous_state_ = state.state;
    state_publisher_->publish(state);

    std_msgs::msg::String catalog_msg;
    catalog_msg.data = BuildCatalogText(maps);
    catalog_publisher_->publish(catalog_msg);

    std_msgs::msg::String zones_msg;
    zones_msg.data = zones_status;
    zones_publisher_->publish(zones_msg);
  }

  std::string BuildCatalogText(const std::vector<robot_navigation::MapInfo> &maps) const
  {
    std::ostringstream out;
    out << "active_map=" << active_map_ << "\n";
    for (const auto &map : maps)
    {
      out << map.name << " " << map.yaml_path.string() << "\n";
    }
    return out.str();
  }

  template <typename ZoneMessageT>
  ZoneMessageT ToZoneMessage(const robot_navigation::MapZone &zone) const
  {
    ZoneMessageT message;
    message.zone_id = zone.zone_id;
    message.map_name = zone.map_name;
    message.type = zone.type;
    message.frame_id = zone.frame_id;
    message.enabled = zone.enabled;
    message.speed_limit_mps = zone.speed_limit_mps;
    message.polygon_x = zone.polygon_x;
    message.polygon_y = zone.polygon_y;
    message.rule = zone.rule;
    return message;
  }

  std::string BuildZonesText() const
  {
    std::ostringstream out;
    out << "zones_file=" << zones_file_ << "\n";
    try
    {
      const auto zones = zone_catalog_->Load(true);
      for (const auto &zone : zones)
      {
        out << zone.map_name << " " << zone.zone_id << " " << zone.type
            << " enabled=" << (zone.enabled ? "true" : "false")
            << " speed_limit_mps=" << zone.speed_limit_mps << "\n";
      }
    }
    catch (const std::exception &error)
    {
      out << "error=" << error.what() << "\n";
    }
    return out.str();
  }

  std::string maps_directory_;
  std::string zones_file_;
  std::string active_map_;
  std::string previous_state_ = "UNKNOWN";
  int publish_period_ms_ = 1000;
  double default_speed_limit_mps_ = 0.6;
  std::unique_ptr<robot_navigation::MapCatalog> catalog_;
  std::unique_ptr<robot_navigation::ZoneCatalog> zone_catalog_;
  rclcpp::Publisher<robot_interfaces_core::msg::RobotState>::SharedPtr state_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr catalog_publisher_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr zones_publisher_;
  rclcpp::Service<robot_interfaces_navigation::srv::ListMaps>::SharedPtr list_maps_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::SetActiveMap>::SharedPtr
      set_active_map_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::ListMapZones>::SharedPtr list_zones_service_;
  rclcpp::Service<robot_interfaces_navigation::srv::EvaluateMapPosition>::SharedPtr
      evaluate_position_service_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapManagerNode>());
  rclcpp::shutdown();
  return 0;
}
