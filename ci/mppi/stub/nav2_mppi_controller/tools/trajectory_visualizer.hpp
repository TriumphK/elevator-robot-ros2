#pragma once
#include <memory>
#include <string>
#include <xtensor/xtensor.hpp>
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "nav2_mppi_controller/tools/parameters_handler.hpp"
#include "nav2_mppi_controller/tools/utils.hpp"
#include "nav2_mppi_controller/models/trajectories.hpp"
namespace mppi
{
class TrajectoryVisualizer
{
public:
  void on_configure(rclcpp_lifecycle::LifecycleNode::WeakPtr, const std::string&, const std::string&, ParametersHandler*) {}
  void on_cleanup() {}
  void on_activate() {}
  void on_deactivate() {}
  void add(const xt::xtensor<float, 2>&, const std::string&, const builtin_interfaces::msg::Time&) {}
  void add(const models::Trajectories&, const std::string&) {}
  void visualize(const nav_msgs::msg::Path&) {}
  void reset() {}
};
}
