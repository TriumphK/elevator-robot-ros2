#pragma once
#include <memory>
#include <string>
#include <vector>
#include "geometry_msgs/msg/point.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_costmap_2d/footprint.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
namespace nav2_costmap_2d
{
class Costmap2DROS
{
public:
  LayeredCostmap* layered = nullptr; std::string global = "odom"; geometry_msgs::msg::PoseStamped pose;
  Costmap2D* getCostmap() { return layered->getCostmap(); }
  LayeredCostmap* getLayeredCostmap() { return layered; }
  bool getUseRadius() { return false; }
  std::vector<geometry_msgs::msg::Point> getRobotFootprint() { return layered->getFootprint(); }
  std::string getBaseFrameID() { return "base_link"; }
  std::string getGlobalFrameID() { return global; }
  double getTransformTolerance() const { return 0.5; }
  double getRobotRadius() { return 0.1; }
  bool getRobotPose(geometry_msgs::msg::PoseStamped& p) { p = pose; return true; }
};
}
