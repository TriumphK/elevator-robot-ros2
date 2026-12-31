#pragma once
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "nav2_util/node_utils.hpp"
namespace nav2_util { class LifecycleNode : public rclcpp_lifecycle::LifecycleNode { public: explicit LifecycleNode(const std::string& n, const std::string& = "", const rclcpp::NodeOptions& o = rclcpp::NodeOptions()): rclcpp_lifecycle::LifecycleNode(n, o) {} }; }
