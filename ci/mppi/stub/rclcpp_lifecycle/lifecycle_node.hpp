#pragma once
#include "rclcpp/rclcpp.hpp"
namespace rclcpp_lifecycle { class LifecycleNode : public rclcpp::Node { public: using SharedPtr = std::shared_ptr<LifecycleNode>; using WeakPtr = std::weak_ptr<LifecycleNode>; using rclcpp::Node::Node; }; struct State {}; }
