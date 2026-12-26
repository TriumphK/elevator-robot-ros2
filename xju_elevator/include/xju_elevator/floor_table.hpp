#pragma once

#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "xju_elevator/doorway_monitor.hpp"
#include "xju_elevator/geometry_2d.hpp"

namespace xju_elevator
{
struct Floor
{
    std::string name;
    std::string map;          // 地图文件名
    double height = 0.0;      // 地面高度 m，以最低一层为 0
    Pose2D elevator;          // 电梯坐标系在这一层地图里的位姿：轿厢中心，x 轴朝门外
    Pose2D waiting;           // 候梯点，这一层地图里的位姿
    Pose2D exit;              // 出电梯以后先停到哪里
    std::string tag_frame;    // 正对电梯门的楼层标签，没有就留空
};

inline Pose2D get_pose_parameter(rclcpp::Node& node, const std::string& name, const std::vector<double>& default_value)
{
    const auto value = node.declare_parameter(name, default_value);
    if (value.size() != 3)
    {
        throw std::runtime_error("Parameter " + name + " must be [x, y, yaw].");
    }
    return {value[0], value[1], value[2]};
}

inline ElevatorSize load_elevator_size(rclcpp::Node& node)
{
    ElevatorSize size;
    size.cabin_length = node.declare_parameter("cabin_length", size.cabin_length);
    size.cabin_width = node.declare_parameter("cabin_width", size.cabin_width);
    size.door_width = node.declare_parameter("door_width", size.door_width);
    size.door_inner = node.declare_parameter("door_inner", size.door_inner);
    size.door_outer = node.declare_parameter("door_outer", size.door_outer);
    size.cabin_door = node.declare_parameter("cabin_door", size.cabin_door);
    size.hall_door = node.declare_parameter("hall_door", size.hall_door);
    size.robot_radius = node.declare_parameter("robot_radius", size.robot_radius);
    size.robot_width = node.declare_parameter("robot_width", size.robot_width);
    return size;
}

// 楼层表，几个节点共用同一份参数。候梯点和出梯点默认按电梯坐标系里的偏移算，也可以给某一层单独指定
inline std::vector<Floor> load_floors(rclcpp::Node& node)
{
    const auto names = node.declare_parameter("floors", std::vector<std::string>{});
    if (names.empty())
    {
        throw std::runtime_error("Parameter floors is empty.");
    }
    const Pose2D waiting = get_pose_parameter(node, "waiting_offset", {2.2, 0.9, -2.57});
    const Pose2D exit = get_pose_parameter(node, "exit_offset", {2.4, 0.0, 0.0});
    std::vector<Floor> floors;
    for (const auto& name : names)
    {
        Floor floor;
        floor.name = name;
        floor.map = node.declare_parameter(name + ".map", "");
        floor.height = node.declare_parameter(name + ".height", 0.0);
        floor.tag_frame = node.declare_parameter(name + ".tag_frame", "");
        floor.elevator = get_pose_parameter(node, name + ".elevator_pose", {0.0, 0.0, 0.0});
        const Pose2D w = compose(floor.elevator, waiting);
        const Pose2D e = compose(floor.elevator, exit);
        floor.waiting = get_pose_parameter(node, name + ".waiting_pose", {w.x, w.y, w.yaw});
        floor.exit = get_pose_parameter(node, name + ".exit_pose", {e.x, e.y, e.yaw});
        floors.push_back(floor);
    }
    return floors;
}

// 找不到返回 -1
inline int find_floor(const std::vector<Floor>& floors, const std::string& name)
{
    for (size_t i = 0; i < floors.size(); ++i)
    {
        if (floors[i].name == name)
        {
            return static_cast<int>(i);
        }
    }
    return -1;
}
} // namespace xju_elevator
