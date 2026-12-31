#pragma once

#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "xju_elevator/doorway_monitor.hpp"
#include "xju_elevator/geometry_2d.hpp"
#include "xju_elevator/spoken_floor.hpp"

namespace xju_elevator
{
struct Floor
{
    std::string name;
    std::string say;       // 名字怎么念，比如 F5 念“五楼”
    std::string map;       // 地图文件名
    double height = 0.0;   // 地面高度 m，以最低一层为 0
    Pose2D elevator;       // 电梯坐标系在这一层地图里的位姿：轿厢中心，x 轴朝门外
    std::string tag_frame; // 正对电梯门的楼层标签，没有就留空
    // 下面几个是停车的位姿，用这一层的地图坐标
    std::vector<Pose2D> waiting; // 候梯点，从前往后找第一个没有人的
    Pose2D look;                 // 门的正前方，看轿厢里有没有位置
    Pose2D panel;                // 用机械臂按呼梯键时停在哪里
    std::vector<Pose2D> beside;  // 门边，用机械臂时在这里等，从前往后找第一个没有人的
    Pose2D exit;                 // 出电梯以后先停到哪里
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

// 一串位姿 [x1, y1, yaw1, x2, y2, yaw2, ...]
inline std::vector<Pose2D> get_poses_parameter(rclcpp::Node& node, const std::string& name,
                                               const std::vector<Pose2D>& default_value)
{
    std::vector<double> flat;
    for (const auto& pose : default_value)
    {
        flat.insert(flat.end(), {pose.x, pose.y, pose.yaw});
    }
    const auto value = node.declare_parameter(name, flat);
    if (value.empty() || value.size() % 3 != 0)
    {
        throw std::runtime_error("Parameter " + name + " must be [x1, y1, yaw1, x2, y2, yaw2, ...].");
    }
    std::vector<Pose2D> poses;
    for (size_t i = 0; i < value.size(); i += 3)
    {
        poses.push_back({value[i], value[i + 1], value[i + 2]});
    }
    return poses;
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
    size.body_center = node.declare_parameter("body_center", size.body_center);
    size.body_radius = node.declare_parameter("body_radius", size.body_radius);
    return size;
}

// 楼层表，几个节点共用同一份参数。停车的位姿默认按电梯坐标系里的偏移算，各层一样，也可以给某一层单独指定
inline std::vector<Floor> load_floors(rclcpp::Node& node)
{
    const auto names = node.declare_parameter("floors", std::vector<std::string>{});
    if (names.empty())
    {
        throw std::runtime_error("Parameter floors is empty.");
    }
    const auto waiting = get_poses_parameter(node, "waiting_offsets", {{2.2, 0.9, -2.57}, {2.2, -0.9, 2.57}});
    const Pose2D look = get_pose_parameter(node, "look_offset", {2.0, 0.0, 3.1416});
    const auto beside = get_poses_parameter(node, "beside_offsets", {{1.9, 0.45, -2.70}, {1.9, -0.45, 2.70}});
    const Pose2D panel = get_pose_parameter(node, "panel_offset", {1.75, 0.35, 3.1416});
    const Pose2D exit = get_pose_parameter(node, "exit_offset", {2.4, 0.0, 0.0});
    std::vector<Floor> floors;
    for (const auto& name : names)
    {
        Floor floor;
        floor.name = name;
        floor.say = node.declare_parameter(name + ".say", get_spoken_floor(name));
        floor.map = node.declare_parameter(name + ".map", "");
        floor.height = node.declare_parameter(name + ".height", 0.0);
        floor.tag_frame = node.declare_parameter(name + ".tag_frame", "");
        floor.elevator = get_pose_parameter(node, name + ".elevator_pose", {0.0, 0.0, 0.0});
        const auto load = [&](const std::string& key, const Pose2D& offset)
        {
            const Pose2D pose = compose(floor.elevator, offset);
            return get_pose_parameter(node, name + "." + key, {pose.x, pose.y, pose.yaw});
        };
        const auto load_all = [&](const std::string& key, const std::vector<Pose2D>& offsets)
        {
            std::vector<Pose2D> poses;
            for (const auto& offset : offsets)
            {
                poses.push_back(compose(floor.elevator, offset));
            }
            return get_poses_parameter(node, name + "." + key, poses);
        };
        floor.waiting = load_all("waiting_poses", waiting);
        floor.look = load("look_pose", look);
        floor.beside = load_all("beside_poses", beside);
        floor.panel = load("panel_pose", panel);
        floor.exit = load("exit_pose", exit);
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
