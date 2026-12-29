#pragma once

#include <cmath>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "xju_scheduler/fleet_params.hpp"
#include "xju_scheduler/fleet_view.hpp"

namespace xju_scheduler
{
struct Pose
{
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

// 楼层和电梯口的位置，和 xju_elevator 用同一份 elevator.yaml
struct FloorTable
{
    std::vector<std::string> names;
    std::vector<double> heights;
    std::vector<Pose> elevators;
    double walk_speed = 0.4;

    int find(const std::string& name) const
    {
        for (size_t i = 0; i < names.size(); ++i)
        {
            if (names[i] == name)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    // 从这里走到电梯口大约多久 s
    double get_walk(int floor, double x, double y) const
    {
        return std::hypot(x - elevators[floor].x, y - elevators[floor].y) / walk_speed;
    }
};

inline std::vector<double> get_numbers(rclcpp::Node& node, const std::string& name, const std::vector<double>& value,
                                       size_t multiple)
{
    const auto numbers = node.declare_parameter(name, value);
    if (numbers.empty() || numbers.size() % multiple != 0)
    {
        throw std::runtime_error("Parameter " + name + " must have a multiple of " + std::to_string(multiple) +
                                 " numbers.");
    }
    return numbers;
}

inline FloorTable load_floor_table(rclcpp::Node& node)
{
    FloorTable table;
    table.walk_speed = node.declare_parameter("walk_speed", table.walk_speed);
    table.names = node.declare_parameter("floors", std::vector<std::string>{});
    if (table.names.size() < 2 || table.names.size() > static_cast<size_t>(MAX_FLOORS))
    {
        throw std::runtime_error("Parameter floors must have 2 to " + std::to_string(MAX_FLOORS) + " names.");
    }
    for (const auto& name : table.names)
    {
        table.heights.push_back(node.declare_parameter(name + ".height", 0.0));
        const auto pose = get_numbers(node, name + ".elevator_pose", {0.0, 0.0, 0.0}, 3);
        table.elevators.push_back({pose[0], pose[1], pose[2]});
    }
    return table;
}

inline LiftParams load_lift(rclcpp::Node& node, const FloorTable& table)
{
    LiftParams lift;
    lift.heights = table.heights;
    lift.speed = node.declare_parameter("lift.speed", lift.speed);
    lift.start_stop = node.declare_parameter("lift.start_stop", lift.start_stop);
    lift.robot_enter = node.declare_parameter("lift.robot_enter", lift.robot_enter);
    lift.robot_leave = node.declare_parameter("lift.robot_leave", lift.robot_leave);
    lift.robot_limit = static_cast<int>(node.declare_parameter("lift.robot_limit", lift.robot_limit));
    return lift;
}

inline RobotParams load_robot(rclcpp::Node& node)
{
    RobotParams robot;
    robot.capacity = node.declare_parameter("battery.capacity", robot.capacity);
    robot.moving_power = node.declare_parameter("battery.moving_power", robot.moving_power);
    robot.standing_power = node.declare_parameter("battery.standing_power", robot.standing_power);
    robot.charge_power = node.declare_parameter("battery.charge_power", robot.charge_power);
    robot.full_power = node.declare_parameter("battery.full_power", robot.full_power);
    robot.reserve = node.declare_parameter("battery.reserve", robot.reserve);
    robot.leave_level = node.declare_parameter("battery.leave_level", robot.leave_level);
    // 仿真的电池可以比真的快，估算的时候也要跟着快。真的机器人是 1
    const double faster = node.declare_parameter("faster", 1.0);
    for (double* power : {&robot.moving_power, &robot.standing_power, &robot.charge_power, &robot.full_power})
    {
        *power *= faster;
    }
    return robot;
}

/*
    平时每个时段等电梯要多久。wait_profile 是从零点开始、一天平均分成几段的数；学到的存在 file 里，有就用它
*/
inline WaitProfile load_profile(rclcpp::Node& node, const std::string& file)
{
    WaitProfile profile;
    const auto numbers = node.declare_parameter("wait_profile", std::vector<double>{});
    for (int i = 0; !numbers.empty() && i < WaitProfile::BINS; ++i)
    {
        profile.mean[i] = numbers[i * numbers.size() / WaitProfile::BINS];
    }
    std::ifstream input(file);
    WaitProfile saved;
    bool complete = !file.empty();
    for (double& value : saved.mean)
    {
        complete = complete && static_cast<bool>(input >> value);
    }
    return complete ? saved : profile;
}

inline void save_profile(const WaitProfile& profile, const std::string& file)
{
    std::ofstream output(file);
    for (const double value : profile.mean)
    {
        output << value << "\n";
    }
}
} // namespace xju_scheduler
