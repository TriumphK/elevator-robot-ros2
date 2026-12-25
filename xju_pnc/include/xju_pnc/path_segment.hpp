#pragma once

#include <cmath>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace xju_pnc
{
/*
    跟线时这一次最远能发到路径上的哪个点，返回序号
    ---Nav2
   只看机器人和终点的距离、朝向来判断有没有到达。闭合的路径、绕好几圈的路径，中途就会经过终点附近，整条发出去会提前结束
    ---所以从后往前找终点：除了终点前面 gap 米，路径上没有别的地方离它不到 near_distance 米、朝向又差不多
    ---poses 从 start 开始至少要有两个点；robot 是机器人现在的位姿，它不一定正好在 start 上
*/
inline size_t segment_end(const std::vector<geometry_msgs::msg::PoseStamped>& poses, size_t start,
                          const geometry_msgs::msg::Pose& robot, double near_distance = 0.3, double near_angle = 0.3,
                          double gap = 1.0)
{
    std::vector<double> length(poses.size(), 0.0);
    std::vector<double> yaw(poses.size(), 0.0);
    for (size_t i = start; i < poses.size(); ++i)
    {
        yaw[i] = tf2::getYaw(poses[i].pose.orientation);
        if (i > start)
        {
            length[i] = length[i - 1] + std::hypot(poses[i].pose.position.x - poses[i - 1].pose.position.x,
                                                   poses[i].pose.position.y - poses[i - 1].pose.position.y);
        }
    }
    const double robot_yaw = tf2::getYaw(robot.orientation);
    auto is_near = [&](const geometry_msgs::msg::Point& point, double angle, size_t end)
    {
        const auto& target = poses[end].pose.position;
        return std::hypot(point.x - target.x, point.y - target.y) < near_distance &&
               std::abs(std::remainder(angle - yaw[end], 2.0 * M_PI)) < near_angle;
    };

    for (size_t end = poses.size() - 1; end > start + 1; --end)
    {
        bool passed = length[end] > near_distance && is_near(robot.position, robot_yaw, end);
        for (size_t i = start; !passed && length[end] - length[i] > gap; ++i)
        {
            passed = is_near(poses[i].pose.position, yaw[i], end);
        }
        if (!passed)
        {
            return end;
        }
    }
    return start + 1;
}
} // namespace xju_pnc
