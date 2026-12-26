#pragma once

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace xju_pnc
{
// 相邻两点的间距超过 max_step 时，在中间按直线补点，朝向也均匀过渡。原有的点不变
inline void densify_path(nav_msgs::msg::Path& path, double max_step)
{
    if (path.poses.size() < 2 || max_step <= 0.0)
    {
        return;
    }
    std::vector<geometry_msgs::msg::PoseStamped> poses;
    poses.reserve(path.poses.size());
    poses.push_back(path.poses.front());
    for (size_t i = 1; i < path.poses.size(); ++i)
    {
        const auto& last = path.poses[i - 1];
        const auto& next = path.poses[i];
        const double dx = next.pose.position.x - last.pose.position.x;
        const double dy = next.pose.position.y - last.pose.position.y;
        const int num = static_cast<int>(std::ceil(std::hypot(dx, dy) / max_step - 1e-6));
        const double yaw = tf2::getYaw(last.pose.orientation);
        const double turn = std::remainder(tf2::getYaw(next.pose.orientation) - yaw, 2.0 * M_PI);
        for (int k = 1; k < num; ++k)
        {
            const double ratio = static_cast<double>(k) / num;
            geometry_msgs::msg::PoseStamped pose = last;
            pose.pose.position.x += ratio * dx;
            pose.pose.position.y += ratio * dy;
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, yaw + ratio * turn);
            pose.pose.orientation = tf2::toMsg(q);
            poses.push_back(pose);
        }
        poses.push_back(next);
    }
    path.poses = std::move(poses);
}
} // namespace xju_pnc
