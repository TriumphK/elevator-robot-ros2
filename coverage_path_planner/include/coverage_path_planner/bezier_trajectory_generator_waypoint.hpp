#pragma once

#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/path.hpp"

#include "coverage_path_planner/bezier.hpp"

namespace coverage_path_planner
{
/*
    用路径点当控制点生成贝塞尔曲线，让拐角变平滑
*/
class BezierTrajectoryGeneratorWaypoint
{
public:
    // step 是输出路径的点间距，单位 m
    explicit BezierTrajectoryGeneratorWaypoint(double step): step(step)
    {
    }

    nav_msgs::msg::Path calculate_optimized_path(const nav_msgs::msg::Path& path) const;

    // 按前后点的位置关系计算每个点的朝向，loop_back 为 true 时最后一点朝向第一点
    static nav_msgs::msg::Path calculate_path_orientation(const nav_msgs::msg::Path& path, bool loop_back = false);

private:
    // 点太多时只取头两个、中间一个、最后两个
    static std::vector<Bezier::Point> calculate_control_points(const nav_msgs::msg::Path& path);

    double step;
};
} // namespace coverage_path_planner
