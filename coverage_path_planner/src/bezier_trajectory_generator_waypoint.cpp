#include "coverage_path_planner/bezier_trajectory_generator_waypoint.hpp"

#include <algorithm>
#include <cmath>

namespace coverage_path_planner
{
namespace
{
// 沿曲线均匀取点，至少两个
template <size_t N>
nav_msgs::msg::Path sample(const std::vector<Bezier::Point>& control_points, double step)
{
    const Bezier::Bezier<N> bezier(control_points);
    const int size = std::max(static_cast<int>(bezier.length() / step), 2);
    nav_msgs::msg::Path path;
    for (int i = 0; i < size; ++i)
    {
        const auto point = bezier.valueAt(static_cast<float>(i * 1.0 / (size - 1)));
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = point[0];
        pose.pose.position.y = point[1];
        path.poses.push_back(pose);
    }
    return path;
}
} // namespace

nav_msgs::msg::Path BezierTrajectoryGeneratorWaypoint::calculate_optimized_path(const nav_msgs::msg::Path& path) const
{
    const auto control_points = calculate_control_points(path);
    switch (path.poses.size())
    {
        case 0:
        case 1:
            return path;
        case 2:
            return calculate_path_orientation(sample<1>(control_points, step));
        case 3:
            return calculate_path_orientation(sample<2>(control_points, step));
        case 4:
            return calculate_path_orientation(sample<3>(control_points, step));
        default:
            return calculate_path_orientation(sample<4>(control_points, step));
    }
}

std::vector<Bezier::Point> BezierTrajectoryGeneratorWaypoint::calculate_control_points(const nav_msgs::msg::Path& path)
{
    std::vector<Bezier::Point> control_points;
    const size_t size = path.poses.size();
    for (size_t i = 0; i < size; ++i)
    {
        if (i < 2 || i == size / 2 || i + 2 >= size)
        {
            control_points.emplace_back(static_cast<float>(path.poses[i].pose.position.x),
                                        static_cast<float>(path.poses[i].pose.position.y));
        }
    }
    return control_points;
}

nav_msgs::msg::Path BezierTrajectoryGeneratorWaypoint::calculate_path_orientation(const nav_msgs::msg::Path& path,
                                                                                  bool loop_back)
{
    nav_msgs::msg::Path result = path;
    auto& poses = result.poses;
    if (poses.size() < 2)
    {
        return result;
    }
    for (size_t i = 0; i < poses.size(); ++i)
    {
        if (i + 1 == poses.size() && !loop_back)
        {
            poses[i].pose.orientation = poses[i - 1].pose.orientation;
            break;
        }
        const auto& next = poses[(i + 1) % poses.size()].pose.position;
        const double theta = std::atan2(next.y - poses[i].pose.position.y, next.x - poses[i].pose.position.x);
        poses[i].pose.orientation.x = 0.0;
        poses[i].pose.orientation.y = 0.0;
        poses[i].pose.orientation.z = std::sin(theta / 2);
        poses[i].pose.orientation.w = std::cos(theta / 2);
    }
    return result;
}
} // namespace coverage_path_planner
