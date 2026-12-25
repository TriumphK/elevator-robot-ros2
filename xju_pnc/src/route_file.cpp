#include "xju_pnc/route_file.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace xju_pnc
{
bool write_path_file(const std::string& file, const std::vector<nav_msgs::msg::Path>& paths)
{
    std::error_code error;
    std::filesystem::create_directories(std::filesystem::path(file).parent_path(), error);
    std::ofstream out(file);
    for (const auto& path : paths)
    {
        for (const auto& pose : path.poses)
        {
            out << std::to_string(pose.pose.position.x) << " " << std::to_string(pose.pose.position.y) << " "
                << std::to_string(tf2::getYaw(pose.pose.orientation)) << "\n";
        }
        out << "EOP\n";
    }
    return out.good();
}

std::list<nav_msgs::msg::Path> read_path_file(const std::string& file, const std::string& frame)
{
    std::list<nav_msgs::msg::Path> routes;
    std::ifstream in(file);
    nav_msgs::msg::Path route;
    route.header.frame_id = frame;
    std::string line;
    while (std::getline(in, line))
    {
        std::istringstream stream(line);
        double x, y, yaw;
        if (stream >> x >> y >> yaw)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = frame;
            pose.pose.position.x = x;
            pose.pose.position.y = y;
            pose.pose.orientation.z = std::sin(yaw / 2);
            pose.pose.orientation.w = std::cos(yaw / 2);
            route.poses.push_back(pose);
        }
        else if (line.rfind("EOP", 0) == 0 && !route.poses.empty())
        {
            routes.push_back(route);
            route.poses.clear();
        }
    }
    // 最后一条没写 EOP 也算
    if (!route.poses.empty())
    {
        routes.push_back(route);
    }
    return routes;
}

bool append_traffic_route(const std::string& file, const std::vector<geometry_msgs::msg::PointStamped>& points)
{
    if (points.empty() || points.size() % 2 != 0)
    {
        return false;
    }
    std::error_code error;
    std::filesystem::create_directories(std::filesystem::path(file).parent_path(), error);
    std::ofstream out(file, std::ios_base::out | std::ios_base::app);
    for (size_t i = 0; i < points.size(); i += 2)
    {
        out << std::to_string(points[i].point.x) << " " << std::to_string(points[i].point.y)
            << " === " << std::to_string(points[i + 1].point.x) << " " << std::to_string(points[i + 1].point.y) << "\n";
    }
    return out.good();
}

std::vector<Line> read_traffic_route(const std::string& file)
{
    std::vector<Line> lines;
    std::ifstream in(file);
    std::string text;
    while (std::getline(in, text))
    {
        std::replace(text.begin(), text.end(), '=', ' ');
        std::istringstream stream(text);
        Line line;
        if (!(stream >> line.a.x >> line.a.y >> line.b.x >> line.b.y))
        {
            continue;
        }
        int next;
        while (stream >> next)
        {
            line.go_list.push_back(next);
        }
        lines.push_back(line);
    }
    return lines;
}
} // namespace xju_pnc
