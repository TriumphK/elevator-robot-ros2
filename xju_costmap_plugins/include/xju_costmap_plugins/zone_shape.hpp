#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"

namespace xju_costmap_plugins
{
struct Point2D
{
    double x;
    double y;
};

// 区域边缘的膨胀方式，数值与 xju_interfaces/srv/KeepOutZone 一致
enum InflationOption
{
    OPTION_INIT = 0,
    OPTION_NONE = 1,
    OPTION_LESS = 2,
    OPTION_NORM = 3,
    OPTION_MORE = 4
};

struct InflationParam
{
    double inscribed_radius;
    double inflation_radius;
    double cost_scaling_factor;
};

// 点到线段的距离
inline double distance_to_segment(const Point2D& p, const Point2D& a, const Point2D& b)
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length2 = dx * dx + dy * dy;
    const double t = length2 > 0.0 ? std::clamp(((p.x - a.x) * dx + (p.y - a.y) * dy) / length2, 0.0, 1.0) : 0.0;
    return std::hypot(p.x - a.x - t * dx, p.y - a.y - t * dy);
}

// 射线法，奇数个交点在多边形里面
inline bool point_in_polygon(const Point2D& p, const std::vector<Point2D>& polygon)
{
    bool inside = false;
    for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++)
    {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)
        {
            inside = !inside;
        }
    }
    return inside;
}

/*
    点到区域的距离，在区域里面返回 0
    ---两个点是一段虚拟墙；三个点以上是首尾相连的多边形，fill 为 false 时只有边线算区域
*/
inline double distance_to_zone(const Point2D& p, const std::vector<Point2D>& zone, bool fill)
{
    if (zone.size() == 2)
    {
        return distance_to_segment(p, zone[0], zone[1]);
    }
    if (fill && point_in_polygon(p, zone))
    {
        return 0.0;
    }
    double distance = std::numeric_limits<double>::max();
    for (size_t i = 0, j = zone.size() - 1; i < zone.size(); j = i++)
    {
        distance = std::min(distance, distance_to_segment(p, zone[j], zone[i]));
    }
    return distance;
}

/*
    距离禁行区 distance 的格子的代价，衰减公式和 Nav2 的 InflationLayer 相同
    ---OPTION_NONE：只有区域本身；OPTION_LESS：只膨胀内切半径；OPTION_MORE：相当于区域向外多扩两格
    ---格子中心离边线不到 0.71 格就算压线，这样斜线也不会漏出缝
*/
inline unsigned char zone_cost(double distance, int option, double resolution, const InflationParam& param)
{
    if (distance <= 0.71 * resolution)
    {
        return nav2_costmap_2d::LETHAL_OBSTACLE;
    }
    if (option == OPTION_NONE)
    {
        return nav2_costmap_2d::FREE_SPACE;
    }
    if (option == OPTION_MORE)
    {
        distance -= 2.0 * resolution;
    }
    if (distance <= param.inscribed_radius)
    {
        return nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    }
    if (option == OPTION_LESS || distance > param.inflation_radius)
    {
        return nav2_costmap_2d::FREE_SPACE;
    }
    const double factor = std::exp(-param.cost_scaling_factor * (distance - param.inscribed_radius));
    return static_cast<unsigned char>((nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1) * factor);
}
} // namespace xju_costmap_plugins
