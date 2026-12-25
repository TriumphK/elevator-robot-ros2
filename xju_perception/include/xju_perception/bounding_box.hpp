#pragma once

#include <vector>

#include "xju_perception/point_cloud_filter.hpp"

namespace xju_perception
{
struct Vertex
{
    double x;
    double y;
};

// 直棱柱：底面顶点加上下高度
struct Prism
{
    std::vector<Vertex> vertices;
    double top;
    double bottom;
};

// 凸包，逆时针排列
std::vector<Vertex> convex_hull(std::vector<Vertex> points);

// 最贴合的矩形：依次让矩形的一条边贴着凸包的每条边，选点到矩形边平均距离最小的
std::vector<Vertex> fit_rectangle(const std::vector<Vertex>& points, const std::vector<Vertex>& hull);

// 物体的凸包棱柱和长方体包围盒
Prism make_prism(const PointCloud& cloud);
Prism make_cuboid(const PointCloud& cloud);
} // namespace xju_perception
