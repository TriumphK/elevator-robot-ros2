#include "xju_perception/bounding_box.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace xju_perception
{
namespace
{
double cross(const Vertex& o, const Vertex& a, const Vertex& b)
{
    return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
}

std::vector<Vertex> to_vertices(const PointCloud& cloud)
{
    std::vector<Vertex> points;
    for (const auto& p : cloud)
    {
        points.push_back(Vertex{p.x, p.y});
    }
    return points;
}

Prism make_height(const PointCloud& cloud)
{
    Prism prism;
    prism.top = std::numeric_limits<double>::lowest();
    prism.bottom = std::numeric_limits<double>::max();
    for (const auto& p : cloud)
    {
        prism.top = std::max(prism.top, static_cast<double>(p.z));
        prism.bottom = std::min(prism.bottom, static_cast<double>(p.z));
    }
    return prism;
}
} // namespace

std::vector<Vertex> convex_hull(std::vector<Vertex> points)
{
    std::sort(points.begin(), points.end(),
              [](const Vertex& a, const Vertex& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
    points.erase(std::unique(points.begin(), points.end(),
                             [](const Vertex& a, const Vertex& b) { return a.x == b.x && a.y == b.y; }),
                 points.end());
    const size_t n = points.size();
    if (n <= 2)
    {
        return points;
    }
    std::vector<Vertex> hull(2 * n);
    size_t k = 0;
    for (size_t i = 0; i < n; ++i) // 下半圈
    {
        while (k >= 2 && cross(hull[k - 2], hull[k - 1], points[i]) <= 0)
        {
            --k;
        }
        hull[k++] = points[i];
    }
    for (size_t i = n - 1, t = k + 1; i > 0; --i) // 上半圈
    {
        while (k >= t && cross(hull[k - 2], hull[k - 1], points[i - 1]) <= 0)
        {
            --k;
        }
        hull[k++] = points[i - 1];
    }
    hull.resize(k - 1);
    return hull;
}

std::vector<Vertex> fit_rectangle(const std::vector<Vertex>& points, const std::vector<Vertex>& hull)
{
    std::vector<Vertex> best;
    double min_weight = std::numeric_limits<double>::max();
    for (size_t i = 0; i < hull.size(); ++i)
    {
        const auto& a = hull[i];
        const auto& b = hull[(i + 1) % hull.size()];
        const double length = std::hypot(b.x - a.x, b.y - a.y);
        if (length < 1e-9)
        {
            continue;
        }
        // u 沿着这条边，v 垂直于这条边
        const double ux = (b.x - a.x) / length;
        const double uy = (b.y - a.y) / length;
        double min_u = std::numeric_limits<double>::max(), max_u = std::numeric_limits<double>::lowest();
        double min_v = min_u, max_v = max_u;
        for (const auto& p : hull)
        {
            const double u = p.x * ux + p.y * uy;
            const double v = -p.x * uy + p.y * ux;
            min_u = std::min(min_u, u);
            max_u = std::max(max_u, u);
            min_v = std::min(min_v, v);
            max_v = std::max(max_v, v);
        }
        double weight = 0.0;
        for (const auto& p : points)
        {
            const double u = p.x * ux + p.y * uy;
            const double v = -p.x * uy + p.y * ux;
            weight += std::min({u - min_u, max_u - u, v - min_v, max_v - v}) / static_cast<double>(points.size());
        }
        if (weight < min_weight)
        {
            min_weight = weight;
            best.clear();
            for (const auto& [u, v] :
                 std::vector<std::pair<double, double>>{{min_u, min_v}, {max_u, min_v}, {max_u, max_v}, {min_u, max_v}})
            {
                best.push_back(Vertex{u * ux - v * uy, u * uy + v * ux});
            }
        }
    }
    // 所有点都重合时没有边，退化成一个点
    if (best.empty() && !hull.empty())
    {
        best.assign(4, hull.front());
    }
    return best;
}

Prism make_prism(const PointCloud& cloud)
{
    Prism prism = make_height(cloud);
    prism.vertices = convex_hull(to_vertices(cloud));
    return prism;
}

Prism make_cuboid(const PointCloud& cloud)
{
    Prism prism = make_height(cloud);
    const auto points = to_vertices(cloud);
    prism.vertices = fit_rectangle(points, convex_hull(points));
    return prism;
}
} // namespace xju_perception
