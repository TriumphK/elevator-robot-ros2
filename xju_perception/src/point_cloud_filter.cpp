#include "xju_perception/point_cloud_filter.hpp"

#include <algorithm>
#include <cmath>

namespace xju_perception
{
PointCloud remove_by_range(const PointCloud& cloud, double min_range, double max_range, double car_size)
{
    PointCloud result;
    result.header = cloud.header;
    for (const auto& p : cloud)
    {
        const double range = std::hypot(p.x, p.y);
        const bool in_car = std::abs(p.x) <= car_size && std::abs(p.y) <= car_size;
        // 无效点是 nan 或 inf，比较的结果都是 false，也一起去掉了
        if (range >= min_range && range <= max_range && std::isfinite(p.z) && !in_car)
        {
            result.push_back(p);
        }
    }
    return result;
}

std::pair<PointCloud, PointCloud> GroundFilter::process(const PointCloud& cloud) const
{
    const int divider_num = static_cast<int>(std::ceil(360.0 / param.radial_angle));
    std::vector<std::vector<RadialPoint>> radial_points(divider_num);
    std::vector<bool> valid(cloud.size(), false);
    for (size_t i = 0; i < cloud.size(); ++i)
    {
        const auto& p = cloud[i];
        const double radius = std::hypot(p.x, p.y);
        if (p.z > param.clip_height || radius < param.min_distance)
        {
            continue;
        }
        valid[i] = true;
        double angle = std::atan2(p.y, p.x) * 180.0 / M_PI;
        angle += angle < 0 ? 360.0 : 0.0;
        const int index =
            std::min(static_cast<int>(angle / param.radial_angle), divider_num - 1); // 角度正好 360 时不能越界
        radial_points[index].push_back(RadialPoint{radius, p.z, i});
    }

    std::vector<bool> is_ground(cloud.size(), false);
    for (auto& points : radial_points)
    {
        std::sort(points.begin(), points.end(),
                  [](const RadialPoint& a, const RadialPoint& b) { return a.radius < b.radius; });
        classify(points, is_ground);
    }

    std::pair<PointCloud, PointCloud> result;
    result.first.header = cloud.header;
    result.second.header = cloud.header;
    for (size_t i = 0; i < cloud.size(); ++i)
    {
        if (valid[i])
        {
            (is_ground[i] ? result.first : result.second).push_back(cloud[i]);
        }
    }
    return result;
}

void GroundFilter::classify(const std::vector<RadialPoint>& points, std::vector<bool>& is_ground) const
{
    const double general_slope = std::tan(param.general_max_slope * M_PI / 180.0);
    const double local_slope = std::tan(param.local_max_slope * M_PI / 180.0);
    double prev_radius = 0.0;
    double prev_height = -param.sensor_height;
    bool prev_ground = false;
    for (const auto& point : points)
    {
        const double distance = point.radius - prev_radius;
        const double local_height = std::max(local_slope * distance, param.min_height);
        const double to_ground = std::abs(point.height + param.sensor_height); // 离理想地面的高度差
        bool ground = false;
        if (std::abs(point.height - prev_height) <= local_height)
        {
            // 和前一个点在同一个面上。前一个点不是地面时，再看离理想地面够不够近
            ground = prev_ground || to_ground <= general_slope * point.radius;
        }
        else
        {
            ground = distance > param.reclass_distance && to_ground <= local_height;
        }
        is_ground[point.index] = ground;
        prev_ground = ground;
        prev_radius = point.radius;
        prev_height = point.height;
    }
}
} // namespace xju_perception
