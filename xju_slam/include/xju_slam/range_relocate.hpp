#pragma once

#include <cmath>
#include <optional>
#include <utility>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace xju_slam
{
struct Pose2D
{
    double x;
    double y;
    double yaw;
};

struct RelocateResult
{
    Pose2D pose;
    int score; // 落在地图障碍物上的激光点数
    int beams; // 参与匹配的激光点数
};

/*
    在初始位姿附近暴力搜索：把激光点按候选位姿投到地图上，落在障碍物格子里的点越多越好
    ---map：静态地图；scan：一帧激光；laser：激光在 base_link 下的位姿；guess：RViz 给的大致位姿
    ---搜索范围是 guess 周围 dist_range 见方、angle_range 的角度
    ---没有任何点对得上时返回 nullopt
*/
inline std::optional<RelocateResult> range_relocate(const nav_msgs::msg::OccupancyGrid& map,
                                                    const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser,
                                                    const Pose2D& guess, double dist_range = 2.0,
                                                    double angle_range = M_PI / 3.0, double dist_reso = 0.05,
                                                    double angle_reso = M_PI / 180.0, int beam_step = 10)
{
    const int width = static_cast<int>(map.info.width);
    const int height = static_cast<int>(map.info.height);
    const double origin_x = map.info.origin.position.x;
    const double origin_y = map.info.origin.position.y;
    const double inv_reso = 1.0 / map.info.resolution;
    // 返回格子的值，地图外返回 -2
    auto cell = [&](double x, double y)
    {
        const int i = static_cast<int>(std::floor((x - origin_x) * inv_reso));
        const int j = static_cast<int>(std::floor((y - origin_y) * inv_reso));
        if (i < 0 || j < 0 || i >= width || j >= height)
        {
            return -2;
        }
        return static_cast<int>(map.data[static_cast<size_t>(j) * width + i]);
    };

    // 先把有效激光点转到 base_link
    std::vector<std::pair<double, double>> points;
    for (size_t i = 0; i < scan.ranges.size(); i += beam_step)
    {
        const double range = scan.ranges[i];
        if (!std::isfinite(range) || range < scan.range_min || range >= scan.range_max)
        {
            continue;
        }
        const double angle = laser.yaw + scan.angle_min + i * scan.angle_increment;
        points.emplace_back(laser.x + range * std::cos(angle), laser.y + range * std::sin(angle));
    }

    RelocateResult best{guess, 0, static_cast<int>(points.size())};
    const int dist_steps = static_cast<int>(std::lround(dist_range / dist_reso));
    const int angle_steps = static_cast<int>(std::lround(angle_range / angle_reso));
    std::vector<std::pair<double, double>> rotated(points.size());
    for (int k = 0; k <= angle_steps; ++k)
    {
        const double yaw = guess.yaw - angle_range / 2.0 + k * angle_reso;
        const double cos_yaw = std::cos(yaw);
        const double sin_yaw = std::sin(yaw);
        for (size_t n = 0; n < points.size(); ++n)
        {
            rotated[n].first = cos_yaw * points[n].first - sin_yaw * points[n].second;
            rotated[n].second = sin_yaw * points[n].first + cos_yaw * points[n].second;
        }
        for (int i = 0; i <= dist_steps; ++i)
        {
            const double x = guess.x - dist_range / 2.0 + i * dist_reso;
            for (int j = 0; j <= dist_steps; ++j)
            {
                const double y = guess.y - dist_range / 2.0 + j * dist_reso;
                const int here = cell(x, y);
                if (here == -2 || here == 100)
                {
                    continue; // 机器人不可能在地图外或者障碍物里
                }
                int score = 0;
                for (const auto& point : rotated)
                {
                    if (cell(x + point.first, y + point.second) == 100)
                    {
                        ++score;
                    }
                }
                if (score > best.score)
                {
                    best.score = score;
                    best.pose = Pose2D{x, y, yaw};
                }
            }
        }
    }

    if (best.score == 0)
    {
        return std::nullopt;
    }
    return best;
}
} // namespace xju_slam
