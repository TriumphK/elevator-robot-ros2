#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

#include "coverage_path_planner/coverage_path_planner.hpp"

using coverage_path_planner::CoverageParam;
using coverage_path_planner::CoveragePathPlanner;

namespace
{
const double kRes = 0.05;

// 12 m x 10 m 的空地图，原点在 (-6, -5)，origin 故意不是整数格
nav_msgs::msg::OccupancyGrid empty_map()
{
    nav_msgs::msg::OccupancyGrid grid;
    grid.info.resolution = kRes;
    grid.info.width = 240;
    grid.info.height = 200;
    grid.info.origin.position.x = -6.01;
    grid.info.origin.position.y = -5.02;
    grid.data.assign(240 * 200, 0);
    return grid;
}

void draw_box(nav_msgs::msg::OccupancyGrid& grid, double x0, double y0, double x1, double y1, int8_t value)
{
    for (unsigned int j = 0; j < grid.info.height; ++j)
    {
        for (unsigned int i = 0; i < grid.info.width; ++i)
        {
            const double x = grid.info.origin.position.x + (i + 0.5) * kRes;
            const double y = grid.info.origin.position.y + (j + 0.5) * kRes;
            if (x > x0 && x < x1 && y > y0 && y < y1)
            {
                grid.data[j * grid.info.width + i] = std::max(grid.data[j * grid.info.width + i], value);
            }
        }
    }
}

int value_at(const nav_msgs::msg::OccupancyGrid& grid, double x, double y)
{
    const int i = static_cast<int>(std::floor((x - grid.info.origin.position.x) / kRes));
    const int j = static_cast<int>(std::floor((y - grid.info.origin.position.y) / kRes));
    if (i < 0 || j < 0 || i >= static_cast<int>(grid.info.width) || j >= static_cast<int>(grid.info.height))
    {
        return -1;
    }
    return grid.data[j * grid.info.width + i];
}

// 长 a、宽 b 的矩形，绕中心转 angle
nav_msgs::msg::Path rectangle(double a, double b, double angle, bool clockwise = false)
{
    nav_msgs::msg::Path path;
    std::vector<std::pair<double, double>> corners = {
        {-a / 2, -b / 2}, {a / 2, -b / 2}, {a / 2, b / 2}, {-a / 2, b / 2}};
    if (clockwise)
    {
        std::reverse(corners.begin(), corners.end());
    }
    for (const auto& [x, y] : corners)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = x * std::cos(angle) - y * std::sin(angle);
        pose.pose.position.y = x * std::sin(angle) + y * std::cos(angle);
        path.poses.push_back(pose);
    }
    return path;
}

// 区域里没有障碍物、又没有被路径覆盖到（离路径超过 radius）的面积比例
double uncovered_ratio(const std::vector<nav_msgs::msg::Path>& paths, const nav_msgs::msg::OccupancyGrid& grid,
                       double a, double b, double angle, double radius)
{
    int total = 0;
    int missed = 0;
    for (double u = -a / 2 + 0.05; u < a / 2; u += 0.1)
    {
        for (double v = -b / 2 + 0.05; v < b / 2; v += 0.1)
        {
            const double x = u * std::cos(angle) - v * std::sin(angle);
            const double y = u * std::sin(angle) + v * std::cos(angle);
            if (value_at(grid, x, y) != 0)
            {
                continue;
            }
            ++total;
            bool covered = false;
            for (const auto& path : paths)
            {
                for (const auto& pose : path.poses)
                {
                    if (std::hypot(pose.pose.position.x - x, pose.pose.position.y - y) < radius)
                    {
                        covered = true;
                        break;
                    }
                }
                if (covered)
                {
                    break;
                }
            }
            missed += !covered;
        }
    }
    return static_cast<double>(missed) / total;
}
} // namespace

// 两种走法、几种摆放角度，空旷区域都要基本走满
TEST(CoveragePathPlanner, cover_empty_zone)
{
    const auto grid = empty_map();
    for (uint8_t type : {0, 1})
    {
        for (double angle : {0.0, 0.3, -0.7, M_PI / 2})
        {
            for (bool clockwise : {false, true})
            {
                CoveragePathPlanner planner(grid, rectangle(6.0, 3.5, angle, clockwise), type, CoverageParam());
                const auto paths = planner.get_path_interface();
                ASSERT_FALSE(paths.empty());
                EXPECT_LT(uncovered_ratio(paths, grid, 6.0, 3.5, angle, 0.3), 0.01)
                    << "type " << int(type) << " angle " << angle;
                for (const auto& path : paths)
                {
                    for (const auto& pose : path.poses)
                    {
                        // 路径不能跑出区域
                        const double u =
                            pose.pose.position.x * std::cos(angle) + pose.pose.position.y * std::sin(angle);
                        const double v =
                            -pose.pose.position.x * std::sin(angle) + pose.pose.position.y * std::cos(angle);
                        EXPECT_LT(std::abs(u), 3.0 + 0.2);
                        EXPECT_LT(std::abs(v), 1.75 + 0.2);
                        const auto& q = pose.pose.orientation;
                        EXPECT_NEAR(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w, 1.0, 1e-6);
                    }
                }
            }
        }
    }
}

// 每条路径内部要连续，点间距不能超过一小步
TEST(CoveragePathPlanner, path_is_continuous)
{
    auto grid = empty_map();
    draw_box(grid, -0.5, -0.5, 0.5, 0.5, 100);
    for (uint8_t type : {0, 1})
    {
        CoveragePathPlanner planner(grid, rectangle(6.0, 4.0, 0.2), type, CoverageParam());
        for (const auto& path : planner.get_path_interface())
        {
            for (size_t i = 1; i < path.poses.size(); ++i)
            {
                const auto& a = path.poses[i - 1].pose.position;
                const auto& b = path.poses[i].pose.position;
                EXPECT_LT(std::hypot(a.x - b.x, a.y - b.y), std::sqrt(0.1) + 1e-6);
            }
        }
    }
}

// 有障碍物时，除了绕障碍物拐弯的平滑段，路径都在能走的地方
TEST(CoveragePathPlanner, avoid_obstacle)
{
    auto grid = empty_map();
    draw_box(grid, -0.8, -0.6, 0.7, 0.55, 99);
    draw_box(grid, -0.5, -0.3, 0.4, 0.25, 100);
    for (uint8_t type : {0, 1})
    {
        for (double angle : {0.0, 0.35})
        {
            CoveragePathPlanner planner(grid, rectangle(6.0, 4.0, angle), type, CoverageParam());
            const auto paths = planner.get_path_interface();
            ASSERT_FALSE(paths.empty());
            int total = 0;
            int lethal = 0;
            for (const auto& path : paths)
            {
                for (const auto& pose : path.poses)
                {
                    ++total;
                    lethal += value_at(grid, pose.pose.position.x, pose.pose.position.y) == 100;
                }
            }
            EXPECT_EQ(lethal, 0) << "type " << int(type) << " angle " << angle << ", " << lethal << " of " << total;
        }
    }
}

TEST(CoveragePathPlanner, bad_input)
{
    const auto grid = empty_map();
    // 顶点不够
    auto zone = rectangle(4.0, 3.0, 0.0);
    zone.poses.resize(2);
    EXPECT_TRUE(CoveragePathPlanner(grid, zone, 0, CoverageParam()).get_path_interface().empty());
    EXPECT_TRUE(CoveragePathPlanner(grid, nav_msgs::msg::Path(), 0, CoverageParam()).get_path_interface().empty());
    // 没有地图
    EXPECT_TRUE(CoveragePathPlanner(nav_msgs::msg::OccupancyGrid(), rectangle(4.0, 3.0, 0.0), 0, CoverageParam())
                    .get_path_interface()
                    .empty());
    // 区域比一个 cell 还小
    EXPECT_TRUE(CoveragePathPlanner(grid, rectangle(0.1, 0.1, 0.0), 0, CoverageParam()).get_path_interface().empty());
    // 整个区域都是障碍物
    auto blocked = empty_map();
    draw_box(blocked, -6, -5, 6, 5, 100);
    EXPECT_TRUE(
        CoveragePathPlanner(blocked, rectangle(4.0, 3.0, 0.0), 1, CoverageParam()).get_path_interface().empty());
}

// 开车录的区域点很多，首尾还重叠一段
TEST(CoveragePathPlanner, recorded_zone)
{
    const auto grid = empty_map();
    nav_msgs::msg::Path zone;
    for (double t = 0.0; t < 2.0 * M_PI + 0.2; t += 0.05)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = 3.0 * std::cos(t);
        pose.pose.position.y = 2.5 * std::sin(t);
        zone.poses.push_back(pose);
    }
    for (uint8_t type : {0, 1})
    {
        CoveragePathPlanner planner(grid, zone, type, CoverageParam());
        const auto paths = planner.get_path_interface();
        ASSERT_GE(paths.size(), 2u);
        // 第一条是边界，绕一圈回到起点附近
        const auto& border = paths.front().poses;
        EXPECT_LT(std::hypot(border.front().pose.position.x - border.back().pose.position.x,
                             border.front().pose.position.y - border.back().pose.position.y),
                  0.3);
    }
}
