#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "xju_pnc/half_struct_planner.hpp"
#include "xju_pnc/route_file.hpp"

using xju_pnc::HalfStructPlanner;
using xju_pnc::Line;
using xju_pnc::Point;

namespace
{
const auto all_free = [](double, double) { return true; };

geometry_msgs::msg::PoseStamped pose(double x, double y)
{
    geometry_msgs::msg::PoseStamped p;
    p.pose.position.x = x;
    p.pose.position.y = y;
    p.pose.orientation.w = 1.0;
    return p;
}

double length(const geometry_msgs::msg::PoseStamped& start, const std::vector<geometry_msgs::msg::PoseStamped>& path)
{
    double sum = 0.0;
    auto last = start.pose.position;
    for (const auto& p : path)
    {
        sum += std::hypot(p.pose.position.x - last.x, p.pose.position.y - last.y);
        last = p.pose.position;
    }
    return sum;
}

// 用 Floyd 算所有车道节点之间的最短距离，和 Dijkstra 的结果互相验证
double brute_force(const std::vector<Line>& lines, const Point& start, const Point& goal)
{
    const double inf = std::numeric_limits<double>::infinity();
    const size_t n = lines.size() * 2;
    std::vector<std::vector<double>> d(n, std::vector<double>(n, inf));
    for (size_t i = 0; i < lines.size(); ++i)
    {
        d[2 * i][2 * i] = d[2 * i + 1][2 * i + 1] = 0.0;
        d[2 * i][2 * i + 1] = HalfStructPlanner::distance(lines[i].a, lines[i].b);
        for (const int j : lines[i].go_list)
        {
            if (j < static_cast<int>(lines.size()))
            {
                d[2 * i + 1][2 * j] =
                    std::min(d[2 * i + 1][2 * j], HalfStructPlanner::distance(lines[i].b, lines[j].a));
            }
        }
    }
    for (size_t k = 0; k < n; ++k)
    {
        for (size_t i = 0; i < n; ++i)
        {
            for (size_t j = 0; j < n; ++j)
            {
                d[i][j] = std::min(d[i][j], d[i][k] + d[k][j]);
            }
        }
    }
    // 起点、终点各取最近的 3 条车道，除了最近的一条，其他要在 5 m 以内
    auto access = [&](const Point& p, bool is_start)
    {
        std::vector<std::tuple<double, int, Point>> list;
        for (size_t i = 0; i < lines.size(); ++i)
        {
            const Point q = HalfStructPlanner::nearest_point_of_segment(p, lines[i].a, lines[i].b);
            if (HalfStructPlanner::distance(q, is_start ? lines[i].b : lines[i].a) > 1e-6)
            {
                list.emplace_back(HalfStructPlanner::distance(p, q), static_cast<int>(i), q);
            }
        }
        std::sort(list.begin(), list.end(),
                  [](const auto& a, const auto& b) { return std::get<0>(a) < std::get<0>(b); });
        std::vector<std::tuple<double, int, Point>> result;
        for (size_t i = 0; i < std::min<size_t>(3, list.size()); ++i)
        {
            if (i == 0 || std::get<0>(list[i]) < 5.0)
            {
                result.push_back(list[i]);
            }
        }
        return result;
    };
    double best = inf;
    for (const auto& [ds, i, ps] : access(start, true))
    {
        for (const auto& [dg, j, pg] : access(goal, false))
        {
            const double to_end = HalfStructPlanner::distance(ps, lines[i].b);
            best = std::min(best, ds + to_end + d[2 * i + 1][2 * j] + HalfStructPlanner::distance(lines[j].a, pg) + dg);
            if (i == j && HalfStructPlanner::distance(pg, lines[i].b) < to_end)
            {
                best = std::min(best, ds + HalfStructPlanner::distance(ps, pg) + dg);
            }
        }
    }
    return best;
}
} // namespace

TEST(HalfStructPlanner, nearest_point)
{
    const auto p = HalfStructPlanner::nearest_point_of_segment({1, 1}, {0, 0}, {4, 0});
    EXPECT_DOUBLE_EQ(p.x, 1.0);
    EXPECT_DOUBLE_EQ(p.y, 0.0);
    EXPECT_DOUBLE_EQ(HalfStructPlanner::nearest_point_of_segment({-1, 1}, {0, 0}, {4, 0}).x, 0.0);
    EXPECT_DOUBLE_EQ(HalfStructPlanner::nearest_point_of_segment({9, 1}, {0, 0}, {4, 0}).x, 4.0);
    EXPECT_DOUBLE_EQ(HalfStructPlanner::nearest_point_of_segment({9, 1}, {2, 0}, {2, 0}).x, 2.0);
}

TEST(HalfStructPlanner, same_line)
{
    HalfStructPlanner planner;
    EXPECT_FALSE(planner.is_traffic_plan());
    EXPECT_TRUE(planner.get_path(pose(0, 0), pose(1, 1), all_free).empty());
    planner.set_traffic_route({Line{{0, 0}, {10, 0}, {1}}, Line{{10, 2}, {0, 2}, {0}}});
    // 终点在前面，直接沿车道过去
    const auto forward = planner.get_path(pose(2, -1), pose(6, -1), all_free);
    ASSERT_EQ(forward.size(), 3u);
    EXPECT_NEAR(forward[0].pose.position.x, 2.0, 1e-9);
    EXPECT_NEAR(forward[1].pose.position.x, 6.0, 1e-9);
    EXPECT_NEAR(forward[1].pose.position.y, 0.0, 1e-9);
    EXPECT_NEAR(forward.back().pose.position.y, -1.0, 1e-9);
    // 终点在后面，不能逆行，改走对面那条反方向的车道
    const auto backward = planner.get_path(pose(6, -1), pose(2, -1), all_free);
    ASSERT_EQ(backward.size(), 3u);
    EXPECT_NEAR(backward[0].pose.position.y, 2.0, 1e-9);
    EXPECT_NEAR(backward[1].pose.position.x, 2.0, 1e-9);
    EXPECT_NEAR(length(pose(6, -1), backward), 10.0, 1e-9);
}

TEST(HalfStructPlanner, blocked)
{
    HalfStructPlanner planner;
    planner.set_traffic_route({Line{{0, 0}, {10, 0}, {}}});
    // y = -0.5 有一堵墙，上不了车道
    const auto wall = [](double, double y) { return std::abs(y + 0.5) > 0.06; };
    EXPECT_TRUE(planner.get_path(pose(2, -1), pose(6, 1), wall).empty());
}

// 仓库自带的车道地图，随机起点终点，和暴力算法的长度一致
TEST(HalfStructPlanner, traffic_map)
{
    const auto lines = xju_pnc::read_traffic_route(std::string(MAP_DIR) + "/traffic_traffic_route.txt");
    ASSERT_EQ(lines.size(), 18u);
    EXPECT_EQ(lines[4].go_list, (std::vector<int>{5, 6, 16}));
    HalfStructPlanner planner;
    planner.set_traffic_route(lines);
    srand(1);
    int found = 0;
    for (int i = 0; i < 300; ++i)
    {
        const double x0 = rand() % 300 / 10.0 - 15.0, y0 = rand() % 220 / 10.0 - 11.0;
        const double x1 = rand() % 300 / 10.0 - 15.0, y1 = rand() % 220 / 10.0 - 11.0;
        const auto path = planner.get_path(pose(x0, y0), pose(x1, y1), all_free);
        const double expect = brute_force(lines, {x0, y0}, {x1, y1});
        if (std::isinf(expect))
        {
            EXPECT_TRUE(path.empty());
            continue;
        }
        ++found;
        ASSERT_FALSE(path.empty());
        EXPECT_NEAR(length(pose(x0, y0), path), expect, 1e-6);
        EXPECT_NEAR(path.back().pose.position.x, x1, 1e-9);
    }
    EXPECT_GT(found, 250);
}

TEST(HalfStructPlanner, markers)
{
    HalfStructPlanner planner;
    // 第一条车道没有连接关系，也不影响后面的车道显示；越界的编号忽略
    planner.set_traffic_route({Line{{0, 0}, {1, 0}, {}}, Line{{2, 0}, {3, 0}, {0, 99}}});
    const auto markers = planner.make_markers("map").markers;
    EXPECT_EQ(markers.size(), 1u + 2u + 2u + 1u); // 清除 + 车道 + 编号 + 连接
}
