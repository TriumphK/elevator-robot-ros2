#include <gtest/gtest.h>

#include <cmath>
#include <fstream>
#include <queue>
#include <string>

#include "xju_explore/frontier_search.hpp"

using xju_explore::Frontier;
using xju_explore::FrontierParam;
using xju_explore::FrontierSearch;

namespace
{
nav_msgs::msg::OccupancyGrid make_map(int width, int height, double resolution, int8_t value)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.width = width;
    map.info.height = height;
    map.info.resolution = resolution;
    map.data.assign(static_cast<size_t>(width) * height, value);
    return map;
}

geometry_msgs::msg::Pose make_pose(double x, double y)
{
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.orientation.w = 1.0;
    return pose;
}

/*
    在一张已经建好的地图里模拟探索：机器人每到一个点就用一圈激光把看得见的格子揭开
    ---不模拟运动，只要求目标点能从机器人的位置走已知空地过去
*/
class FakeWorld
{
public:
    // 读仓库里 0.05 m 的地图，两格并一格变成 0.1 m，和 cartographer 发布的分辨率一致
    FakeWorld(const std::string& file_name, double origin_x, double origin_y): origin_x(origin_x), origin_y(origin_y)
    {
        std::ifstream file(file_name, std::ios::binary);
        std::string line;
        std::getline(file, line);
        while (file.peek() == '#')
        {
            std::getline(file, line);
        }
        int width = 0, height = 0, max_value = 0;
        file >> width >> height >> max_value;
        file.get();
        std::vector<char> pixels(static_cast<size_t>(width) * height);
        file.read(pixels.data(), pixels.size());
        truth = make_map(width / 2, height / 2, 0.1, -1);
        truth.info.origin.position.x = origin_x;
        truth.info.origin.position.y = origin_y;
        for (int j = 0; j < height / 2 * 2; ++j)
        {
            for (int i = 0; i < width / 2 * 2; ++i)
            {
                const int pixel = static_cast<unsigned char>(pixels[static_cast<size_t>(height - 1 - j) * width + i]);
                auto& value = truth.data[static_cast<size_t>(j / 2) * truth.info.width + i / 2];
                if (pixel < 50)
                {
                    value = 100;
                }
                else if (pixel > 250 && value != 100)
                {
                    value = 0;
                }
            }
        }
        known = truth;
        known.data.assign(truth.data.size(), -1);
    }

    int index(double x, double y) const
    {
        const int i = static_cast<int>(std::floor((x - origin_x) / 0.1));
        const int j = static_cast<int>(std::floor((y - origin_y) / 0.1));
        return j * static_cast<int>(truth.info.width) + i;
    }

    void look(double x, double y)
    {
        for (int k = 0; k < 1440; ++k)
        {
            const double angle = k * M_PI / 720.0;
            for (double r = 0.0; r < 8.0; r += 0.05)
            {
                const int n = index(x + r * std::cos(angle), y + r * std::sin(angle));
                if (truth.data[n] == -1)
                {
                    break;
                }
                known.data[n] = truth.data[n];
                if (truth.data[n] == 100)
                {
                    break;
                }
            }
        }
    }

    // 从 (x, y) 出发走空地能到的所有格子
    static std::vector<bool> reachable(const nav_msgs::msg::OccupancyGrid& map, int start)
    {
        std::vector<bool> visited(map.data.size(), false);
        std::queue<int> queue;
        queue.push(start);
        visited[start] = true;
        const int w = static_cast<int>(map.info.width);
        while (!queue.empty())
        {
            const int n = queue.front();
            queue.pop();
            for (const int m : {n - 1, n + 1, n - w, n + w})
            {
                if (m >= 0 && m < static_cast<int>(map.data.size()) && !visited[m] && map.data[m] == 0)
                {
                    visited[m] = true;
                    queue.push(m);
                }
            }
        }
        return visited;
    }

    double origin_x, origin_y;
    nav_msgs::msg::OccupancyGrid truth, known;
};
} // namespace

// 左边已知右边未知，边界点应该在分界线附近的空地上，朝向未知区域
TEST(FrontierSearch, one_straight_frontier)
{
    auto map = make_map(100, 60, 0.1, -1);
    for (int j = 10; j < 50; ++j)
    {
        for (int i = 10; i < 50; ++i)
        {
            const bool wall = i < 12 || j < 12 || j >= 48;
            map.data[j * 100 + i] = wall ? 100 : 0;
        }
    }
    FrontierSearch search{FrontierParam()};
    search.set_map(map);
    const auto frontier = search.get_frontier_point(make_pose(2.0, 3.0));
    ASSERT_TRUE(frontier.has_value());
    EXPECT_NEAR(frontier->x, 5.0, 0.5);
    EXPECT_NEAR(frontier->y, 3.0, 1.0);
    EXPECT_LT(std::abs(frontier->yaw), M_PI / 2);
    // 同一个地方不去第二次
    EXPECT_FALSE(search.get_frontier_point(make_pose(4.5, 3.0)).has_value());
}

// 四面都是墙，没有边界
TEST(FrontierSearch, closed_room)
{
    auto map = make_map(80, 80, 0.1, -1);
    for (int j = 10; j < 70; ++j)
    {
        for (int i = 10; i < 70; ++i)
        {
            map.data[j * 80 + i] = i < 12 || j < 12 || i >= 68 || j >= 68 ? 100 : 0;
        }
    }
    FrontierSearch search{FrontierParam()};
    search.set_map(map);
    EXPECT_FALSE(search.get_frontier_point(make_pose(4.0, 4.0)).has_value());
}

// 空地图、全未知的地图不能崩溃
TEST(FrontierSearch, empty_map)
{
    FrontierSearch search{FrontierParam()};
    EXPECT_FALSE(search.get_frontier_point(std::nullopt).has_value());
    search.set_map(make_map(50, 50, 0.1, -1));
    EXPECT_FALSE(search.get_frontier_point(std::nullopt).has_value());
    search.set_map(make_map(50, 50, 0.1, 0));
    EXPECT_FALSE(search.get_frontier_point(make_pose(1, 1)).has_value());
}

// 两边都有边界时，先去近的；参数反过来就先去远的
TEST(FrontierSearch, nearest_first)
{
    auto map = make_map(240, 60, 0.1, -1);
    for (int j = 10; j < 50; ++j)
    {
        for (int i = 20; i < 220; ++i)
        {
            map.data[j * 240 + i] = j < 12 || j >= 48 ? 100 : 0;
        }
    }
    for (const bool nearest_first : {true, false})
    {
        FrontierParam param;
        param.nearest_first = nearest_first;
        FrontierSearch search(param);
        search.set_map(map);
        const auto frontier = search.get_frontier_point(make_pose(6.0, 3.0));
        ASSERT_TRUE(frontier.has_value());
        EXPECT_EQ(frontier->x < 12.0, nearest_first);
    }
}

// 在仓库自带的地图里从起点开始探索，最后要把走得到的地方基本看完
TEST(FrontierSearch, explore_whole_map)
{
    // 地图名和 yaml 里的原点
    const std::vector<std::tuple<std::string, double, double>> maps = {{"simple", -50.0, -50.0},
                                                                       {"apartment", -14.4, -7.45}};
    for (const auto& [name, origin_x, origin_y] : maps)
    {
        FakeWorld world(std::string(MAP_DIR) + "/" + name + ".pgm", origin_x, origin_y);
        const int start = world.index(0.0, 0.0);
        ASSERT_EQ(world.truth.data[start], 0) << name;
        FrontierSearch search{FrontierParam()};
        double x = 0.0;
        double y = 0.0;
        double distance = 0.0;
        int steps = 0;
        world.look(x, y);
        for (; steps < 200; ++steps)
        {
            search.set_map(world.known);
            const auto frontier = search.get_frontier_point(make_pose(x, y));
            if (!frontier)
            {
                break;
            }
            // 边界点必须在已知空地上，并且走得过去
            const auto reach = FakeWorld::reachable(search.get_map(), world.index(x, y));
            EXPECT_EQ(world.known.data[world.index(frontier->x, frontier->y)], 0);
            if (!reach[world.index(frontier->x, frontier->y)])
            {
                continue;
            }
            distance += std::hypot(frontier->x - x, frontier->y - y);
            x = frontier->x;
            y = frontier->y;
            world.look(x, y);
        }
        const auto all = FakeWorld::reachable(world.truth, start);
        int total = 0;
        int seen = 0;
        for (size_t i = 0; i < all.size(); ++i)
        {
            total += all[i];
            seen += all[i] && world.known.data[i] == 0;
        }
        printf("%s: %d steps, %.1f m, %.1f%% of %.1f m2\n", name.c_str(), steps, distance, 100.0 * seen / total,
               total * 0.01);
        EXPECT_LT(steps, 200);
        EXPECT_GT(static_cast<double>(seen) / total, 0.9);
    }
}
