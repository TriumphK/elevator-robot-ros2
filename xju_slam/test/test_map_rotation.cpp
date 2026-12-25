#include <gtest/gtest.h>

#include "xju_slam/map_rotation.hpp"

namespace
{
// 100 x 80 的房间，四周是墙，按 angle 转过一个角度画进去
nav_msgs::msg::OccupancyGrid tilted_room(double angle)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.resolution = 0.05;
    map.info.width = 200;
    map.info.height = 160;
    map.info.origin.position.x = -3.0;
    map.info.origin.position.y = -5.0;
    map.data.assign(200 * 160, 0);
    for (int j = 0; j < 160; ++j)
    {
        for (int i = 0; i < 200; ++i)
        {
            const double dx = i + 0.5 - 100.0;
            const double dy = j + 0.5 - 80.0;
            const double u = dx * std::cos(angle) + dy * std::sin(angle);
            const double v = -dx * std::sin(angle) + dy * std::cos(angle);
            const bool wall = (std::abs(std::abs(u) - 60.0) < 1.5 && std::abs(v) < 40.0) ||
                              (std::abs(std::abs(v) - 40.0) < 1.5 && std::abs(u) < 60.0);
            if (wall)
            {
                map.data[j * 200 + i] = 100;
            }
        }
    }
    return map;
}
} // namespace

TEST(MapRotation, line_has_no_direction)
{
    EXPECT_NEAR(xju_slam::line_angle_diff(0.1, 0.1 + M_PI), 0.0, 1e-9);
    EXPECT_NEAR(xju_slam::line_angle_diff(M_PI / 2 - 0.02, -M_PI / 2 + 0.02), 0.04, 1e-9);
}

// 歪着的房间转正之后，最长的墙应该是水平的
TEST(MapRotation, longest_wall_becomes_horizontal)
{
    for (double angle : {0.3, -0.5, 0.9})
    {
        const auto map = tilted_room(angle);
        const auto line = xju_slam::find_longest_line(xju_slam::map_to_image(map), 20.0);
        ASSERT_TRUE(line.has_value());
        EXPECT_GT(line->length, 100.0);
        xju_slam::MapTransform transform;
        const auto rotated = xju_slam::rotate_map(map, line->theta, transform);
        const auto line_after = xju_slam::find_longest_line(xju_slam::map_to_image(rotated), 20.0);
        ASSERT_TRUE(line_after.has_value());
        EXPECT_LT(xju_slam::line_angle_diff(line_after->theta, 0.0), 0.03);
    }
}

// TF 要和旋转后的地图对得上：旧地图的障碍物点变换之后，落在新地图的障碍物上
TEST(MapRotation, transform_matches_map)
{
    const auto map = tilted_room(0.4);
    xju_slam::MapTransform transform;
    const auto rotated = xju_slam::rotate_map(map, -0.4, transform);
    int total = 0;
    int matched = 0;
    for (int j = 0; j < 160; ++j)
    {
        for (int i = 0; i < 200; ++i)
        {
            if (map.data[j * 200 + i] != 100)
            {
                continue;
            }
            const double x = map.info.origin.position.x + (i + 0.5) * 0.05;
            const double y = map.info.origin.position.y + (j + 0.5) * 0.05;
            const double xx = std::cos(transform.theta) * x - std::sin(transform.theta) * y + transform.x;
            const double yy = std::sin(transform.theta) * x + std::cos(transform.theta) * y + transform.y;
            const int ii = static_cast<int>(std::floor((xx - rotated.info.origin.position.x) / 0.05));
            const int jj = static_cast<int>(std::floor((yy - rotated.info.origin.position.y) / 0.05));
            ++total;
            for (int k = 0; k < 9; ++k)
            {
                const int a = ii + k % 3 - 1;
                const int b = jj + k / 3 - 1;
                if (a >= 0 && b >= 0 && a < static_cast<int>(rotated.info.width) &&
                    b < static_cast<int>(rotated.info.height) && rotated.data[b * rotated.info.width + a] == 100)
                {
                    ++matched;
                    break;
                }
            }
        }
    }
    EXPECT_GT(total, 500);
    EXPECT_EQ(matched, total);
}

TEST(MapRotation, empty_map)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.resolution = 0.05;
    map.info.width = 50;
    map.info.height = 50;
    map.data.assign(2500, 0);
    EXPECT_FALSE(xju_slam::find_longest_line(xju_slam::map_to_image(map), 20.0).has_value());
}
