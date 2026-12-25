#include <gtest/gtest.h>

#include <fstream>
#include <string>

#include "xju_slam/range_relocate.hpp"

/*
    用仓库里的 simple 地图做一遍射线投射，生成一帧假激光，再检查重定位能不能找回真实位姿
*/
namespace
{
// 只读本仓库里 map_saver 存的 P5 格式地图，分辨率和原点与 simple.yaml 一致
nav_msgs::msg::OccupancyGrid load_simple_map()
{
    std::ifstream file(std::string(MAP_DIR) + "/simple.pgm", std::ios::binary);
    std::string magic, line;
    std::getline(file, magic);
    int width = 0, height = 0, max_value = 0;
    while (file.peek() == '#')
    {
        std::getline(file, line);
    }
    file >> width >> height >> max_value;
    file.get();
    std::vector<char> pixels(static_cast<size_t>(width) * height);
    file.read(pixels.data(), pixels.size());

    nav_msgs::msg::OccupancyGrid map;
    map.info.width = width;
    map.info.height = height;
    map.info.resolution = 0.05;
    map.info.origin.position.x = -50.0;
    map.info.origin.position.y = -50.0;
    map.data.assign(pixels.size(), -1);
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            const int value = static_cast<unsigned char>(pixels[static_cast<size_t>(r) * width + c]);
            map.data[static_cast<size_t>(height - 1 - r) * width + c] = value < 50 ? 100 : (value > 250 ? 0 : -1);
        }
    }
    return map;
}

int cell(const nav_msgs::msg::OccupancyGrid& map, double x, double y)
{
    const int i = static_cast<int>(std::floor((x - map.info.origin.position.x) / map.info.resolution));
    const int j = static_cast<int>(std::floor((y - map.info.origin.position.y) / map.info.resolution));
    if (i < 0 || j < 0 || i >= static_cast<int>(map.info.width) || j >= static_cast<int>(map.info.height))
    {
        return -2;
    }
    return map.data[static_cast<size_t>(j) * map.info.width + i];
}

// 从机器人位姿出发，用地图做射线投射
sensor_msgs::msg::LaserScan cast(const nav_msgs::msg::OccupancyGrid& map, const xju_slam::Pose2D& robot,
                                 const xju_slam::Pose2D& laser)
{
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = -M_PI;
    scan.angle_max = M_PI;
    scan.angle_increment = M_PI / 360.0;
    scan.range_min = 0.1;
    scan.range_max = 12.0;
    const double x = robot.x + laser.x * std::cos(robot.yaw) - laser.y * std::sin(robot.yaw);
    const double y = robot.y + laser.x * std::sin(robot.yaw) + laser.y * std::cos(robot.yaw);
    for (int i = 0; i < 720; ++i)
    {
        const double angle = robot.yaw + laser.yaw + scan.angle_min + i * scan.angle_increment;
        double range = scan.range_max;
        for (double r = 0.0; r < scan.range_max; r += 0.01)
        {
            const int value = cell(map, x + r * std::cos(angle), y + r * std::sin(angle));
            if (value == 100)
            {
                range = r;
                break;
            }
            if (value == -2)
            {
                break;
            }
        }
        scan.ranges.push_back(range);
    }
    return scan;
}
} // namespace

TEST(RangeRelocate, find_true_pose)
{
    const auto map = load_simple_map();
    ASSERT_GT(map.info.width, 0u);
    const xju_slam::Pose2D laser{0.29, 0.0, 0.0};
    // 几个不同位置，初值都故意给偏
    const std::vector<xju_slam::Pose2D> truths = {{0.0, 0.0, 0.0}, {0.0, 0.0, 1.2}, {0.0, 0.0, -2.8}};
    for (const auto& truth : truths)
    {
        ASSERT_EQ(cell(map, truth.x, truth.y), 0);
        const auto scan = cast(map, truth, laser);
        const xju_slam::Pose2D guess{truth.x + 0.6, truth.y - 0.45, truth.yaw + 0.3};
        const auto result = xju_slam::range_relocate(map, scan, laser, guess);
        ASSERT_TRUE(result.has_value());
        EXPECT_NEAR(result->pose.x, truth.x, 0.1);
        EXPECT_NEAR(result->pose.y, truth.y, 0.1);
        EXPECT_NEAR(std::remainder(result->pose.yaw - truth.yaw, 2.0 * M_PI), 0.0, 0.05);
        EXPECT_GT(result->score, result->beams / 2);
    }
}

// 激光安装位置不对，结果就会差出一段距离，说明不能写死
TEST(RangeRelocate, laser_offset_matters)
{
    const auto map = load_simple_map();
    const xju_slam::Pose2D truth{0.0, 0.0, 0.0};
    const auto scan = cast(map, truth, {0.29, 0.0, 0.0});
    const auto wrong = xju_slam::range_relocate(map, scan, {0.0, 0.0, 0.0}, truth);
    ASSERT_TRUE(wrong.has_value());
    EXPECT_NEAR(wrong->pose.x, 0.29, 0.1);
}

TEST(RangeRelocate, nothing_matched)
{
    const auto map = load_simple_map();
    // 一帧全是超量程的激光
    sensor_msgs::msg::LaserScan scan;
    scan.angle_min = -M_PI;
    scan.angle_increment = M_PI / 360.0;
    scan.range_min = 0.1;
    scan.range_max = 12.0;
    scan.ranges.assign(720, 12.0);
    EXPECT_FALSE(xju_slam::range_relocate(map, scan, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}).has_value());
    scan.ranges.assign(720, std::numeric_limits<float>::infinity());
    EXPECT_FALSE(xju_slam::range_relocate(map, scan, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}).has_value());
}
