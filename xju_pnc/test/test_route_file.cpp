#include <gtest/gtest.h>
#include <unistd.h>

#include <filesystem>
#include <fstream>

#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "xju_pnc/costmap_view.hpp"
#include "xju_pnc/route_file.hpp"

class RouteFileTest: public ::testing::Test
{
protected:
    void SetUp() override
    {
        dir = std::filesystem::temp_directory_path() / ("xju_pnc_test_" + std::to_string(::getpid()));
    }
    void TearDown() override
    {
        std::filesystem::remove_all(dir);
    }
    std::filesystem::path dir;
};

TEST_F(RouteFileTest, write_and_read_path)
{
    std::vector<nav_msgs::msg::Path> paths(2);
    for (int i = 0; i < 5; ++i)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.pose.position.x = 0.1 * i;
        pose.pose.position.y = -0.2 * i;
        pose.pose.orientation.z = std::sin(0.3 * i / 2);
        pose.pose.orientation.w = std::cos(0.3 * i / 2);
        paths[i < 3 ? 0 : 1].poses.push_back(pose);
    }
    const std::string file = (dir / "path" / "demo").string(); // 目录不存在时自动创建
    ASSERT_TRUE(xju_pnc::write_path_file(file, paths));
    const auto result = xju_pnc::read_path_file(file, "map");
    ASSERT_EQ(result.size(), 2u);
    EXPECT_EQ(result.front().poses.size(), 3u);
    EXPECT_EQ(result.back().poses.size(), 2u);
    EXPECT_EQ(result.front().poses[0].header.frame_id, "map");
    EXPECT_NEAR(result.back().poses[1].pose.position.y, -0.8, 1e-5);
    EXPECT_NEAR(tf2::getYaw(result.back().poses[1].pose.orientation), 1.2, 1e-5);
    EXPECT_TRUE(xju_pnc::read_path_file((dir / "nothing").string(), "map").empty());
}

// xju_slam 自带的示例路径都能读
TEST_F(RouteFileTest, sample_paths)
{
    int number = 0;
    for (const auto& entry : std::filesystem::directory_iterator(PATH_DIR))
    {
        const auto routes = xju_pnc::read_path_file(entry.path().string(), "map");
        EXPECT_FALSE(routes.empty()) << entry.path();
        ++number;
    }
    EXPECT_EQ(number, 4);
}

TEST_F(RouteFileTest, traffic_route)
{
    const std::string file = (dir / "map" / "demo_traffic_route.txt").string();
    std::vector<geometry_msgs::msg::PointStamped> points(3);
    EXPECT_FALSE(xju_pnc::append_traffic_route(file, points)); // 奇数个点
    EXPECT_FALSE(xju_pnc::append_traffic_route(file, {}));
    points.resize(4);
    points[1].point.x = 5.0;
    points[2].point.x = -1.5;
    ASSERT_TRUE(xju_pnc::append_traffic_route(file, points));
    std::ofstream(file, std::ios::app) << "1 2 === 3 4 0 1\n\n乱写的一行\n";
    const auto lines = xju_pnc::read_traffic_route(file);
    ASSERT_EQ(lines.size(), 3u);
    EXPECT_DOUBLE_EQ(lines[0].b.x, 5.0);
    EXPECT_DOUBLE_EQ(lines[1].a.x, -1.5);
    EXPECT_TRUE(lines[1].go_list.empty());
    EXPECT_EQ(lines[2].go_list, (std::vector<int>{0, 1}));
}

// Nav2 发布代价地图时的换算表，照抄 nav2_costmap_2d/src/costmap_2d_publisher.cpp
TEST(CostmapView, cost_translation)
{
    EXPECT_EQ(xju_pnc::CostmapView::to_cost(0), 0);
    EXPECT_EQ(xju_pnc::CostmapView::to_cost(99), 253);
    EXPECT_EQ(xju_pnc::CostmapView::to_cost(100), 254);
    EXPECT_EQ(xju_pnc::CostmapView::to_cost(-1), 255);
    for (int cost = 1; cost < 253; ++cost)
    {
        const int value = 1 + (97 * (cost - 1)) / 251;
        EXPECT_NEAR(xju_pnc::CostmapView::to_cost(static_cast<int8_t>(value)), cost, 3);
    }
}

TEST(CostmapView, update)
{
    xju_pnc::CostmapView view;
    EXPECT_TRUE(view.empty());
    EXPECT_EQ(view.cost(0, 0), 255);
    map_msgs::msg::OccupancyGridUpdate update;
    update.width = 2;
    update.height = 1;
    update.data = {100, 99};
    view.update_map(update); // 还没有整张地图，忽略

    nav_msgs::msg::OccupancyGrid grid;
    grid.info.resolution = 0.5;
    grid.info.width = 4;
    grid.info.height = 3;
    grid.info.origin.position.x = -1.0;
    grid.info.origin.position.y = -1.0;
    grid.data.assign(12, 0);
    view.set_map(grid);
    update.x = 2;
    update.y = 1;
    view.update_map(update);
    EXPECT_EQ(view.cost(0.1, -0.4), 254);
    EXPECT_EQ(view.cost(0.6, -0.4), 253);
    EXPECT_EQ(view.cost(-0.1, -0.4), 0);
    EXPECT_EQ(view.cost(1.1, -0.4), 255); // 地图外面
    EXPECT_EQ(view.cost(-1.01, 0.0), 255);
    update.x = 3; // 超出范围的更新忽略
    view.update_map(update);
    EXPECT_EQ(view.cost(0.6, -0.4), 253);
}
