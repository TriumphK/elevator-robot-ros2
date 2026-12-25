#include <gtest/gtest.h>
#include <unistd.h>
#include <filesystem>
#include <fstream>

#include "amcl3d/grid3d.hpp"
#include "amcl3d/particle_filter.hpp"
#include "amcl3d/point_cloud_tools.hpp"

/*
    用一个 6 m x 4 m x 2 m 的带隔墙的房间做八叉树地图，检查地图读取、点云权重和粒子滤波
    ---原来的测试依赖的 mapfile_complete.bt 没有随源码发布，所以地图在测试里现造
*/
namespace
{
const double kRes = 0.1;

std::vector<octomap::point3d> room_points()
{
    std::vector<octomap::point3d> points;
    for (double z = 0.05; z < 2.0; z += kRes)
    {
        for (double x = 0.05; x < 6.0; x += kRes)
        {
            points.emplace_back(x, 0.05, z);
            points.emplace_back(x, 3.95, z);
        }
        for (double y = 0.05; y < 4.0; y += kRes)
        {
            points.emplace_back(0.05, y, z);
            points.emplace_back(5.95, y, z);
        }
        // 隔墙，让房间不对称
        for (double y = 0.05; y < 1.5; y += kRes)
        {
            points.emplace_back(2.05, y, z);
        }
    }
    return points;
}

// 机器人在 (x, y, z, a) 时看到的点云，坐标在 base_link 下
pcl::PointCloud<pcl::PointXYZ>::Ptr scan_from(double x, double y, double z, double a)
{
    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (const auto& p : room_points())
    {
        const double dx = p.x() - x;
        const double dy = p.y() - y;
        cloud->push_back(pcl::PointXYZ(cos(a) * dx + sin(a) * dy, -sin(a) * dx + cos(a) * dy, p.z() - z));
    }
    return cloud;
}
} // namespace

class Amcl3dTest: public ::testing::Test
{
protected:
    void SetUp() override
    {
        dir = std::filesystem::temp_directory_path() / ("amcl3d_test_" + std::to_string(::getpid()));
        std::filesystem::create_directories(dir);
        map_path = (dir / "room.bt").string();
        octomap::OcTree tree(kRes);
        for (const auto& p : room_points())
        {
            tree.updateNode(p, true);
        }
        ASSERT_TRUE(tree.writeBinary(map_path));
    }

    void TearDown() override
    {
        std::filesystem::remove_all(dir);
    }

    std::filesystem::path dir;
    std::string map_path;
};

TEST_F(Amcl3dTest, open_map)
{
    amcl3d::Grid3d grid;
    sensor_msgs::msg::PointCloud2 cloud;
    EXPECT_FALSE(grid.buildMapPointCloudMsg(cloud));
    EXPECT_FALSE(grid.open((dir / "missing.bt").string(), 0.05));

    // 空文件不能当成地图
    std::ofstream((dir / "empty.bt").string());
    EXPECT_FALSE(grid.open((dir / "empty.bt").string(), 0.05));

    ASSERT_TRUE(grid.open(map_path, 0.05));
    EXPECT_TRUE(grid.buildMapPointCloudMsg(cloud));
    // 墙角的点有重复，去重之后和八叉树的占据栅格数一致
    auto info = amcl3d::computePointCloud(amcl3d::openOcTree(map_path));
    EXPECT_EQ(cloud.width * cloud.height, info->cloud->size());
    EXPECT_NEAR(info->octo_max_x - info->octo_min_x, 6.0, 1e-6);
    EXPECT_NEAR(info->octo_max_y - info->octo_min_y, 4.0, 1e-6);
    EXPECT_NEAR(info->octo_max_z - info->octo_min_z, 2.0, 1e-6);

    EXPECT_TRUE(grid.isIntoMap(1.0, 1.0, 1.0));
    EXPECT_FALSE(grid.isIntoMap(-100.0, -100.0, -100.0));
}

TEST_F(Amcl3dTest, grid_slice)
{
    amcl3d::Grid3d grid;
    nav_msgs::msg::OccupancyGrid msg;
    EXPECT_FALSE(grid.buildGridSliceMsg(0.5, msg));
    ASSERT_TRUE(grid.open(map_path, 0.05));
    EXPECT_FALSE(grid.buildGridSliceMsg(-100.0, msg));
    ASSERT_TRUE(grid.buildGridSliceMsg(0.5, msg));
    EXPECT_EQ(msg.info.width, 60u);
    EXPECT_EQ(msg.info.height, 40u);
}

// 每个栅格到最近占据点的距离，和逐点穷举的结果比较。地图里有零散的点，也有合并成大叶子的实心块
TEST_F(Amcl3dTest, grid_distance)
{
    octomap::OcTree tree(kRes);
    std::srand(1);
    for (int i = 0; i < 60; ++i)
    {
        tree.updateNode(octomap::point3d(0.05 + kRes * (std::rand() % 25), 0.05 + kRes * (std::rand() % 17),
                                         0.05 + kRes * (std::rand() % 11)),
                        true);
    }
    for (double x = 0.85; x < 1.6; x += kRes)
    {
        for (double y = 0.05; y < 0.8; y += kRes)
        {
            for (double z = 0.05; z < 0.8; z += kRes)
            {
                tree.updateNode(octomap::point3d(x, y, z), true);
            }
        }
    }
    ASSERT_TRUE(tree.writeBinary(map_path));
    auto info = amcl3d::computePointCloud(amcl3d::openOcTree(map_path));
    const auto grid = amcl3d::computeGrid(info, 0.05);
    ASSERT_EQ(grid->grid.size(), static_cast<size_t>(grid->size_x) * grid->size_y * grid->size_z);
    // 实心块确实合并成了大叶子
    EXPECT_LT(info->cloud->size(), 60u + 512u);
    double max_error = 0.0;
    for (uint32_t i = 0; i < grid->grid.size(); ++i)
    {
        const double x = info->octo_min_x + kRes * (i % grid->step_y);
        const double y = info->octo_min_y + kRes * (i % grid->step_z / grid->step_y);
        const double z = info->octo_min_z + kRes * (i / grid->step_z);
        double nearest = 1e9;
        for (const auto& p : info->cloud->points)
        {
            nearest = std::min(nearest, std::pow(p.x - x, 2) + std::pow(p.y - y, 2) + std::pow(p.z - z, 2));
        }
        max_error = std::max(max_error, std::abs(nearest - grid->grid[i].dist));
    }
    EXPECT_LT(max_error, 1e-5);
}

// 同一个文件换成大一圈的地图，重新打开以后用的是新地图
TEST_F(Amcl3dTest, change_map)
{
    amcl3d::Grid3d grid;
    ASSERT_TRUE(grid.open(map_path, 0.05));
    EXPECT_FALSE(grid.isIntoMap(7.0, 4.5, 1.0));

    octomap::OcTree tree(kRes);
    for (double x = 0.05; x < 8.0; x += kRes)
    {
        tree.updateNode(octomap::point3d(x, 0.05, 0.05), true);
        tree.updateNode(octomap::point3d(x, 4.95, 1.05), true);
    }
    ASSERT_TRUE(tree.writeBinary(map_path));
    ASSERT_TRUE(grid.open(map_path, 0.05));
    EXPECT_TRUE(grid.isIntoMap(7.0, 4.5, 1.0));
    nav_msgs::msg::OccupancyGrid msg;
    ASSERT_TRUE(grid.buildGridSliceMsg(0.5, msg));
    EXPECT_EQ(msg.info.width, 80u);
    EXPECT_EQ(msg.info.height, 50u);
}

// 真实位姿的权重应该比偏开的位姿大
TEST_F(Amcl3dTest, cloud_weight)
{
    amcl3d::Grid3d grid;
    ASSERT_TRUE(grid.open(map_path, 0.05));
    const auto cloud = scan_from(3.0, 2.0, 1.0, 0.3);
    const float truth = grid.computeCloudWeight(cloud, 3.0, 2.0, 1.0, 0, 0, 0.3);
    EXPECT_GT(truth, 0.0f);
    EXPECT_GT(truth, grid.computeCloudWeight(cloud, 3.4, 2.0, 1.0, 0, 0, 0.3));
    EXPECT_GT(truth, grid.computeCloudWeight(cloud, 3.0, 2.4, 1.0, 0, 0, 0.3));
    EXPECT_GT(truth, grid.computeCloudWeight(cloud, 3.0, 2.0, 1.0, 0, 0, 0.6));
}

TEST_F(Amcl3dTest, particle_filter_converge)
{
    amcl3d::Grid3d grid;
    ASSERT_TRUE(grid.open(map_path, 0.05));
    const auto cloud = scan_from(3.0, 2.0, 1.0, 0.3);
    amcl3d::ParticleFilter filter;
    EXPECT_FALSE(filter.isInitialized());
    // 初值偏 0.2 m、0.15 rad
    filter.init(3000, 3.2, 1.8, 1.0, 0.45, 0.2, 0.2, 0.02, 0.15);
    EXPECT_TRUE(filter.isInitialized());
    for (int i = 0; i < 20; ++i)
    {
        // 预测里只加噪声
        filter.predict(1.0, 1.0, 1.0, 1.0, 0.0, 0.0, 0.0, 0.0);
        filter.update(grid, cloud, {}, 1.0, 0.5, 0.0, 0.0);
        filter.resample();
    }
    const auto mean = filter.getMean();
    EXPECT_NEAR(mean.x, 3.0, 0.1);
    EXPECT_NEAR(mean.y, 2.0, 0.1);
    EXPECT_NEAR(mean.a, 0.3, 0.05);
}

// 预测只移动粒子，均值要等更新之后才变
TEST_F(Amcl3dTest, predict)
{
    amcl3d::ParticleFilter filter;
    filter.init(600, 2.87, 1.64, 0.21, 0.144, 0.05, 0.05, 0.05, 0.1);
    const auto before = filter.getMean();
    filter.predict(0.1, 0.1, 0.1, 0.3, -0.067, -0.006, 0.13, 0.052);
    const auto after = filter.getMean();
    EXPECT_FLOAT_EQ(before.x, after.x);
    EXPECT_FLOAT_EQ(before.a, after.a);
}

// 点云匹配不上、也没有测距数据时，均值退回到里程计的预测值，而不是地图原点
TEST_F(Amcl3dTest, no_measurement)
{
    amcl3d::Grid3d grid;
    ASSERT_TRUE(grid.open(map_path, 0.05));
    amcl3d::ParticleFilter filter;
    filter.init(600, 3.0, 2.0, 1.0, 0.0, 0.05, 0.05, 0.05, 0.05);
    filter.predict(0.1, 0.1, 0.1, 0.1, 0.5, 0.0, 0.0, 0.0);
    pcl::PointCloud<pcl::PointXYZ>::Ptr empty(new pcl::PointCloud<pcl::PointXYZ>);
    filter.update(grid, empty, {}, 0.5, 0.5, 0.0, 0.0);
    const auto mean = filter.getMean();
    EXPECT_NEAR(mean.x, 3.5, 0.05);
    EXPECT_NEAR(mean.y, 2.0, 0.05);
}
