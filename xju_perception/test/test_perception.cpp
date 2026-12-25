#include <gtest/gtest.h>

#include <cmath>
#include <random>

#include "xju_perception/bounding_box.hpp"
#include "xju_perception/point_cloud_filter.hpp"
#include "xju_perception/segment.hpp"
#include "xju_perception/tracking.hpp"

using namespace xju_perception;

namespace
{
void add_point(PointCloud& cloud, double x, double y, double z)
{
    pcl::PointXYZI p;
    p.x = static_cast<float>(x);
    p.y = static_cast<float>(y);
    p.z = static_cast<float>(z);
    p.intensity = 1.0f;
    cloud.push_back(p);
}

// 照着原来的写法两两比较、一层层往外扩，用来核对 db_scan 的结果
std::vector<PointCloud> brute_force(const PointCloud& cloud, double eps, int min_pts)
{
    const int n = static_cast<int>(cloud.size());
    const float eps2 = static_cast<float>(eps * eps);
    std::vector<std::vector<int>> neighbors(n);
    for (int i = 0; i < n; ++i)
    {
        for (int j = 0; j < n; ++j)
        {
            const float dx = cloud[i].x - cloud[j].x;
            const float dy = cloud[i].y - cloud[j].y;
            if (i != j && dx * dx + dy * dy < eps2)
            {
                neighbors[i].push_back(j);
            }
        }
    }
    std::vector<int> cluster(n, -1);
    int number = 0;
    for (int i = 0; i < n; ++i)
    {
        if (cluster[i] >= 0 || static_cast<int>(neighbors[i].size()) < min_pts)
        {
            continue;
        }
        std::vector<int> stack = {i};
        cluster[i] = number;
        while (!stack.empty())
        {
            const int k = stack.back();
            stack.pop_back();
            for (const int j : neighbors[k])
            {
                if (cluster[j] < 0)
                {
                    cluster[j] = number;
                    stack.push_back(j);
                }
            }
        }
        ++number;
    }
    std::vector<PointCloud> result(number);
    for (int i = 0; i < n; ++i)
    {
        if (cluster[i] >= 0)
        {
            result[cluster[i]].push_back(cloud[i]);
        }
    }
    return result;
}

TrackingObject make_object(double x, double y)
{
    TrackingObject object;
    object.label = "Obstacle";
    object.pose.position.x = x;
    object.pose.position.y = y;
    object.pose.orientation.w = 1.0;
    return object;
}
} // namespace

TEST(PointCloudFilter, range)
{
    PointCloud cloud;
    add_point(cloud, 0.1, 0.1, 0.0); // 自己的车身
    add_point(cloud, 0.1, 0.5, 0.0);
    add_point(cloud, 5.0, 5.0, 0.0); // 太远
    add_point(cloud, NAN, 1.0, 0.0);
    add_point(cloud, 1.0, 1.0, INFINITY);
    const auto result = remove_by_range(cloud, 0.0, 6.0, 0.2);
    ASSERT_EQ(result.size(), 1u);
    EXPECT_FLOAT_EQ(result[0].y, 0.5f);
}

// 有一点坡度的地面上放一个箱子
TEST(PointCloudFilter, ground)
{
    const GroundParam param;
    PointCloud cloud;
    int ground_num = 0;
    int box_num = 0;
    for (double angle = -180.0; angle <= 180.0; angle += 0.5) // 包含正好 360 度的方向
    {
        for (double r = 0.8; r < 6.0; r += 0.3)
        {
            const double x = r * std::cos(angle * M_PI / 180.0);
            const double y = r * std::sin(angle * M_PI / 180.0);
            if (x > 2.0 && x < 3.0 && std::abs(y) < 0.5)
            {
                continue;
            }
            add_point(cloud, x, y, -param.sensor_height + 0.02 * x);
            ++ground_num;
        }
    }
    for (double y = -0.5; y <= 0.5; y += 0.05)
    {
        for (double z = 0.2; z < 0.7; z += 0.07) // 16 线激光在 2 m 处相邻两线差不多隔 7 cm
        {
            add_point(cloud, 2.0, y, -param.sensor_height + z);
            ++box_num;
        }
    }
    add_point(cloud, 1.0, 0.0, 2.0); // 太高的点两边都不要
    const auto [ground, non_ground] = GroundFilter(param).process(cloud);
    EXPECT_EQ(static_cast<int>(ground.size() + non_ground.size()), ground_num + box_num);
    int box_found = 0;
    for (const auto& p : non_ground)
    {
        box_found += std::abs(p.x - 2.0) < 1e-3 && std::abs(p.y) < 0.51;
    }
    EXPECT_GT(box_found, box_num * 0.95);
    EXPECT_GT(static_cast<double>(ground.size()), ground_num * 0.95);
}

TEST(Segment, same_as_brute_force)
{
    std::mt19937 generator(1);
    for (int round = 0; round < 60; ++round)
    {
        PointCloud cloud;
        std::uniform_real_distribution<double> area(-5.0, 5.0);
        // 几个疏密不同的团，再撒一些噪声点
        for (int k = 0; k < 5; ++k)
        {
            std::normal_distribution<double> x(area(generator), 0.1 + 0.1 * k), y(area(generator), 0.3);
            for (int i = 0; i < 4 + 20 * (k + round % 4); ++i)
            {
                add_point(cloud, x(generator), y(generator), 0.0);
            }
        }
        for (int i = 0; i < 40; ++i)
        {
            add_point(cloud, area(generator), area(generator), 0.0);
        }
        const auto expect = brute_force(cloud, 0.5, 5);
        const auto result = db_scan(cloud, 0.5, 5);
        ASSERT_EQ(result.size(), expect.size());
        for (size_t i = 0; i < expect.size(); ++i)
        {
            ASSERT_EQ(result[i].size(), expect[i].size());
            for (size_t j = 0; j < expect[i].size(); ++j)
            {
                ASSERT_FLOAT_EQ(result[i][j].x, expect[i][j].x);
            }
        }
    }
    EXPECT_TRUE(db_scan(PointCloud(), 0.5, 5).empty());
}

TEST(BoundingBox, rectangle)
{
    // 2 m x 1 m 的矩形，中心 (3, 1)，转 0.4 rad，只看得到相邻两条边（L 形）
    PointCloud cloud;
    auto add = [&](double u, double v)
    { add_point(cloud, 3 + u * std::cos(0.4) - v * std::sin(0.4), 1 + u * std::sin(0.4) + v * std::cos(0.4), 0.3); };
    for (double u = -1.0; u <= 1.0; u += 0.05)
    {
        add(u, -0.5);
    }
    for (double v = -0.5; v <= 0.5; v += 0.05)
    {
        add(-1.0, v);
    }
    add_point(cloud, 3, 1, -0.2);
    const auto box = make_cuboid(cloud);
    ASSERT_EQ(box.vertices.size(), 4u);
    EXPECT_NEAR(box.top, 0.3, 1e-6);
    EXPECT_NEAR(box.bottom, -0.2, 1e-6);
    const double a = std::hypot(box.vertices[1].x - box.vertices[0].x, box.vertices[1].y - box.vertices[0].y);
    const double b = std::hypot(box.vertices[2].x - box.vertices[1].x, box.vertices[2].y - box.vertices[1].y);
    EXPECT_NEAR(std::max(a, b), 2.0, 0.06);
    EXPECT_NEAR(std::min(a, b), 1.0, 0.06);
    double cx = 0.0, cy = 0.0;
    for (const auto& v : box.vertices)
    {
        cx += v.x / 4;
        cy += v.y / 4;
    }
    EXPECT_NEAR(cx, 3.0, 0.05);
    EXPECT_NEAR(cy, 1.0, 0.05);
}

// 点很少、共线、重合时不能崩溃
TEST(BoundingBox, degenerate)
{
    PointCloud cloud;
    add_point(cloud, 1, 1, 0);
    EXPECT_EQ(make_cuboid(cloud).vertices.size(), 4u);
    add_point(cloud, 1, 1, 0);
    EXPECT_EQ(make_cuboid(cloud).vertices.size(), 4u);
    add_point(cloud, 2, 2, 0);
    add_point(cloud, 3, 3, 0);
    const auto box = make_cuboid(cloud);
    ASSERT_EQ(box.vertices.size(), 4u);
    for (const auto& v : box.vertices)
    {
        EXPECT_TRUE(std::isfinite(v.x) && std::isfinite(v.y));
    }
}

// 一个匀速走、一个不动，速度要估得准，编号不能变
TEST(Tracking, moving_and_static)
{
    Tracking tracking;
    std::mt19937 generator(2);
    std::normal_distribution<double> noise(0.0, 0.02);
    uint32_t moving_id = 0;
    for (int i = 0; i < 80; ++i)
    {
        const double t = 0.1 * i;
        const auto result = tracking.process({make_object(-3.0 + 0.8 * t + noise(generator), 1.0 + noise(generator)),
                                              make_object(2.0 + noise(generator), -2.0 + noise(generator))},
                                             10.0 + t);
        if (i < 30)
        {
            continue;
        }
        ASSERT_EQ(result.size(), 2u);
        const auto& moving = result[0].pose.position.y > 0 ? result[0] : result[1];
        const auto& fixed = result[0].pose.position.y > 0 ? result[1] : result[0];
        if (i == 30)
        {
            moving_id = moving.id;
        }
        EXPECT_EQ(moving.id, moving_id);
        EXPECT_TRUE(moving.velocity_reliable);
        EXPECT_NEAR(moving.velocity.linear.x, 0.8, 0.2);
        EXPECT_NEAR(moving.velocity.linear.y, 0.0, 0.2);
        EXPECT_NEAR(moving.pose.position.x, -3.0 + 0.8 * t, 0.15);
        EXPECT_LT(std::hypot(fixed.velocity.linear.x, fixed.velocity.linear.y), 0.3);
    }
}

// 短时间丢失后找回来，编号不变；丢太久就删掉
TEST(Tracking, lost_and_found)
{
    Tracking tracking;
    std::vector<TrackingObject> result;
    double t = 0.0;
    double x = 0.0;
    auto step = [&](bool visible)
    {
        t += 0.1;
        x += 0.05;
        result = tracking.process(
            visible ? std::vector<TrackingObject>{make_object(x, 0.0)} : std::vector<TrackingObject>{}, t);
    };
    for (int i = 0; i < 20; ++i)
    {
        step(true);
    }
    ASSERT_EQ(result.size(), 1u);
    const auto id = result[0].id;
    for (int i = 0; i < 3; ++i)
    {
        step(false);
    }
    for (int i = 0; i < 3; ++i)
    {
        step(true);
    }
    ASSERT_EQ(result.size(), 1u);
    EXPECT_EQ(result[0].id, id);
    for (int i = 0; i < 10; ++i)
    {
        step(false);
    }
    EXPECT_EQ(tracking.get_target_num(), 0u);
    EXPECT_TRUE(result.empty());
}

// 仿真重置，时间倒退
TEST(Tracking, time_jump)
{
    Tracking tracking;
    tracking.process({make_object(0, 0)}, 100.0);
    tracking.process({make_object(0, 0)}, 100.1);
    EXPECT_EQ(tracking.process({make_object(1, 0)}, 0.1).size(), 1u);
    EXPECT_EQ(tracking.get_target_num(), 1u);
    EXPECT_TRUE(tracking.process({make_object(1, 0)}, 0.1).empty()); // 时间戳重复
}
