#include <gtest/gtest.h>

#include "xju_pnc/densify_path.hpp"

namespace
{
nav_msgs::msg::Path make_path(const std::vector<std::vector<double>>& points)
{
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    for (const auto& p : points)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = "map";
        pose.pose.position.x = p[0];
        pose.pose.position.y = p[1];
        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, p[2]);
        pose.pose.orientation = tf2::toMsg(q);
        path.poses.push_back(pose);
    }
    return path;
}

double max_gap(const nav_msgs::msg::Path& path)
{
    double gap = 0.0;
    for (size_t i = 1; i < path.poses.size(); ++i)
    {
        const auto& a = path.poses[i - 1].pose.position;
        const auto& b = path.poses[i].pose.position;
        gap = std::max(gap, std::hypot(b.x - a.x, b.y - a.y));
    }
    return gap;
}
} // namespace

TEST(DensifyPath, fill_gap)
{
    auto path = make_path({{0.0, 0.0, 0.0}, {0.05, 0.0, 0.0}, {0.05, 0.43, 0.4}, {0.05, 0.48, 0.4}});
    xju_pnc::densify_path(path, 0.1);
    ASSERT_EQ(path.poses.size(), 8u);
    EXPECT_LE(max_gap(path), 0.1);
    // 原来的点还在，补的点在两点的连线上，朝向均匀过渡
    EXPECT_DOUBLE_EQ(path.poses[1].pose.position.x, 0.05);
    EXPECT_DOUBLE_EQ(path.poses[6].pose.position.y, 0.43);
    EXPECT_DOUBLE_EQ(path.poses.back().pose.position.y, 0.48);
    for (int i = 2; i < 6; ++i)
    {
        EXPECT_DOUBLE_EQ(path.poses[i].pose.position.x, 0.05);
        EXPECT_NEAR(path.poses[i].pose.position.y, 0.43 * (i - 1) / 5, 1e-9);
        EXPECT_NEAR(tf2::getYaw(path.poses[i].pose.orientation), 0.4 * (i - 1) / 5, 1e-6);
        EXPECT_EQ(path.poses[i].header.frame_id, "map");
    }
}

// 朝向从 170 度转到 -170 度，要走 20 度的近路
TEST(DensifyPath, wrap_angle)
{
    auto path = make_path({{0.0, 0.0, 170.0 / 180.0 * M_PI}, {0.2, 0.0, -170.0 / 180.0 * M_PI}});
    xju_pnc::densify_path(path, 0.1);
    ASSERT_EQ(path.poses.size(), 3u);
    EXPECT_NEAR(std::fabs(tf2::getYaw(path.poses[1].pose.orientation)), M_PI, 1e-6);
}

TEST(DensifyPath, keep_dense_path)
{
    const auto dense = make_path({{0.0, 0.0, 0.0}, {0.1, 0.0, 0.0}, {0.1, 0.0, 1.0}, {0.1, 0.1, 1.0}});
    auto path = dense;
    xju_pnc::densify_path(path, 0.1);
    EXPECT_EQ(path, dense);

    for (const auto& points : std::vector<std::vector<std::vector<double>>>{{}, {{1.0, 2.0, 0.5}}})
    {
        const auto small = make_path(points);
        path = small;
        xju_pnc::densify_path(path, 0.1);
        EXPECT_EQ(path, small);
    }
}
