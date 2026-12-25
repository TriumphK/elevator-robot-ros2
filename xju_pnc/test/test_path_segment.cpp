#include <gtest/gtest.h>

#include "xju_pnc/path_segment.hpp"
#include "xju_pnc/route_file.hpp"

using Poses = std::vector<geometry_msgs::msg::PoseStamped>;

namespace
{
geometry_msgs::msg::PoseStamped make_pose(double x, double y, double yaw)
{
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    tf2::Quaternion qtn;
    qtn.setRPY(0, 0, yaw);
    pose.pose.orientation = tf2::toMsg(qtn);
    return pose;
}

// 半径 2 m 的圆，走 laps 圈
Poses make_circle(double laps)
{
    Poses poses;
    for (double a = 0.0; a <= laps * 2.0 * M_PI + 1e-6; a += 0.025)
    {
        poses.push_back(make_pose(2.0 * std::cos(a), 2.0 * std::sin(a), a + M_PI / 2.0));
    }
    return poses;
}

// 照着状态机的做法一段一段走完，返回段数，同时检查每一段中途不会提前满足到达条件
int count_segments(const Poses& poses)
{
    int count = 0;
    for (size_t start = 0; start + 1 < poses.size(); ++count)
    {
        const size_t end = xju_pnc::segment_end(poses, start, poses[start].pose);
        EXPECT_GT(end, start);
        double left = 0.0;
        for (size_t i = end; i > start; --i)
        {
            left += std::hypot(poses[i].pose.position.x - poses[i - 1].pose.position.x,
                               poses[i].pose.position.y - poses[i - 1].pose.position.y);
            const double dist = std::hypot(poses[end].pose.position.x - poses[i - 1].pose.position.x,
                                           poses[end].pose.position.y - poses[i - 1].pose.position.y);
            const double diff = std::abs(std::remainder(
                tf2::getYaw(poses[end].pose.orientation) - tf2::getYaw(poses[i - 1].pose.orientation), 2.0 * M_PI));
            // 和 nav2.yaml 里 goal_checker 的容差一致
            EXPECT_FALSE(left > 1.0 && dist < 0.2 && diff < 0.1)
                << "point " << i - 1 << " is already at the end " << end;
        }
        start = end;
    }
    return count;
}
} // namespace

TEST(PathSegment, straight_line_is_one_segment)
{
    Poses poses;
    for (int i = 0; i <= 100; ++i)
    {
        poses.push_back(make_pose(0.05 * i, 0.0, 0.0));
    }
    EXPECT_EQ(xju_pnc::segment_end(poses, 0, poses[0].pose), 100u);
    EXPECT_EQ(xju_pnc::segment_end(poses, 98, poses[98].pose), 100u);
    EXPECT_EQ(xju_pnc::segment_end(poses, 99, poses[99].pose), 100u);
}

// 首尾相接的路径，起点就在终点上，要分成两段
TEST(PathSegment, closed_loop)
{
    const auto poses = make_circle(1.0);
    const size_t end = xju_pnc::segment_end(poses, 0, poses[0].pose);
    EXPECT_LT(end, poses.size() - 1);
    EXPECT_GT(end, poses.size() * 9 / 10);
    EXPECT_EQ(count_segments(poses), 2);
}

TEST(PathSegment, several_laps)
{
    const int count = count_segments(make_circle(3.0));
    EXPECT_GE(count, 3);
    EXPECT_LE(count, 5);
}

// 相邻两行方向相反，只隔 0.25 m，不用分段
TEST(PathSegment, zigzag_is_one_segment)
{
    Poses poses;
    for (int row = 0; row < 6; ++row)
    {
        for (int i = 0; i <= 40; ++i)
        {
            const double x = 0.05 * (row % 2 == 0 ? i : 40 - i);
            poses.push_back(make_pose(x, 0.25 * row, row % 2 == 0 ? 0.0 : M_PI));
        }
    }
    EXPECT_EQ(count_segments(poses), 1);
}

// 机器人已经停在终点旁边，但是路还没走
TEST(PathSegment, robot_is_near_the_end)
{
    const auto poses = make_circle(0.97);
    EXPECT_EQ(xju_pnc::segment_end(poses, 0, make_pose(2.0, 5.0, 0.0).pose), poses.size() - 1);
    EXPECT_LT(xju_pnc::segment_end(poses, 0, poses.back().pose), poses.size() - 1);
}

TEST(PathSegment, recorded_paths)
{
    for (const std::string name :
         {"path_20221111_211934", "path_20221111_212108", "path_20221111_220337", "path_20230103_145259"})
    {
        const auto routes = xju_pnc::read_path_file(std::string(PATH_DIR) + "/" + name, "map");
        ASSERT_FALSE(routes.empty()) << name;
        for (const auto& route : routes)
        {
            EXPECT_LE(count_segments(route.poses), 12) << name;
        }
    }
}
