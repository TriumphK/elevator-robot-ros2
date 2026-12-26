#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

#include "xju_elevator/collision_brake.hpp"

using namespace xju_elevator;

namespace
{
/*
    测试用的场景：几个半径 0.18 m 的人，几段墙。激光装在车头前面 0.29 m，看得到前面 270 度
*/
class BrakeTest: public ::testing::Test
{
protected:
    static constexpr double PERSON_RADIUS = 0.18;
    const Pose2D laser{0.29, 0.0, 0.0};

    sensor_msgs::msg::LaserScan make_scan() const
    {
        sensor_msgs::msg::LaserScan scan;
        scan.angle_min = -2.356F;
        scan.angle_increment = 0.0087F;
        scan.range_min = 0.02F;
        scan.range_max = 10.0F;
        const Pose2D origin = compose(robot, laser);
        for (int i = 0; i < 542; ++i)
        {
            const double angle = origin.yaw + scan.angle_min + i * scan.angle_increment;
            const double dx = std::cos(angle);
            const double dy = std::sin(angle);
            double range = std::numeric_limits<double>::infinity();
            for (const Point2D& person : people)
            {
                const double x = person.x - origin.x;
                const double y = person.y - origin.y;
                const double along = x * dx + y * dy;
                const double aside = x * dy - y * dx;
                if (along > 0.0 && std::fabs(aside) < PERSON_RADIUS)
                {
                    range = std::min(range, along - std::sqrt(PERSON_RADIUS * PERSON_RADIUS - aside * aside));
                }
            }
            for (const auto& [a, b] : walls)
            {
                const double ex = b.x - a.x;
                const double ey = b.y - a.y;
                const double det = dy * ex - dx * ey;
                const double r = ((a.y - origin.y) * ex - (a.x - origin.x) * ey) / det;
                const double s = ((a.y - origin.y) * dx - (a.x - origin.x) * dy) / det;
                if (std::fabs(det) > 1e-9 && r > 0.0 && s >= 0.0 && s <= 1.0)
                {
                    range = std::min(range, r);
                }
            }
            // sparse 时像三维激光切出来的一样，一半的方向没有数据
            const bool missing = sparse && i % 2 == 0;
            scan.ranges.push_back(missing ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(range));
        }
        return scan;
    }

    // 过 dt 秒再看一眼
    void look(double dt = 0.1)
    {
        time += dt;
        brake.set_scan(make_scan(), laser, robot, time);
    }

    void add_room(double size)
    {
        const std::vector<Point2D> corners{{-size, -size}, {size, -size}, {size, size}, {-size, size}};
        for (size_t i = 0; i < corners.size(); ++i)
        {
            walls.emplace_back(corners[i], corners[(i + 1) % corners.size()]);
        }
    }

    CollisionBrake brake;
    bool sparse = false;
    Pose2D robot;
    std::vector<Point2D> people;
    std::vector<std::pair<Point2D, Point2D>> walls;
    double time = 0.0;
};
} // namespace

// 前面没有东西、离得远、在旁边，都不减速
TEST_F(BrakeTest, FreeWay)
{
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 1.0);
    people = {{1.6, 0.0}};
    look();
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 1.0);
    people = {{0.4, 0.5}};
    look();
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 1.0);
}

// 越近越慢，到 margin 就停下；停着和往后退不受影响
TEST_F(BrakeTest, SlowDownInFront)
{
    double last = 1.0;
    for (const double gap : {0.40, 0.30, 0.20, 0.10})
    {
        people = {{0.3 + gap + PERSON_RADIUS, 0.0}};
        look();
        const double scale = brake.get_scale(0.6, 0.0);
        EXPECT_LT(scale, last);
        EXPECT_LE(0.6 * scale * 0.8, gap - 0.05 + 1e-3);
        last = scale;
    }
    people = {{0.3 + 0.04 + PERSON_RADIUS, 0.0}};
    look();
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 0.0);
    EXPECT_DOUBLE_EQ(brake.get_scale(-0.2, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(brake.get_scale(0.0, 0.0), 1.0);
}

// 有人贴着车的左前角：往左转会扫到他，往右转可以
TEST_F(BrakeTest, TurnBesidePerson)
{
    people = {{0.2, 0.2 + 0.08 + PERSON_RADIUS}};
    look();
    EXPECT_LT(brake.get_scale(0.0, 0.8), 0.5);
    EXPECT_DOUBLE_EQ(brake.get_scale(0.0, -0.8), 1.0);
}

// 贴着墙平行走、从 0.9 m 宽的门中间过去、在轿厢里原地掉头，都不受影响
TEST_F(BrakeTest, NarrowPlaces)
{
    walls = {{{-1.0, 0.24}, {2.0, 0.24}}};
    look();
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 1.0);

    walls = {{{0.5, 0.45}, {0.5, 1.0}}, {{0.5, -0.45}, {0.5, -1.0}}};
    look();
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.0), 1.0);
    EXPECT_DOUBLE_EQ(brake.get_scale(0.6, 0.3), 1.0);

    walls.clear();
    add_room(0.8);
    for (robot = {-0.25, -0.32, 0.0}; robot.yaw < 6.28; robot.yaw += 0.2)
    {
        look();
        EXPECT_DOUBLE_EQ(brake.get_scale(0.0, 0.8), 1.0) << robot.yaw;
    }
}

// 全速走的时候有人走到前面停下：算上 0.2 s 的延迟和底盘的减速能力，也碰不到他。他走开了，慢慢恢复
TEST_F(BrakeTest, StopInTime)
{
    const double dt = 0.05;
    double v = 0.6;
    std::vector<double> commands(4, 0.6);
    people = {{1.3, -1.2}};
    for (int i = 0; i < 48; ++i)
    {
        people[0].y = std::min(0.0, people[0].y + 0.8 * dt); // 1.5 s 走到面前
        look(dt);
        commands.push_back(0.6 * brake.update(0.6, 0.0, dt));
        const double command = commands[commands.size() - 5];
        v += std::max(-1.0 * dt, std::min(0.5 * dt, command - v));
        robot.x += v * dt;
        ASSERT_LT(robot.x + 0.3, 1.3 - PERSON_RADIUS) << i;
    }
    EXPECT_LT(v, 0.1);
    EXPECT_GT(robot.x, 0.5);

    people.clear();
    look(dt);
    EXPECT_LT(brake.update(0.6, 0.0, dt), 0.3);
    for (int i = 0; i < 40; ++i)
    {
        look(dt);
        brake.update(0.6, 0.0, dt);
    }
    EXPECT_DOUBLE_EQ(brake.update(0.6, 0.0, dt), 1.0);
}

// 没有人动的时候不管：停得离轿厢壁很近，也能转过来
TEST_F(BrakeTest, AloneInCabin)
{
    add_room(0.8);
    for (robot = {-0.25, -0.44, 0.0}; robot.yaw < 6.28; robot.yaw += 0.08)
    {
        look();
        EXPECT_DOUBLE_EQ(brake.update(0.1, 0.8, 0.1), 1.0) << robot.yaw;
    }
}

// 车在走、在转，周围的墙和站着不动的人，都不能当成有人在动
TEST_F(BrakeTest, NobodyMoves)
{
    add_room(2.0);
    walls.push_back({{0.8, 0.5}, {0.8, 2.0}}); // 一个墙角
    people = {{0.6, -0.7}};
    robot = {-1.5, 0.0, 0.0};
    for (int i = 0; i < 60; ++i)
    {
        robot.x += 0.6 * 0.1 * std::cos(robot.yaw) * (robot.x < 0.9);
        robot.yaw += robot.x < 0.9 ? 0.0 : 0.08;
        look();
        EXPECT_FALSE(brake.is_someone_moving()) << robot.x << " " << robot.yaw;
    }
}

// 有人从旁边走过：离得近时限速，走远 1 s 以后恢复。用三维激光切出来的一层看也一样
class SomeoneWalksBy: public BrakeTest, public ::testing::WithParamInterface<bool>
{
};

INSTANTIATE_TEST_SUITE_P(DenseAndSparse, SomeoneWalksBy, ::testing::Bool());

TEST_P(SomeoneWalksBy, SlowDown)
{
    sparse = GetParam();
    add_room(3.0);
    people = {{0.9, -2.5}};
    for (int i = 0; i < 10; ++i)
    {
        look();
    }
    EXPECT_DOUBLE_EQ(brake.update(0.6, 0.0, 0.1), 1.0);
    bool slow = false;
    for (int i = 0; i < 30; ++i)
    {
        people[0].y += 0.08;
        look();
        const double scale = brake.update(0.5, 0.0, 0.1);
        slow = slow || brake.is_someone_moving();
        if (std::fabs(people[0].y) < 0.5)
        {
            EXPECT_LE(0.5 * scale, 0.25 + 1e-9) << people[0].y;
        }
    }
    EXPECT_TRUE(slow);
    people[0] = {0.9, 2.5};
    for (int i = 0; i < 30; ++i)
    {
        look();
        brake.update(0.5, 0.0, 0.1);
    }
    EXPECT_FALSE(brake.is_someone_moving());
    EXPECT_DOUBLE_EQ(brake.update(0.5, 0.0, 0.1), 1.0);
}
