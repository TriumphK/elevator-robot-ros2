#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

#include "xju_elevator/people_tracker.hpp"

using namespace xju_elevator;

namespace
{
/*
    一个人两条腿，激光照到的是朝着机器人的那半圈。人每 0.1 s 看到一次
*/
class PeopleTrackerTest: public ::testing::Test
{
protected:
    void add_person(std::vector<Point2D>& points, const Point2D& person) const
    {
        for (const double side : {-0.1, 0.1})
        {
            const Point2D leg{person.x, person.y + side};
            const double facing = std::atan2(eye.y - leg.y, eye.x - leg.x);
            for (int i = -8; i <= 8; ++i)
            {
                points.push_back(
                    {leg.x + 0.07 * std::cos(facing + 0.18 * i), leg.y + 0.07 * std::sin(facing + 0.18 * i)});
            }
        }
    }

    // 照到的一小段，10 cm 宽
    static void add_piece(std::vector<Point2D>& points, const Point2D& center)
    {
        for (int i = -2; i <= 2; ++i)
        {
            points.push_back({center.x + 0.025 * i, center.y});
        }
    }

    // 看 duration 秒，move 给出每个人这时候在哪里
    void look(double duration, const std::function<std::vector<Point2D>(double)>& move)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            std::vector<Point2D> points;
            for (const Point2D& person : move(t))
            {
                add_person(points, person);
            }
            tracker.update(points, time += 0.1);
        }
    }

    void look(double duration, const std::vector<Point2D>& people)
    {
        look(duration, [&](double) { return people; });
    }

    // 从 a 直着走到 b
    static Point2D walk(const Point2D& a, const Point2D& b, double ratio)
    {
        const double k = std::clamp(ratio, 0.0, 1.0);
        return {a.x + k * (b.x - a.x), a.y + k * (b.y - a.y)};
    }

    PeopleTracker tracker;
    const Point2D eye{0.2, 0.0}; // 激光在哪里
    double time = 0.0;
};
} // namespace

// 从里面往外走，走到一半过不来：停下 1 s 以后就知道
TEST_F(PeopleTrackerTest, StopsHalfway)
{
    const auto move = [](double t) -> std::vector<Point2D> { return {walk({-0.5, -0.5}, {0.1, -0.52}, t / 1.2)}; };
    look(1.6, move);
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
    look(1.0, {{0.1, -0.52}});
    EXPECT_GT(tracker.get_stuck_time(), 0.9);
    // 他过去了
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({0.1, -0.52}, {1.8, 0.0}, t / 2.0)}; });
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 他先站到门口去，等下一站下。已经走过去了的不算
TEST_F(PeopleTrackerTest, WaitsAtTheDoor)
{
    look(1.2, [](double t) -> std::vector<Point2D> { return {walk({-0.5, 0.5}, {0.45, 0.05}, t / 1.2)}; });
    look(1.5, {{0.45, 0.05}});
    EXPECT_GT(tracker.get_stuck_time(), 0.9);
    double limit = 0.6;
    const auto is_past = [&](const Point2D& p) { return p.x > limit; };
    EXPECT_GT(tracker.get_stuck_time(is_past), 0.9);
    limit = 0.2;
    EXPECT_EQ(tracker.get_stuck_time(is_past), 0.0);
}

// 轿厢里还有没有人
TEST_F(PeopleTrackerTest, AnyoneInside)
{
    look(0.5, {{1.6, 0.3}});
    EXPECT_FALSE(tracker.is_anyone_inside());
    look(0.5, {{1.6, 0.3}, {-0.5, 0.5}});
    EXPECT_TRUE(tracker.is_anyone_inside());
    look(0.5, std::vector<Point2D>());
    EXPECT_FALSE(tracker.is_anyone_inside());
}

// 一路走出去、站着不动、挪一小步，都不是过不来
TEST_F(PeopleTrackerTest, NotStuck)
{
    look(6.0,
         [&](double t) -> std::vector<Point2D>
         {
             EXPECT_LT(tracker.get_stuck_time(), 0.9);
             return {t < 1.0 ? walk({-0.5, 0.5}, {0.4, 0.3}, t) : walk({0.4, 0.3}, {1.9, 0.0}, (t - 1.0) / 2.0),
                     {-0.5, -0.5},
                     walk({0.3, -0.55}, {0.38, -0.5}, t - 2.0)};
         });
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 从外面进来的，在里面挪来挪去，也不是想出去
TEST_F(PeopleTrackerTest, ComesIn)
{
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({1.8, 0.0}, {0.0, 0.5}, t / 2.0)}; });
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({0.0, 0.5}, {0.4, 0.5}, t)}; });
    look(2.0, {{0.4, 0.5}});
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 出去的人在门口和进来的人擦身而过，认成了同一个：他是要上来的，进来站住了，不能当成想出去、被挡住了
TEST_F(PeopleTrackerTest, PassInDoorway)
{
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({-0.5, 0.4}, {1.3, 0.1}, t / 2.0)}; });
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({1.3, 0.1}, {-0.1, 0.4}, t / 2.0)}; });
    look(4.0, {{-0.1, 0.4}});
    EXPECT_DOUBLE_EQ(tracker.get_stuck_time(), 0.0);
    EXPECT_FALSE(tracker.is_anyone_leaving());
}

// 站着等的时候被别人挡住一会儿，接着等；别人从他站过的地方走过去，不会当成他
TEST_F(PeopleTrackerTest, Hidden)
{
    look(1.2, [](double t) -> std::vector<Point2D> { return {walk({-0.5, -0.5}, {0.1, -0.52}, t / 1.0)}; });
    look(1.0, {{0.1, -0.52}});
    look(0.8, std::vector<Point2D>());
    EXPECT_LT(tracker.get_stuck_time(), 0.9); // 看不到就不说
    look(1.5, {{0.1, -0.52}});
    EXPECT_GT(tracker.get_stuck_time(), 0.9);
    // 他出去了，过一会儿外面的人走进来，站在同一个地方
    look(1.6, [](double t) -> std::vector<Point2D> { return {walk({0.1, -0.52}, {1.8, 0.0}, t / 1.5)}; });
    look(0.5, std::vector<Point2D>());
    look(2.0, [](double t) -> std::vector<Point2D> { return {walk({1.8, 0.0}, {0.1, -0.52}, t / 1.8)}; });
    look(2.0, {{0.1, -0.52}});
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 想了想又退回去，不出去了
TEST_F(PeopleTrackerTest, ChangesMind)
{
    look(1.2, [](double t) -> std::vector<Point2D> { return {walk({-0.5, 0.5}, {0.1, 0.52}, t / 1.0)}; });
    look(1.5, {{0.1, 0.52}});
    EXPECT_GT(tracker.get_stuck_time(), 0.9);
    look(1.2, [](double t) -> std::vector<Point2D> { return {walk({0.1, 0.52}, {-0.5, 0.5}, t / 1.0)}; });
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 电梯走的时候挪了位置，不算想出去
TEST_F(PeopleTrackerTest, MovesDuringRide)
{
    look(1.5,
         [&](double t) -> std::vector<Point2D>
         {
             tracker.restart();
             return {walk({-0.5, -0.5}, {0.1, -0.52}, t)};
         });
    tracker.restart();
    look(3.0, {{0.1, -0.52}});
    EXPECT_LT(tracker.get_stuck_time(), 0.9);
}

// 机器人自己在转身时，定位会差几度，站着的人看起来往门口挪了一截：转完以后不能当作他想出去
// 转身以前就看出来想出去的，还记着
TEST_F(PeopleTrackerTest, OwnTurnIsNotLeaving)
{
    look(1.0, {{-0.6, -0.4}});
    tracker.confirm();
    look(0.4, [](double t) -> std::vector<Point2D> { return {{-0.6 + t, -0.4}}; });
    tracker.restart(true);
    look(3.0, {{-0.3, -0.4}});
    EXPECT_LT(tracker.get_stuck_time(), 0.9);

    look(1.0, [](double t) -> std::vector<Point2D> { return {walk({-0.3, -0.4}, {0.1, -0.52}, t / 0.8)}; });
    tracker.confirm();
    look(0.5, {{0.1, -0.52}});
    tracker.restart(true);
    look(1.5, {{0.1, -0.52}});
    EXPECT_GT(tracker.get_stuck_time(), 0.9);
}

// 三维激光装在半人高。他离得远时照到的是身子，走到机器人旁边，中间照到腿，两边照到身子，一段变成三段，
// 原来那一段接着就不见了。这是 Gazebo 里记下来的位置
TEST_F(PeopleTrackerTest, BodyAndLegs)
{
    const auto look_at = [&](double duration, const std::function<std::vector<Point2D>(double)>& pieces)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            std::vector<Point2D> points;
            for (const Point2D& piece : pieces(t))
            {
                add_piece(points, piece);
            }
            tracker.update(points, time += 0.1);
        }
    };
    look_at(1.0, [](double) -> std::vector<Point2D> { return {{-0.10, 0.44}}; });
    look_at(0.7, [](double t) -> std::vector<Point2D> { return {walk({-0.03, 0.44}, {0.36, 0.42}, t / 0.6)}; });
    look_at(0.3, [](double) -> std::vector<Point2D> { return {{0.38, 0.37}, {0.50, 0.48}, {0.26, 0.48}}; });
    look_at(1.5, [](double) -> std::vector<Point2D> { return {{0.54, 0.43}}; });
    EXPECT_GT(tracker.get_stuck_time(), 1.0);
}

// 一个人从站着的人身边走过去，出去了。站着的那个被他挡住一会儿，再看到时不能接着他算
TEST_F(PeopleTrackerTest, WalksPastSomeone)
{
    const Point2D standing{0.1, -0.35};
    look(1.0, {{-0.5, -0.55}, standing});
    const auto move = [](double t) { return walk({-0.5, -0.55}, {1.6, 0.0}, t / 2.4); };
    for (double t = 0.0; t < 2.4; t += 0.1)
    {
        std::vector<Point2D> points;
        add_person(points, move(t));
        if (std::hypot(move(t).x - standing.x, move(t).y - standing.y) > 0.4)
        {
            add_person(points, standing);
        }
        tracker.update(points, time += 0.1);
        EXPECT_LT(tracker.get_stuck_time(), 0.3);
    }
    look(3.0, {standing});
    EXPECT_DOUBLE_EQ(tracker.get_stuck_time(), 0.0);
}
