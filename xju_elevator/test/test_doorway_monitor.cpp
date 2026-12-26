#include <gtest/gtest.h>

#include <functional>
#include <limits>

#include "xju_elevator/doorway_monitor.hpp"

using namespace xju_elevator;

namespace
{
struct Person
{
    double x;
    double y;
    double radius = 0.2;
};

/*
    电梯坐标系里的一个小场景：轿厢、门、大厅，给出二维激光的数据
*/
class Scene
{
public:
    double door = 1.0;  // 门开了多少
    double lobby = 6.0; // 对面的墙离门多远
    std::vector<Person> people;

    sensor_msgs::msg::LaserScan scan(const Pose2D& laser) const
    {
        sensor_msgs::msg::LaserScan scan;
        scan.angle_min = -1.937F;
        scan.angle_increment = 0.0056F;
        scan.range_min = 0.1F;
        scan.range_max = 20.0F;
        for (int i = 0; i < 692; ++i)
        {
            const double angle = laser.yaw + scan.angle_min + i * scan.angle_increment;
            double range = std::numeric_limits<double>::infinity();
            for (double r = 0.05; r < 12.0; r += 0.01)
            {
                if (is_blocked(laser.x + r * std::cos(angle), laser.y + r * std::sin(angle)))
                {
                    range = r;
                    break;
                }
            }
            scan.ranges.push_back(static_cast<float>(range));
        }
        return scan;
    }

private:
    bool is_blocked(double x, double y) const
    {
        for (const auto& person : people)
        {
            if (std::hypot(x - person.x, y - person.y) < person.radius)
            {
                return true;
            }
        }
        if (x < 0.8)
        {
            return x < -0.8 || std::fabs(y) > 0.8;
        }
        if (x < 1.1)
        {
            const bool panel = x > 0.86 && x < 0.95 && std::fabs(y) > 0.45 * door;
            return std::fabs(y) > 0.45 || panel;
        }
        return x > 1.1 + lobby || std::fabs(y) > 4.0;
    }
};

const Pose2D PARK{-0.15, 0.0, 0.0};
const Pose2D WAITING{2.2, 0.9, -2.57};

class DoorwayTest: public ::testing::Test
{
protected:
    DoorwayTest(): monitor(ElevatorSize(), DoorwayMonitor::Params(), PARK)
    {
    }

    // 看 duration 秒
    void look(const Pose2D& robot, double duration, const std::function<void(double)>& change = nullptr)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            if (change)
            {
                change(t);
            }
            const Pose2D laser = compose(robot, {0.29, 0.0, 0.0});
            monitor.update(scene.scan(laser), laser, robot, time);
            time += 0.1;
        }
    }

    Scene scene;
    DoorwayMonitor monitor;
    double time = 0.0;
};
} // namespace

TEST_F(DoorwayTest, DoorFromInside)
{
    scene.door = 0.0;
    look(PARK, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::CLOSED);
    EXPECT_FALSE(monitor.is_people_present());
    scene.door = 1.0;
    look(PARK, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
    EXPECT_FALSE(monitor.is_people_present());
    EXPECT_TRUE(monitor.is_exit_clear());
}

TEST_F(DoorwayTest, DoorFromWaitingPose)
{
    scene.door = 0.0;
    look(WAITING, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::CLOSED);
    scene.door = 1.0;
    look(WAITING, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
    EXPECT_FALSE(monitor.is_people_present());
    EXPECT_TRUE(monitor.is_enter_clear());
}

// 离门很近时，很多方向斜着打在门套的侧面上，不能当成门
TEST_F(DoorwayTest, DoorNearby)
{
    for (const double x : {0.0, 0.1, 0.2, 0.3, 0.4})
    {
        scene.door = 0.0;
        look({x, 0.05, 0.1}, 1.0);
        EXPECT_EQ(monitor.get_door(), DoorState::CLOSED) << x;
        scene.door = 1.0;
        look({x, 0.05, 0.1}, 1.0);
        EXPECT_EQ(monitor.get_door(), DoorState::OPEN) << x;
    }
    // 正对着门、斜着看，从外面走过来
    for (const Pose2D& pose :
         {Pose2D{1.6, 0.0, 3.14}, Pose2D{2.4, 0.0, 3.14}, Pose2D{2.0, 1.2, -2.3}, Pose2D{3.5, -1.0, 2.9}})
    {
        scene.door = 0.0;
        look(pose, 1.0);
        EXPECT_EQ(monitor.get_door(), DoorState::CLOSED) << pose.x;
        scene.door = 1.0;
        look(pose, 1.0);
        EXPECT_EQ(monitor.get_door(), DoorState::OPEN) << pose.x;
    }
}

// 有人站在门中间、从门口走进来，门还是开着的
TEST_F(DoorwayTest, PersonInDoorway)
{
    for (const Pose2D& robot : {PARK, Pose2D{0.1, 0.0, 0.0}, WAITING, Pose2D{2.0, 0.0, 3.14}})
    {
        scene.door = 1.0;
        scene.people.clear();
        look(robot, 1.0);
        EXPECT_EQ(monitor.get_door(), DoorState::OPEN) << robot.x;
        look(robot, 3.0,
             [&](double t)
             {
                 scene.people = {{1.6 - 0.4 * t, 0.15 - 0.1 * t}};
                 EXPECT_NE(monitor.get_door(), DoorState::CLOSED) << robot.x << " " << t;
             });
    }
}

// 有人从轿厢里走出来：一直算在动，走远了才没有人
TEST_F(DoorwayTest, PersonWalksOut)
{
    scene.door = 1.0;
    int moving = 0;
    int steps = 0;
    look(WAITING, 2.0,
         [&](double t)
         {
             scene.people = {{0.3 + 0.8 * t, -0.1}};
             if (t > 0.5 && t < 1.9)
             {
                 ++steps;
                 moving += monitor.is_people_moving();
             }
         });
    EXPECT_GE(moving, steps - 1);
    scene.people = {{4.0, -2.0}};
    look(WAITING, 1.5);
    EXPECT_FALSE(monitor.is_people_present());
    EXPECT_FALSE(monitor.is_people_moving());
}

// 有人站在轿厢里不动
TEST_F(DoorwayTest, PersonStands)
{
    scene.door = 1.0;
    scene.people = {{-0.4, -0.5}};
    look(WAITING, 2.0);
    EXPECT_TRUE(monitor.is_people_present());
    EXPECT_FALSE(monitor.is_people_moving());
    // 正好站在停车的位置，进不去
    scene.people = {{0.0, 0.0}};
    look(WAITING, 2.0);
    EXPECT_FALSE(monitor.is_enter_clear());
}

// 出电梯时门口站着人
TEST_F(DoorwayTest, ExitBlocked)
{
    scene.door = 1.0;
    scene.people = {{1.5, 0.1}};
    look(PARK, 2.0);
    EXPECT_FALSE(monitor.is_exit_clear());
    scene.people = {{1.8, 1.2}};
    look(PARK, 2.0);
    EXPECT_TRUE(monitor.is_exit_clear());
}

// 有人贴着站在车前面挡住了视线：看不出门的状态，保持原来的判断
TEST_F(DoorwayTest, ViewBlocked)
{
    scene.door = 0.0;
    look(PARK, 1.0);
    scene.people = {{0.45, 0.0, 0.28}};
    scene.door = 1.0;
    look(PARK, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::CLOSED);
}
