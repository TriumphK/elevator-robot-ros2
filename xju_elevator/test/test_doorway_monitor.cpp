#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <utility>
#include <vector>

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
    bool sparse = false;
    std::vector<Person> people;

    // 像深度相机切出来的，只看得到正前方 87° 以内，别的方向是 nan
    sensor_msgs::msg::LaserScan camera(const Pose2D& pose) const
    {
        sensor_msgs::msg::LaserScan result = scan(pose, true);
        for (size_t i = 0; i < result.ranges.size(); ++i)
        {
            if (std::fabs(result.angle_min + static_cast<double>(i) * result.angle_increment) > 0.759)
            {
                result.ranges[i] = std::numeric_limits<float>::quiet_NaN();
            }
        }
        return result;
    }

    // around 时像三维激光切出来的，四周都看得到
    sensor_msgs::msg::LaserScan scan(const Pose2D& laser, bool around = false) const
    {
        sensor_msgs::msg::LaserScan scan;
        scan.angle_min = around ? -3.1416F : -1.937F;
        scan.angle_increment = around ? 0.0175F : 0.0056F;
        scan.range_min = 0.1F;
        scan.range_max = 20.0F;
        for (int i = 0; i < (around ? 360 : 692); ++i)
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
            // sparse 时像三维激光切出来的一样，一半的方向没有数据
            const bool missing = sparse && i % 2 == 0;
            scan.ranges.push_back(missing ? std::numeric_limits<float>::quiet_NaN() : static_cast<float>(range));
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

const Pose2D PARK{-0.25, -0.32, 0.0};
const Pose2D WAITING{2.2, 0.9, -2.57};
const Pose2D FRONT{2.0, 0.0, 3.1416};
const Pose2D WAITING_BACK{2.2, 0.9, 0.5716}; // 背对着门等
const Pose2D FRONT_BACK{2.0, 0.0, 0.0};
const Pose2D BESIDE{1.9, 0.45, 0.44}; // 用机械臂时在门边等，车尾正对着门
// config/elevator.yaml 里 park_spots 的前五个
const std::vector<Pose2D> SPOTS{
    {-0.25, -0.32, 0.0}, {-0.25, 0.32, 0.0}, {0.1, -0.32, 0.0}, {0.1, 0.32, 0.0}, {0.15, 0.0, 0.0}};
// 全部十二个，后面七个是人多时用的
const std::vector<Pose2D> ALL_SPOTS{{-0.25, -0.32, 0.0}, {-0.25, 0.32, 0.0}, {0.1, -0.32, 0.0},  {0.1, 0.32, 0.0},
                                    {0.15, 0.0, 0.0},    {-0.25, 0.0, 0.0},  {-0.05, -0.2, 0.0}, {-0.05, 0.2, 0.0},
                                    {0.15, -0.18, 0.0},  {0.15, 0.18, 0.0},  {-0.1, 0.0, 0.0},   {0.28, 0.0, 0.0}};

// 按轿厢里的按钮时停的地方，正对着侧壁；从厅外的按钮面板前面看过去
const Pose2D PANEL{0.15, -0.32, -1.5708};
const Pose2D HALL_PANEL{1.75, 0.4, 3.0};

class DoorwayTest: public ::testing::Test
{
protected:
    DoorwayTest(): monitor(ElevatorSize(), DoorwayMonitor::Params(), SPOTS, {PANEL})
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

    // 背对着电梯，前面的激光加上后面的相机、三维激光一起看。backward 是准备倒着进
    void look_back(const Pose2D& robot, double duration, bool camera, bool around,
                   const std::function<void(double)>& change = nullptr, bool backward = true)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            if (change)
            {
                change(t);
            }
            const Pose2D poses[3] = {compose(robot, {0.29, 0.0, 0.0}), compose(robot, {-0.105, 0.0, M_PI}),
                                     compose(robot, {0.1, 0.0, 0.0})};
            const sensor_msgs::msg::LaserScan scans[3] = {scene.scan(poses[0]), scene.camera(poses[1]),
                                                          scene.scan(poses[2], true)};
            std::vector<DoorwayMonitor::View> views{{&scans[0], poses[0]}};
            if (camera)
            {
                views.push_back({&scans[1], poses[1]});
            }
            if (around)
            {
                views.push_back({&scans[2], poses[2]});
            }
            monitor.update(views, robot, time, backward);
            time += 0.1;
        }
    }

    // 在轿厢里，前面的激光加上三维激光切出来的一圈，看 1 秒
    void look_around(const Pose2D& robot)
    {
        for (int i = 0; i < 10; ++i)
        {
            const Pose2D laser = compose(robot, {0.29, 0.0, 0.0});
            const Pose2D lidar = compose(robot, {0.1, 0.0, 0.0});
            const auto front = scene.scan(laser);
            const auto around = scene.scan(lidar, true);
            const DoorwayMonitor::View behind{&around, lidar};
            monitor.update({{&front, laser}}, robot, time += 0.1, false, &behind);
        }
    }

    // 停在 robot 那里，看 duration 秒门口的人往哪边走
    void watch(const Pose2D& robot, double duration, const std::function<void(double)>& change = nullptr)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            if (change)
            {
                change(t);
            }
            const Pose2D lidar = compose(robot, {0.1, 0.0, 0.0});
            monitor.watch(scene.scan(lidar, true), lidar, robot, time);
            time += 0.1;
        }
    }

    // 停在 robot 那里，跟着轿厢里的人看 duration 秒
    void track(const Pose2D& robot, double duration, const std::function<void(double)>& change = nullptr,
               bool riding = false)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            if (change)
            {
                change(t);
            }
            const Pose2D mount{0.1, 0.0, 0.0};
            const Pose2D guess{robot.x + error.x + drift.x * t, robot.y + error.y + drift.y * t, robot.yaw + error.yaw};
            monitor.track(scene.scan(compose(robot, mount), true), mount, guess, compose({3.0, 2.0, 1.0}, robot),
                          riding, time, corrected);
            time += 0.1;
        }
    }

    Scene scene;
    DoorwayMonitor monitor;
    Point2D drift;          // 站着的时候，定位漂得多快 m/s
    Pose2D error;           // 定位差多少
    bool corrected = false; // 定位刚刚重新对准过
    double time = 0.0;
};
} // namespace

// 车身是不是都过了门口。车头长、车尾短，所以倒着进来的要再往里一些；斜着的时候，角伸得更远
TEST(ElevatorSizeTest, ClearOfDoor)
{
    const ElevatorSize size;
    EXPECT_FALSE(size.is_clear_of_door({0.5, 0.0, 0.0}));
    EXPECT_TRUE(size.is_clear_of_door({0.42, 0.0, 0.0}));
    EXPECT_FALSE(size.is_clear_of_door({0.42, 0.0, 0.6}));
    EXPECT_FALSE(size.is_clear_of_door({0.7, 0.0, 3.1416}));
    EXPECT_TRUE(size.is_clear_of_door({0.6, 0.0, 3.1416}));
    EXPECT_FALSE(size.is_clear_of_door({-1.0, 0.0, 0.0})); // 在轿厢后面，不在里面
    for (const auto& spot : ALL_SPOTS)
    {
        EXPECT_TRUE(size.is_clear_of_door(spot));
    }
}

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
}

// 门开到一半，两边的门扇不是人。以前会当成有人在动，白白多等几秒
TEST_F(DoorwayTest, DoorLeavesAreNotPeople)
{
    for (const Pose2D& robot : {PARK, WAITING, FRONT, Pose2D{1.75, 0.35, 3.1416}})
    {
        scene.door = 0.0;
        look(robot, 1.0);
        int people = 0;
        look(robot, 2.5,
             [&](double t)
             {
                 scene.door = std::min(1.0, t / 2.0);
                 people += t > 0.2 && monitor.is_people_present();
             });
        EXPECT_LE(people, 2) << robot.x;
        EXPECT_EQ(monitor.get_door(), DoorState::OPEN) << robot.x;
        EXPECT_FALSE(monitor.is_people_moving()) << robot.x;
    }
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

// 有人站在车和门之间，只看得到一点点门洞，也不能当成门关了
TEST_F(DoorwayTest, PersonInFrontOfRobot)
{
    for (const Pose2D& robot : {Pose2D{0.18, -0.33, -0.07}, PARK, Pose2D{0.1, 0.32, 0.0}, Pose2D{0.15, 0.0, 0.0}})
    {
        scene.people.clear();
        look(robot, 1.0);
        for (double x = 0.5; x < 1.3; x += 0.1)
        {
            for (double y = -0.25; y < 0.3; y += 0.1)
            {
                // 整个身子，或者只有两条腿
                scene.people = {{x, y, 0.18}};
                look(robot, 0.5);
                EXPECT_NE(monitor.get_door(), DoorState::CLOSED) << robot.x << " " << x << " " << y;
                scene.people = {{x, y + 0.1, 0.07}, {x, y - 0.1, 0.07}};
                look(robot, 0.5);
                EXPECT_NE(monitor.get_door(), DoorState::CLOSED) << robot.x << " " << x << " " << y;
            }
        }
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
}

// 没有人时，在门的正前方看得到每个位置，先用最里面的
TEST_F(DoorwayTest, EmptyCabin)
{
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_free_spot(), 0);
    for (int i = 0; i < static_cast<int>(SPOTS.size()); ++i)
    {
        EXPECT_EQ(monitor.get_spot(i), SpotState::FREE) << i;
    }
    // 在候梯点，对面那一侧看得到，自己这一侧被门框挡着
    look(WAITING, 1.0);
    EXPECT_EQ(monitor.get_spot(0), SpotState::FREE);
    EXPECT_EQ(monitor.get_spot(1), SpotState::UNSEEN);
}

// 用三维激光切出来的一层看，方向稀一半，一样看得到空着的位置
TEST_F(DoorwayTest, SparseScan)
{
    scene.sparse = true;
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
    EXPECT_EQ(monitor.get_free_spot(), 0);
    for (int i = 0; i < static_cast<int>(SPOTS.size()); ++i)
    {
        EXPECT_EQ(monitor.get_spot(i), SpotState::FREE) << i;
    }
}

// 定位修正了 0.12 m，看到的人跟着挪了一下，不是他在动
TEST_F(DoorwayTest, PoseCorrected)
{
    scene.people = {{-0.3, -0.3}};
    const auto look_with_error = [&](double error)
    {
        const Pose2D laser = compose(FRONT, {0.29, 0.0, 0.0});
        monitor.update(scene.scan(laser), {laser.x + error, laser.y, laser.yaw}, {FRONT.x + error, 0.0, FRONT.yaw},
                       time += 0.1);
    };
    for (int i = 0; i < 20; ++i)
    {
        look_with_error(-0.12);
    }
    EXPECT_FALSE(monitor.is_people_moving());
    for (int i = 0; i < 20; ++i)
    {
        if (i < 5)
        {
            monitor.rebase();
        }
        look_with_error(0.0);
        EXPECT_TRUE(monitor.is_people_present());
        EXPECT_FALSE(monitor.is_people_moving()) << i;
    }
    // 他真的动了，还是看得出来
    bool moving = false;
    for (int i = 0; i < 10; ++i)
    {
        scene.people[0].y += 0.06;
        look_with_error(0.0);
        moving = moving || monitor.is_people_moving();
    }
    EXPECT_TRUE(moving);
}

// 角上站着人，换另一边；两个角都有人，停在门口；都站满了就没有位置
TEST_F(DoorwayTest, ChooseSpot)
{
    scene.people = {{-0.5, -0.5}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_spot(0), SpotState::TAKEN);
    EXPECT_EQ(monitor.get_free_spot(), 1);
    scene.people = {{-0.55, -0.55}, {-0.55, 0.55}};
    look(FRONT, 1.0);
    EXPECT_GE(monitor.get_free_spot(), 2);
    scene.people = {{-0.5, -0.5}, {-0.5, 0.5}, {0.1, 0.05}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_free_spot(), -1);
    EXPECT_EQ(monitor.get_possible_spot(), -1);
}

// 停在里面的角上时，往门口挪到正前面那个空位置；那里有人就不挪过去；已经在门口就不用挪
TEST_F(DoorwayTest, FrontSpot)
{
    look(PARK, 1.0);
    EXPECT_EQ(monitor.get_front_spot(PARK), 2);
    scene.people = {{0.2, -0.4}};
    look(PARK, 1.0);
    EXPECT_NE(monitor.get_front_spot(PARK), 2);
    scene.people.clear();
    look(SPOTS[2], 1.0);
    EXPECT_EQ(monitor.get_front_spot(SPOTS[2]), -1);
}

// 两边和门边都站着人，前五个都不行，中间还停得下
TEST_F(DoorwayTest, MiddleWhenCrowded)
{
    scene.people = {{-0.1, 0.6, 0.12}, {-0.1, -0.6, 0.12}, {0.44, 0.3, 0.12}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_possible_spot(), -1);
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), ALL_SPOTS);
    look(FRONT, 1.0);
    EXPECT_GE(monitor.get_free_spot(), 5);
}

// 位置多了，平时还是先停两边；往门口挪的时候，只近一点点的不算
TEST_F(DoorwayTest, MoreSpots)
{
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), ALL_SPOTS);
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_possible_spot(), 0);
    look(PARK, 1.0);
    EXPECT_EQ(monitor.get_front_spot(PARK), 2);
    look(SPOTS[2], 1.0);
    EXPECT_EQ(monitor.get_front_spot(SPOTS[2]), -1);
}

// 从候梯点看，第一个位置有人，第二个看不到：值得走近看一眼
TEST_F(DoorwayTest, BetterSpotUnseen)
{
    scene.people = {{-0.4, -0.4}};
    look(WAITING, 1.0);
    EXPECT_EQ(monitor.get_spot(0), SpotState::TAKEN);
    EXPECT_EQ(monitor.get_possible_spot(), 1);
    EXPECT_NE(monitor.get_free_spot(), 1);
}

// 有人推着车站在身后，想出去，走到机器人旁边过不来
TEST_F(DoorwayTest, StuckBehind)
{
    const Pose2D robot{0.15, 0.0, 0.0};
    const auto come_forward = [&](double t) { scene.people = {{-0.5 + 0.5 * std::min(t, 1.2), -0.5, 0.25}}; };
    track(robot, 1.0, [&](double) { come_forward(0.0); });
    track(robot, 3.0, come_forward);
    EXPECT_GT(monitor.get_stuck_time(), 1.0);
    // 电梯走了，重新算
    track(robot, 0.5, nullptr, true);
    track(robot, 3.0);
    EXPECT_LT(monitor.get_stuck_time(), 1.0);
    // 自己转了一下，看到的都跟着变，停住多久要重新算。他想出去还记着，过一会儿还没有动，就是还被挡着
    monitor.reset();
    track(robot, 1.0, [&](double) { come_forward(0.0); });
    track(robot, 3.0, come_forward);
    EXPECT_GT(monitor.get_stuck_time(), 1.0);
    const Pose2D turned{0.15, 0.0, 0.3};
    track(turned, 0.8);
    EXPECT_LT(monitor.get_stuck_time(), 1.0);
    track(turned, 2.0);
    EXPECT_GT(monitor.get_stuck_time(), 1.0);
    // 一直站在那里的人，自己转多少次都不算
    monitor.reset();
    for (const double yaw : {0.0, 0.3, 0.0})
    {
        track({0.15, 0.0, yaw}, 2.0);
        EXPECT_DOUBLE_EQ(monitor.get_stuck_time(), 0.0);
    }
}

// 有人先走到门口站着，等下一站下：自己停在他后面，没有挡着他。站得偏一点也一样
TEST_F(DoorwayTest, WaitsAtTheDoor)
{
    const std::vector<std::pair<Pose2D, Point2D>> cases{{{-0.11, -0.18, 0.3}, {0.45, 0.05}},
                                                        {{-0.11, -0.18, 0.3}, {0.5, 0.25}},
                                                        {{-0.25, -0.32, 0.29}, {0.5, -0.2}},
                                                        {{0.1, -0.32, 0.0}, {0.5, 0.0}}};
    for (const auto& [robot, end] : cases)
    {
        monitor.reset();
        const auto to_door = [&, end = end](double t)
        {
            const double k = std::min(t / 1.5, 1.0);
            scene.people = {{-0.5 + (end.x + 0.5) * k, 0.5 + (end.y - 0.5) * k}};
        };
        track(robot, 1.0, [&](double) { to_door(0.0); });
        track(robot, 5.0, to_door);
        EXPECT_TRUE(monitor.is_anyone_inside());
        EXPECT_EQ(monitor.get_stuck_time(), 0.0) << robot.x << " " << end.x << " " << end.y;
    }
}

// 自己停在门的正前方，他从旁边走到车头和门框之间，过不去。这些是 Gazebo 里停过的位置
TEST_F(DoorwayTest, StuckBesideTheFront)
{
    const std::vector<std::pair<Pose2D, Point2D>> cases{{{0.14, -0.03, -0.25}, {0.62, 0.37}},
                                                        {{0.20, 0.0, 0.21}, {0.60, 0.53}},
                                                        {{0.15, -0.01, 0.28}, {0.59, 0.49}},
                                                        {{0.28, 0.02, 0.08}, {0.44, 0.54}},
                                                        {{0.27, 0.05, 0.01}, {0.61, 0.56}}};
    for (const auto& [robot, end] : cases)
    {
        monitor.reset();
        const auto move = [&, end = end](double t)
        {
            const double k = std::min(t / 1.5, 1.0);
            scene.people = {{-0.25 + (end.x + 0.25) * k, 0.54 + (end.y - 0.54) * k}, {-0.25, -0.54}};
        };
        track(robot, 1.0, [&](double) { move(0.0); });
        track(robot, 4.0, move);
        EXPECT_GT(monitor.get_stuck_time(), 1.0) << robot.x << " " << end.x << " " << end.y;
    }
}

// 旁边过得去一个人、过不去一辆车：他站着不走，先不算；等久了还在，多半是推着车
TEST_F(DoorwayTest, MaybeWithCart)
{
    const Pose2D robot{0.15, -0.18, 0.0};
    const auto move = [&](double t)
    {
        const double k = std::min(t / 1.2, 1.0);
        scene.people = {{-0.45 + 0.8 * k, 0.5 - 0.1 * k}};
    };
    track(robot, 1.0, [&](double) { move(0.0); });
    track(robot, 4.5, move);
    EXPECT_LT(monitor.get_stuck_time(), 0.1);
    track(robot, 2.0);
    EXPECT_GT(monitor.get_stuck_time(), 0.5);
}

// 挡着他的是站在门边的另外两个人，自己让开他也出不去，不用出去让
TEST_F(DoorwayTest, StuckBehindOthers)
{
    const Pose2D robot{0.1, -0.32, 0.0};
    const auto move = [&](double t)
    {
        const double k = std::min(t / 1.0, 1.0);
        scene.people = {{-0.5 + 0.6 * k, 0.45 - 0.1 * k}, {0.5, 0.42}, {0.6, 0.0}};
    };
    track(robot, 1.0, [&](double) { move(0.0); });
    track(robot, 4.0, move);
    EXPECT_LT(monitor.get_stuck_time(), 0.1);
}

// 在轿厢里转过身，朝向差了 7°，到站以后才对准：侧壁不能一直当成站在里面的人
TEST_F(DoorwayTest, CorrectedAfterRide)
{
    const Pose2D robot{0.2, -0.3, 0.3};
    error = {0.0, -0.04, 0.13};
    track(robot, 2.0, nullptr, true);
    track(robot, 1.5);
    EXPECT_TRUE(monitor.is_anyone_inside());
    error = Pose2D();
    corrected = true;
    track(robot, 1.0);
    corrected = false;
    track(robot, 4.0);
    EXPECT_FALSE(monitor.is_anyone_inside());
    EXPECT_DOUBLE_EQ(monitor.get_stuck_time(), 0.0);
}

// 他正往外走的时候定位对准了，看到的都挪了几厘米：后来被挡住，还是看得出来。一直站着的不算
TEST_F(DoorwayTest, CorrectedWhileWalking)
{
    const Pose2D robot{0.15, 0.0, 0.0};
    for (const bool walks : {true, false})
    {
        monitor.reset();
        const auto move = [&](double t)
        { scene.people = {{walks ? -0.5 + 0.5 * std::clamp(t, 0.0, 1.2) : -0.5, -0.5, 0.25}}; };
        error = {0.03, -0.03, 0.1};
        track(robot, 1.0, [&](double) { move(0.0); });
        track(robot, 0.6, move);
        error = Pose2D();
        corrected = true;
        track(robot, 1.0, [&](double t) { move(0.6 + t); });
        corrected = false;
        track(robot, 2.0);
        EXPECT_EQ(monitor.get_stuck_time() > 1.0, walks);
        EXPECT_EQ(monitor.get_stuck_time() > 0.0, walks);
    }
}

// 自己站着没动，定位慢慢漂了二十几厘米：不能当成自己在动，也不能当成人在动
TEST_F(DoorwayTest, DriftWhileParked)
{
    const Pose2D robot{0.15, 0.0, 0.0};
    drift = {0.05, 0.05};
    scene.people = {{-0.5, -0.5}};
    track(robot, 5.0);
    EXPECT_LT(monitor.get_stuck_time(), 0.1); // 他一直站着，没有要出去
    track(robot, 5.0, [&](double t) { scene.people = {{-0.5 + 0.5 * std::min(t, 1.2), -0.5, 0.25}}; });
    EXPECT_GT(monitor.get_stuck_time(), 3.0); // 走到旁边过不来了
}

// 门中间有没有人在过。挨着门站在轿厢里、站在门外旁边都不算
TEST_F(DoorwayTest, DoorwayBusy)
{
    scene.people = {{1.0, 0.0}};
    look(SPOTS[4], 0.5);
    EXPECT_TRUE(monitor.is_doorway_busy());
    scene.people = {{0.55, -0.5, 0.24}, {1.6, 0.8}};
    look(SPOTS[4], 0.5);
    EXPECT_FALSE(monitor.is_doorway_busy());
}

// 门外面的人在动，轿厢里的人没有动
TEST_F(DoorwayTest, CabinCalm)
{
    look(FRONT, 1.0, [&](double) { scene.people = {{-0.4, 0.4}, {1.5, 0.4}}; });
    look(FRONT, 1.0,
         [&](double t)
         {
             scene.people = {{-0.4, 0.4}, {1.5 + 0.3 * t, 0.4}};
             EXPECT_FALSE(t > 0.2 && monitor.is_cabin_moving());
         });
    EXPECT_TRUE(monitor.is_people_moving());
}

// 门旁边站着人，从另一边过得去，不能当成进不去；站在正中间就真的进不去
TEST_F(DoorwayTest, WalkAround)
{
    scene.people = {{0.6, 0.45}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_free_spot(), 0);
    EXPECT_TRUE(monitor.is_exit_clear());
    scene.people = {{0.7, 0.0}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_possible_spot(), -1);
}

// 直着走会碰到人，拐一下就能到
TEST_F(DoorwayTest, TurnOnTheWay)
{
    scene.people = {{0.3, 0.5}};
    look(FRONT, 1.0);
    EXPECT_EQ(monitor.get_spot(1), SpotState::FREE);
}

// 候梯点、按钮面板前面有没有站着人
TEST_F(DoorwayTest, PlaceTaken)
{
    const Pose2D robot{3.5, -0.5, 3.0};
    const Pose2D laser = compose(robot, {0.29, 0.0, 0.0});
    const auto is_taken = [&](const Pose2D& place, double radius = 0.6)
    { return monitor.is_place_taken(scene.scan(laser), laser, robot, place, radius); };
    EXPECT_FALSE(is_taken(WAITING));
    scene.people = {{2.3, 1.1}};
    EXPECT_TRUE(is_taken(WAITING));
    EXPECT_FALSE(is_taken({2.2, -0.9, 0.0}));
    // 自己已经站在那里了
    EXPECT_FALSE(is_taken(robot));
    // 按钮面板前面离墙近，墙不能当成人
    scene.people.clear();
    EXPECT_FALSE(is_taken({1.75, 0.35, 3.1416}, 0.6));
    scene.people = {{1.6, 0.65}};
    EXPECT_TRUE(is_taken({1.75, 0.35, 3.1416}, 0.4));
}

// 两边和门边都站着人，自己停得偏了一点：按平时的余量出不去，留一半就出得去。门边的人再往中间站，就真的出不去
TEST_F(DoorwayTest, ExitTight)
{
    scene.people = {{-0.1, 0.6}, {-0.1, -0.6}, {0.44, 0.27}};
    look({-0.28, -0.08, 0.0}, 2.0);
    EXPECT_FALSE(monitor.is_exit_clear());
    EXPECT_TRUE(monitor.is_exit_tight());
    scene.people[2] = {0.44, 0.05};
    look({-0.28, -0.08, 0.0}, 2.0);
    EXPECT_FALSE(monitor.is_exit_tight());
}

// 门外站着人：出不去，不过走得到门中间。站在门中间的话，哪里也去不了
TEST_F(DoorwayTest, DoorClear)
{
    scene.people = {{1.75, 0.0, 0.2}};
    look({-0.25, -0.32, 0.3}, 2.0);
    EXPECT_FALSE(monitor.is_exit_tight());
    EXPECT_TRUE(monitor.is_door_clear());
    scene.people = {{1.1, 0.0, 0.2}};
    look({-0.25, -0.32, 0.3}, 2.0);
    EXPECT_FALSE(monitor.is_door_clear());
    scene.people.clear();
    look({-0.25, -0.32, 0.3}, 2.0);
    EXPECT_TRUE(monitor.is_exit_clear());
    EXPECT_TRUE(monitor.is_door_clear());
}

// 正在往里走，旁边的人离停车位只差几厘米：看起来算占着了，但是不用退出来。真的有人站上去了才算
TEST_F(DoorwayTest, KeepTheSpot)
{
    const Pose2D robot{1.4, 0.0, 0.0};
    const auto back_in = [&]()
    {
        DoorwayMonitor all(ElevatorSize(), DoorwayMonitor::Params(), ALL_SPOTS);
        for (int i = 0; i < 20; ++i)
        {
            const Pose2D top = compose(robot, {0.1, 0.0, 0.0});
            const auto around = scene.scan(top, true);
            all.update({{&around, top}}, robot, 0.1 * i, true);
        }
        return all;
    };
    const int middle = 5; // 两边和门边都有人时，停在中间
    scene.people = {{-0.1, 0.6}, {-0.1, -0.54}, {0.44, 0.3}};
    EXPECT_EQ(back_in().get_spot(middle), SpotState::TAKEN);
    EXPECT_FALSE(back_in().is_spot_lost(middle));
    scene.people[1] = {-0.1, -0.35};
    EXPECT_TRUE(back_in().is_spot_lost(middle));
    scene.people.clear();
    EXPECT_FALSE(back_in().is_spot_lost(middle));
}

// 已经走到门口了，门两边的人也想进：他们进不去，路却是自己挡着的，不为他们停下。站在前面的还是要让
TEST_F(DoorwayTest, OthersBesideTheDoor)
{
    const auto back_in = [&](const Pose2D& robot)
    {
        DoorwayMonitor all(ElevatorSize(), DoorwayMonitor::Params(), ALL_SPOTS);
        for (int i = 0; i < 20; ++i)
        {
            const Pose2D top = compose(robot, {0.1, 0.0, 0.0});
            const auto around = scene.scan(top, true);
            all.update({{&around, top}}, robot, 0.1 * i, true);
        }
        return all;
    };
    scene.people = {{1.35, 0.45}, {1.35, -0.4}};
    EXPECT_EQ(back_in({1.5, 0.0, 0.0}).get_spot(0), SpotState::TAKEN); // 还没有走到门框，他们先进
    EXPECT_EQ(back_in({1.15, 0.05, 0.1}).get_spot(0), SpotState::FREE);
    EXPECT_FALSE(back_in({1.15, 0.05, 0.1}).is_spot_lost(0));
    scene.people = {{0.75, -0.1}};
    EXPECT_EQ(back_in({1.15, 0.05, 0.1}).get_spot(0), SpotState::TAKEN);
}

// 自己贴着门停着，两边只看得到门框的侧面：中间那一段也够看出门开没开
TEST_F(DoorwayTest, DoorRightInFront)
{
    const Pose2D robot{0.43, -0.08, 0.03};
    scene.people = {{0.6, 0.55}};
    look(robot, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
    scene.door = 0.0;
    look(robot, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::CLOSED);
    scene.door = 1.0;
    look(robot, 1.0);
    EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
}

// 在轿厢里朝着门，前面的激光看不到身后哪里空着，加上三维激光那一圈就看得到。那里站着人就不算
TEST_F(DoorwayTest, SpotBehind)
{
    const Pose2D robot{0.26, -0.02, 0.0};
    look(robot, 1.0);
    EXPECT_EQ(monitor.get_spot(0), SpotState::UNSEEN);
    look_around(robot);
    EXPECT_EQ(monitor.get_free_spot(), 0);
    scene.people = {{-0.4, -0.4}};
    look_around(robot);
    EXPECT_EQ(monitor.get_spot(0), SpotState::TAKEN);
    EXPECT_EQ(monitor.get_free_spot(), 1);
    EXPECT_FALSE(monitor.is_people_moving()); // 身后的人不影响看有没有人在动
}

// 按完楼层，要在原地转过来朝着门。有人站到了旁边，车头的角会从他跟前扫过去
TEST_F(DoorwayTest, TurnBesideSomeone)
{
    const auto can_turn = [&](const std::vector<Person>& people, bool tight = false)
    {
        scene.people = people;
        look_around(PANEL);
        return monitor.can_turn_to_door(PANEL, tight);
    };
    EXPECT_FALSE(monitor.is_facing_door(PANEL));
    EXPECT_TRUE(can_turn({}));
    EXPECT_TRUE(can_turn({{-0.45, 0.4, 0.18}})); // 站得远，不碍事
    EXPECT_FALSE(can_turn({{0.45, 0.05, 0.18}}));
    EXPECT_FALSE(can_turn({{0.45, 0.05, 0.18}}, true));
    EXPECT_FALSE(can_turn({{0.42, 0.23, 0.18}})); // 转过来离他 7 cm
    EXPECT_TRUE(can_turn({{0.42, 0.23, 0.18}}, true));
    EXPECT_TRUE(can_turn({{-0.22, -0.63, 0.15}})); // 现在离他 5 cm，不过车头是往另一边转，越转越远
}

// 没有朝着门时，前面的激光看不到紧挨在左后方的人。三维激光看得到，不能就这样往外走
TEST_F(DoorwayTest, ExitPastSomeoneBeside)
{
    const Pose2D robot{0.24, -0.31, -1.17};
    scene.people = {{0.45, 0.05, 0.18}};
    look(robot, 1.0);
    EXPECT_TRUE(monitor.is_exit_clear());
    look_around(robot);
    EXPECT_FALSE(monitor.is_exit_clear());
    EXPECT_FALSE(monitor.is_door_clear());
    // 站在另一边、身后，不挡路
    scene.people = {{-0.45, 0.3, 0.18}, {-0.3, -0.5, 0.18}};
    look_around(robot);
    EXPECT_TRUE(monitor.is_exit_clear());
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

// 转过去对着轿厢里的按钮，只看得到一点点门洞：刚转过去时保持原来的判断，时间长了就是不知道，门可能关了又开过
TEST_F(DoorwayTest, DoorOutOfSight)
{
    const Pose2D panel{0.15, -0.32, -1.5708};
    for (const double door : {1.0, 0.0})
    {
        scene.door = door;
        look(PARK, 1.0);
        look(panel, 2.0);
        EXPECT_EQ(monitor.get_door(), door > 0.5 ? DoorState::OPEN : DoorState::CLOSED);
        look(panel, 2.0);
        EXPECT_EQ(monitor.get_door(), DoorState::UNKNOWN);
        scene.door = 1.0 - door;
        look(PARK, 0.5);
        EXPECT_EQ(monitor.get_door(), door > 0.5 ? DoorState::CLOSED : DoorState::OPEN);
    }
}

// 背对着门等：前面的激光看不到门，靠后面的相机，或者三维激光，有一个就行
TEST_F(DoorwayTest, WaitBackward)
{
    for (const auto& [camera, around] : {std::pair{true, false}, std::pair{false, true}, std::pair{true, true}})
    {
        monitor.reset();
        scene.people.clear();
        scene.door = 0.0;
        look_back(WAITING_BACK, 1.0, false, false);
        EXPECT_EQ(monitor.get_door(), DoorState::UNKNOWN);
        look_back(WAITING_BACK, 2.0, camera, around);
        EXPECT_EQ(monitor.get_door(), DoorState::CLOSED);
        EXPECT_FALSE(monitor.is_people_present());
        scene.door = 1.0;
        look_back(WAITING_BACK, 2.0, camera, around);
        EXPECT_EQ(monitor.get_door(), DoorState::OPEN);
        EXPECT_FALSE(monitor.is_people_present());
        EXPECT_EQ(monitor.get_free_spot(), 0);
        // 第一个位置上站着人，换一个
        scene.people = {{-0.4, -0.4}};
        look_back(WAITING_BACK, 2.0, camera, around);
        EXPECT_TRUE(monitor.is_people_present());
        EXPECT_FALSE(monitor.is_people_moving());
        EXPECT_EQ(monitor.get_spot(0), SpotState::TAKEN);
        look_back(FRONT_BACK, 2.0, camera, around);
        EXPECT_EQ(monitor.get_free_spot(), 1);
        // 他往外走
        bool moving = false;
        look_back(FRONT_BACK, 2.0, camera, around,
                  [&](double t)
                  {
                      scene.people[0].x = -0.4 + 0.6 * t;
                      moving = moving || monitor.is_cabin_moving();
                  });
        EXPECT_TRUE(moving);
    }
}

// 后相机刚打开、三维激光断了一下，看到的点一下子变多变少，不是有人在动
TEST_F(DoorwayTest, SensorComesAndGoes)
{
    scene.people = {{0.4, 0.3}, {-0.4, -0.4}};
    look_back(FRONT_BACK, 2.0, true, false);
    EXPECT_FALSE(monitor.is_people_moving());
    for (const bool around : {true, false, true})
    {
        for (int i = 0; i < 8; ++i)
        {
            look_back(FRONT_BACK, 0.1, true, around);
            EXPECT_FALSE(monitor.is_people_moving());
        }
    }
}

// 倒着进去不用在里面掉头，后面近处站着人也停得下，就不用停到门的正前方去挡路。车头那边有人还是不行
TEST_F(DoorwayTest, SpotWithoutTurning)
{
    scene.people = {{-0.46, -0.5, 0.18}, {-0.46, 0.5, 0.18}};
    look_back(FRONT_BACK, 1.0, true, true, nullptr, false);
    EXPECT_EQ(monitor.get_free_spot(), 4);
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_free_spot(), 2);
    look_back(FRONT_BACK, 1.0, true, false);
    EXPECT_EQ(monitor.get_free_spot(), 2);
    scene.people = {{0.45, -0.3, 0.18}, {-0.46, 0.5, 0.18}};
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_NE(monitor.get_spot(2), SpotState::FREE);
    // 两边都站着人，和要掉头时一样，一个位置也没有
    scene.people = {{0.1, -0.35, 0.18}, {0.0, 0.3, 0.18}};
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_free_spot(), -1);
}

// 在门外就看得清按钮面板前面空不空。要在那里转身，旁边近处有人就不行；进去就朝着门停、不用转的，离得近一些也行
TEST_F(DoorwayTest, PanelFree)
{
    look_back(FRONT_BACK, 1.0, true, false);
    EXPECT_EQ(monitor.get_panel(), SpotState::FREE);
    look(HALL_PANEL, 1.0);
    EXPECT_EQ(monitor.get_panel(), SpotState::FREE);
    // 从门的同一侧斜着看，被门框挡住了
    look({2.2, -0.9, 2.57}, 1.0);
    EXPECT_EQ(monitor.get_panel(), SpotState::UNSEEN);
    // 里面的角上站着人，不碍事
    scene.people = {{-0.5, -0.5}};
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_panel(), SpotState::FREE);
    // 站在面板旁边
    scene.people = {{0.45, -0.5}};
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_panel(), SpotState::TAKEN);
    look(HALL_PANEL, 1.0);
    EXPECT_EQ(monitor.get_panel(), SpotState::TAKEN);
    // 站在车尾那边
    scene.people = {{-0.38, -0.32}};
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_panel(), SpotState::TAKEN);
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), SPOTS, {{0.15, -0.32, 0.4}});
    look_back(FRONT_BACK, 1.0, true, true);
    EXPECT_EQ(monitor.get_panel(), SpotState::FREE);
}

// 按得到按钮的地方不止一个：面板旁边站着人，就换到离他远一些的地方按。站在车和按钮之间的，会挡着机械臂
TEST_F(DoorwayTest, PressFromAnotherPlace)
{
    const std::vector<Pose2D> places{PANEL, {0.3, -0.3, -1.5708}, {0.2, -0.05, -1.5708}};
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), SPOTS, places);
    const auto look_at = [&](const std::vector<Person>& people, const Pose2D& robot)
    {
        scene.people = people;
        look_back(robot, 1.0, true, true);
    };
    // 停在门的正前方，头朝着门。三维激光切出来的一圈照到的多半是腿，比身子细
    const Pose2D front{0.2, 0.0, 0.0};
    look_at({{-0.5, 0.5, 0.1}}, front);
    EXPECT_EQ(monitor.choose_panel(), 0);
    EXPECT_EQ(monitor.choose_panel(2), 2); // 正要去的还行，不换
    look_at({{-0.25, -0.54, 0.1}}, front);
    EXPECT_EQ(monitor.choose_panel(), 1);
    // 自己离面板前面不到 0.3 m，也看得出来那里站不下
    look_at({{-0.25, -0.54, 0.1}}, {0.16, -0.04, 0.3});
    EXPECT_EQ(monitor.choose_panel(0), 1);
    look_at({{0.3, -0.55, 0.1}}, front);
    EXPECT_EQ(monitor.choose_panel(), -1);
    EXPECT_EQ(monitor.choose_panel(2), -1);
    // 照到了身子，哪里都不宽敞：用最空的，不会一直等他
    look_at({{-0.25, -0.54, 0.22}}, front);
    EXPECT_GE(monitor.choose_panel(), 1);
    // 在门外看，挑第一个空着的
    look_at({{-0.5, 0.5, 0.1}}, FRONT_BACK);
    EXPECT_EQ(monitor.get_free_panel(), 0);
    look_at({{-0.25, -0.54, 0.1}}, FRONT_BACK);
    EXPECT_EQ(monitor.get_free_panel(), 1);
    look_at({{0.3, -0.55, 0.1}}, FRONT_BACK);
    EXPECT_EQ(monitor.get_free_panel(), -1);
}

// 已经在轿厢里：只算真的要转过去的那一边。请人让了还没有让开，就只留一半的余量
TEST_F(DoorwayTest, PressBesideStandingPerson)
{
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), SPOTS, {PANEL, {0.2, -0.05, -1.5708}});
    // 刚停到面板前面，还差 54° 就对着它，有人走到了车头左边站住：越转离他越远，照样转过去按
    scene.people = {{0.31, 0.10, 0.18}};
    look_back({0.07, -0.34, -0.63}, 1.0, true, true);
    EXPECT_EQ(monitor.choose_panel(), 0);
    // 要是从另一边转过来，会从他跟前扫过去
    look_back({0.10, -0.34, 1.2}, 1.0, true, true);
    EXPECT_NE(monitor.choose_panel(), 0);
    // 离车身 9 cm 左右
    scene.people = {{-0.22, -0.42, 0.10}};
    look_back({0.2, 0.0, 0.0}, 1.0, true, true);
    monitor = DoorwayMonitor(ElevatorSize(), DoorwayMonitor::Params(), SPOTS, {PANEL});
    look_back({0.2, 0.0, 0.0}, 1.0, true, true);
    EXPECT_EQ(monitor.choose_panel(), -1);
    EXPECT_EQ(monitor.choose_panel(-1, true), -1);
    scene.people = {{-0.24, -0.42, 0.10}};
    look_back({0.2, 0.0, 0.0}, 1.0, true, true);
    EXPECT_EQ(monitor.choose_panel(), -1);
    EXPECT_EQ(monitor.choose_panel(-1, true), 0);
}

// 正在往面板前面走：旁边的人只差几厘米的不算，真的站过去了才算
TEST_F(DoorwayTest, PanelTakenWhileBacking)
{
    const Pose2D robot{1.4, 0.0, 0.0};
    scene.people = {{-0.42, -0.32}};
    look_back(robot, 1.0, true, true);
    EXPECT_EQ(monitor.get_panel(), SpotState::TAKEN);
    EXPECT_FALSE(monitor.is_panel_lost());
    scene.people = {{0.2, -0.5}};
    look_back(robot, 1.0, true, true);
    EXPECT_TRUE(monitor.is_panel_lost());
    scene.people.clear();
    look_back(robot, 1.0, true, true);
    EXPECT_FALSE(monitor.is_panel_lost());
}

// 倒着往里走的时候，要去的位置被人占了，看得到
TEST_F(DoorwayTest, SpotTakenWhileBacking)
{
    for (const double x : {1.4, 0.9, 0.6})
    {
        monitor.reset();
        scene.people.clear();
        look_back({x, 0.0, 0.0}, 1.5, true, false);
        EXPECT_NE(monitor.get_spot(0), SpotState::TAKEN) << x;
        scene.people = {{-0.35, -0.35}};
        look_back({x, 0.0, 0.0}, 1.5, true, false);
        EXPECT_EQ(monitor.get_spot(0), SpotState::TAKEN) << x;
    }
}

// ---------- 门口的人往哪边走 ----------
// 在门边等着：里面的人走出来，外面的人走进去，每一步都看得出来
TEST_F(DoorwayTest, WatchThroughTheDoor)
{
    scene.people = {{-0.4, -0.3, 0.18}, {1.7, -1.0, 0.18}};
    watch(BESIDE, 1.0);
    EXPECT_TRUE(monitor.get_traffic().near);
    EXPECT_FALSE(monitor.get_traffic().is_coming_out());
    EXPECT_FALSE(monitor.get_traffic().going_in);
    // 里面的人以 0.8 m/s 走出来，往右边走开
    watch(BESIDE, 1.0, [&](double t) { scene.people[0] = {-0.4 + 0.8 * t, -0.3, 0.18}; });
    EXPECT_TRUE(monitor.get_traffic().leaving);
    EXPECT_FALSE(monitor.get_traffic().went_out);
    watch(BESIDE, 1.0, [&](double t) { scene.people[0] = {0.4 + 0.8 * t, -0.2, 0.18}; });
    EXPECT_FALSE(monitor.get_traffic().leaving);
    EXPECT_TRUE(monitor.get_traffic().went_out);
    watch(BESIDE, 2.0, [&](double t) { scene.people[0] = {1.3 + 0.8 * t, -0.3 - 0.4 * t, 0.18}; });
    EXPECT_FALSE(monitor.get_traffic().is_coming_out());
    // 外面的人进去
    watch(BESIDE, 0.8, [&](double t) { scene.people[1] = {1.7 - 0.4 * t, -1.0 + 0.8 * t, 0.18}; });
    EXPECT_TRUE(monitor.get_traffic().going_in);
    EXPECT_FALSE(monitor.get_traffic().is_coming_out());
    watch(BESIDE, 0.8, [&](double t) { scene.people[1] = {1.4 - 0.7 * t, -0.3 + 0.2 * t, 0.18}; });
    EXPECT_FALSE(monitor.get_traffic().going_in);
    EXPECT_TRUE(monitor.get_traffic().passing_in);
    watch(BESIDE, 1.0, [&](double t) { scene.people[1] = {0.8 - 0.8 * t, -0.1 + 0.3 * t, 0.18}; });
    EXPECT_FALSE(monitor.get_traffic().passing_in);
    EXPECT_FALSE(monitor.get_traffic().is_coming_out());
}

// 从里面出来的人停在自己和门的中间，是被自己挡住了。本来就站在外面等的不算
TEST_F(DoorwayTest, HeldUpByRobot)
{
    scene.people = {{0.0, 0.0, 0.18}, {1.45, -0.6, 0.18}};
    watch(BESIDE, 1.0);
    EXPECT_FALSE(monitor.get_traffic().held_up);
    watch(BESIDE, 1.6, [&](double t) { scene.people[0] = {0.8 * t, 0.0, 0.18}; });
    EXPECT_FALSE(monitor.get_traffic().held_up);
    watch(BESIDE, 1.0);
    EXPECT_FALSE(monitor.get_traffic().held_up); // 刚停下
    watch(BESIDE, 1.0);
    EXPECT_TRUE(monitor.get_traffic().held_up);
    scene.people.erase(scene.people.begin());
    watch(BESIDE, 3.0);
    EXPECT_FALSE(monitor.get_traffic().held_up);
    EXPECT_TRUE(monitor.get_traffic().near);
}

// 定位漂几厘米，站着的人不会当成在走；没有人就什么都没有
TEST_F(DoorwayTest, NobodyWalks)
{
    scene.people = {{-0.4, 0.3, 0.18}, {1.6, -0.9, 0.18}};
    for (int i = 0; i < 40; ++i)
    {
        const double shift = 0.02 * std::sin(0.7 * i);
        const Pose2D guess{BESIDE.x + shift, BESIDE.y - shift, BESIDE.yaw + shift / 2.0};
        monitor.watch(scene.scan(compose(BESIDE, {0.1, 0.0, 0.0}), true), compose(guess, {0.1, 0.0, 0.0}), guess, time);
        time += 0.1;
        EXPECT_FALSE(monitor.get_traffic().is_coming_out());
        EXPECT_FALSE(monitor.get_traffic().going_in);
        EXPECT_FALSE(monitor.get_traffic().passing_in);
    }
    scene.people.clear();
    watch(BESIDE, 3.0);
    EXPECT_FALSE(monitor.get_traffic().near);
}

// 在轿厢里也看得出来：谁在往外走，谁抢着进来
TEST_F(DoorwayTest, WatchFromInside)
{
    const Pose2D robot{0.15, -0.32, 0.3};
    scene.people = {{-0.5, 0.4, 0.18}, {1.8, 0.0, 0.18}};
    watch(robot, 1.0);
    watch(robot, 0.8, [&](double t) { scene.people[0] = {-0.5 + 0.8 * t, 0.4, 0.18}; });
    EXPECT_TRUE(monitor.get_traffic().leaving);
    EXPECT_FALSE(monitor.get_traffic().going_in);
    EXPECT_TRUE(monitor.get_traffic().wants_out);
    watch(robot, 2.0);
    EXPECT_FALSE(monitor.get_traffic().leaving);
    EXPECT_TRUE(monitor.get_traffic().wants_out); // 他停在半路，还想出去
    watch(robot, 0.6, [&](double t) { scene.people[1] = {1.8 - 0.8 * t, 0.0, 0.18}; });
    EXPECT_TRUE(monitor.get_traffic().going_in);
}

// 车身离旁边的一点多远。车头长、车尾短
TEST(ElevatorSizeTest, Gap)
{
    const ElevatorSize size;
    EXPECT_NEAR(size.get_gap({0.0, 0.0, 0.0}, {0.5, 0.0}), 0.2, 1e-6);
    EXPECT_NEAR(size.get_gap({0.0, 0.0, 0.0}, {-0.5, 0.0}), 0.4, 1e-6);
    EXPECT_NEAR(size.get_gap({0.0, 0.0, M_PI / 2.0}, {-0.5, 0.1}), 0.3, 1e-6);
    EXPECT_NEAR(size.get_gap({1.0, 1.0, M_PI}, {0.3, 1.6}), std::hypot(0.4, 0.4), 1e-6);
    EXPECT_NEAR(size.get_gap({0.0, 0.0, 0.0}, {0.2, 0.1}), 0.0, 1e-6);
}

// 车身有没有一截在门的位置：倒着进时先进去的是车尾
TEST(ElevatorSizeTest, InDoorway)
{
    const ElevatorSize size;
    EXPECT_FALSE(size.is_in_doorway(BESIDE));
    EXPECT_FALSE(size.is_in_doorway({1.20, 0.0, 0.0}));
    EXPECT_TRUE(size.is_in_doorway({1.08, 0.0, 0.0}));
    EXPECT_FALSE(size.is_in_doorway({1.35, 0.0, 3.1416}));
    EXPECT_TRUE(size.is_in_doorway({1.25, 0.0, 3.1416}));
    EXPECT_TRUE(size.is_in_doorway({0.6, 0.0, 0.0}));
    EXPECT_FALSE(size.is_in_doorway({0.2, -0.3, 0.0})); // 全进去了
}

// 整个车身出了门才算出来了：车头朝外时看车尾，车头朝里时看车头
TEST(ElevatorSizeTest, OutOfDoor)
{
    const ElevatorSize size;
    EXPECT_TRUE(size.is_out_of_door({1.30, 0.0, 0.0}));
    EXPECT_FALSE(size.is_out_of_door({1.20, 0.0, 0.0}));
    EXPECT_TRUE(size.is_out_of_door({1.50, 0.0, 3.1416}));
    EXPECT_FALSE(size.is_out_of_door({1.40, 0.0, 3.1416}));
    EXPECT_FALSE(size.is_out_of_door({0.2, -0.3, 0.0}));
}
