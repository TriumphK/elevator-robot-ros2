#include <gtest/gtest.h>

#include <cstdio>
#include <string>
#include <vector>

#include "xju_scheduler/fleet_scheduler.hpp"
#include "xju_scheduler/fleet_simulator.hpp"
#include "xju_scheduler/policy_net.hpp"
#include "xju_scheduler/rollout_policy.hpp"
#include "xju_scheduler/rule_policy.hpp"

using namespace xju_scheduler;

namespace
{
// 一台机器人单独坐一趟，返回从叫电梯到完全出来多久 s
double ride_alone(int from, int to)
{
    LiftModel lift;
    lift.call(10.0, 0, from, to);
    double leave = 0.0;
    while (lift.get_next() < LiftModel::NEVER)
    {
        if (lift.process(leave) == 0)
        {
            return leave - 10.0;
        }
    }
    return -1.0;
}

TaskView make_task(int id, int urgency, int from, int to, double due)
{
    TaskView task;
    task.id = id;
    task.urgency = urgency;
    task.from = from;
    task.to = to;
    task.due = due;
    return task;
}

FleetView make_view(double time, int robots)
{
    FleetView view;
    view.time = time;
    view.robots.resize(robots);
    for (auto& robot : view.robots)
    {
        robot.available = true;
    }
    view.free_chargers = 2;
    return view;
}

RulePolicy make_rule()
{
    return RulePolicy(RuleParams(), DayParams().weight);
}

int choose(const FleetView& view, std::vector<Candidate>& items, const WaitProfile& profile = WaitProfile())
{
    const Estimator estimator(LiftParams(), RobotParams(), profile);
    estimator.list(view, items);
    return make_rule().select(view, items, estimator);
}

DayResult run_day(uint64_t seed, const std::function<int(FleetSimulator&)>& select, const Trouble& trouble = Trouble())
{
    const DayParams day;
    Random random(seed);
    FleetSimulator sim(LiftParams(), RobotParams(), day, WaitProfile());
    sim.reset(DayGenerator(day, 5).generate(random), trouble);
    while (sim.advance() >= 0)
    {
        sim.apply(select(sim));
    }
    return sim.get_result();
}

int select_rule(FleetSimulator& sim)
{
    return make_rule().select(sim.get_view(), sim.get_candidates(), sim.get_estimator());
}
} // namespace

// 一层到五层，Gazebo 里 83 趟的中位数是 49.6 s
TEST(Lift, RobotRideTakesAsLongAsInGazebo)
{
    EXPECT_NEAR(ride_alone(0, 4), 49.6, 1.5);
    EXPECT_NEAR(ride_alone(4, 0), 49.6 + 18.8, 3.0); // 电梯先从一层上来
    EXPECT_NEAR(ride_alone(0, 1), 49.6 - 10.8, 1.5);
}

TEST(Lift, EveryoneArrives)
{
    const DayParams day;
    Random random(5);
    const DayScenario scenario = DayGenerator(day, 5).generate(random);
    LiftModel lift;
    lift.reset(day.start);
    double leave = 0.0;
    size_t next = 0;
    double time = day.start;
    while (next < scenario.people.size() || lift.get_next() < LiftModel::NEVER)
    {
        const double person = next < scenario.people.size() ? scenario.people[next].time : LiftModel::NEVER;
        ASSERT_GE(std::min(person, lift.get_next()), time - 1e-6);
        time = std::min(person, lift.get_next());
        if (person <= lift.get_next())
        {
            lift.add_person(scenario.people[next++]);
        }
        else
        {
            lift.process(leave);
        }
    }
    EXPECT_EQ(lift.get_people(), 0);
    const double mean = lift.get_people_time(time) / scenario.people.size();
    EXPECT_GT(mean, 30.0);
    EXPECT_LT(mean, 90.0);
}

// 里面人多就不进，和真的程序一样等下一趟；一次只坐一台机器人
TEST(Lift, RobotWaitsForRoom)
{
    LiftModel lift;
    for (int i = 0; i < 8; ++i)
    {
        lift.add_person({0.0, 0, 4});
    }
    lift.call(0.5, 0, 0, 4);
    lift.call(0.6, 1, 0, 4);
    double leave = 0.0;
    std::vector<int> arrived;
    while (arrived.size() < 2)
    {
        ASSERT_LT(lift.get_next(), LiftModel::NEVER);
        ASSERT_FALSE(lift.is_riding(0) && lift.is_riding(1));
        const int robot = lift.process(leave);
        if (robot >= 0)
        {
            arrived.push_back(robot);
        }
    }
    EXPECT_GT(lift.get_robot_wait(0), 30.0);
    EXPECT_GT(lift.get_robot_wait(1), lift.get_robot_wait(0) + 30.0);
}

TEST(Lift, StopsWhilePaused)
{
    LiftModel lift;
    lift.pause(0.0, 600.0);
    lift.call(10.0, 0, 0, 4);
    double leave = 0.0;
    while (lift.process(leave) < 0)
    {
    }
    EXPECT_GT(leave, 640.0);
}

// 参照的机器人 4.5 h 充满
TEST(Battery, ChargesInFourAndAHalfHours)
{
    const RobotParams robot;
    EXPECT_GT(robot.charge(0.0, 4.5 * HOUR), 0.99);
    EXPECT_LT(robot.charge(0.0, 4.0 * HOUR), 0.995);
    EXPECT_NEAR(robot.charge(0.5, HOUR), 0.5 + 180.0 / 660.0, 1e-9);
    // 一次算到底，和分成很多小段算，结果一样
    double level = 0.6;
    for (int i = 0; i < 360; ++i)
    {
        level = robot.charge(level, 30.0);
    }
    EXPECT_NEAR(level, robot.charge(0.6, 3.0 * HOUR), 1e-6);
}

// 快没电了，不管有多急的活，都只剩去充电这一条
TEST(Candidates, BatteryFloorCanNotBeCrossed)
{
    FleetView view = make_view(10.0 * HOUR, 2);
    view.tasks.push_back(make_task(1, URGENT, 4, 3, view.time + 300.0));
    view.robots[0].floor = 4;
    std::vector<Candidate> items;
    const Estimator estimator{LiftParams(), RobotParams(), WaitProfile()};
    view.robots[0].battery = 0.155;
    view.free_chargers = 0;
    estimator.list(view, items);
    ASSERT_EQ(items.size(), 1u);
    EXPECT_EQ(items[0].kind, GO_CHARGE);

    // 还够做完这一件再回去，但是不能干等着
    view.robots[0].battery = 0.166;
    estimator.list(view, items);
    ASSERT_EQ(items.size(), 2u);
    EXPECT_EQ(items[0].kind, DO_TASK);
    EXPECT_GE(items[0].battery, 0.15);
    EXPECT_EQ(items[1].kind, GO_CHARGE);

    view.robots[0].battery = 0.9;
    estimator.list(view, items);
    ASSERT_EQ(items.size(), 2u);
    EXPECT_EQ(items[0].kind, DO_TASK);
    EXPECT_GT(items[0].battery, 0.8);
    EXPECT_EQ(items[1].kind, STAY);

    // 正在充电、还没有充够，不能叫出来
    view.robots[0].floor = 0;
    view.robots[0].charging = true;
    view.robots[0].battery = 0.25;
    estimator.list(view, items);
    ASSERT_EQ(items.size(), 1u);
    EXPECT_EQ(items[0].kind, GO_CHARGE);
}

TEST(Rule, UrgentFirstAndNearFirst)
{
    FleetView view = make_view(10.0 * HOUR, 1);
    view.robots[0].floor = 2;
    view.tasks.push_back(make_task(1, NORMAL, 2, 0, view.time + 1700.0));
    view.tasks.push_back(make_task(2, URGENT, 2, 0, view.time + 600.0));
    std::vector<Candidate> items;
    int choice = choose(view, items);
    EXPECT_EQ(view.tasks[items[choice].task].id, 2);

    // 一样急，先做就在这一层的
    view.tasks[0] = make_task(1, NORMAL, 4, 0, view.time + 1700.0);
    view.tasks[1] = make_task(2, NORMAL, 2, 0, view.time + 1700.0);
    choice = choose(view, items);
    EXPECT_EQ(items[choice].task, 1);

    // 有别的空闲机器人更近，就让给它，自己去充电
    view = make_view(10.0 * HOUR, 2);
    view.robots[0].battery = 0.7;
    view.robots[1].floor = 4;
    view.tasks.push_back(make_task(1, NORMAL, 4, 3, view.time + 1700.0));
    choice = choose(view, items);
    EXPECT_EQ(items[choice].kind, GO_CHARGE);
}

TEST(Rule, FlexibleTasksAvoidThePeak)
{
    WaitProfile profile;
    profile.mean.fill(10.0);
    for (int i = 48; i < 56; ++i)
    {
        profile.mean[i] = 90.0; // 12 点到 14 点
    }
    std::vector<Candidate> items;
    FleetView view = make_view(12.5 * HOUR, 1);
    view.robots[0].battery = 0.98;
    view.tasks.push_back(make_task(1, FLEXIBLE, 3, 3, view.time + 9000.0));
    int choice = choose(view, items, profile);
    EXPECT_EQ(items[choice].kind, STAY);
    view.time = 15.0 * HOUR;
    choice = choose(view, items, profile);
    EXPECT_EQ(items[choice].kind, DO_TASK);
    // 再不做就来不及了，高峰也得去
    view.time = 12.5 * HOUR;
    view.tasks[0].due = view.time + 900.0;
    choice = choose(view, items, profile);
    EXPECT_EQ(items[choice].kind, DO_TASK);
}

// 预计的时间和仿真里实际花的时间对得上
TEST(Simulator, EstimateMatches)
{
    DayParams day;
    DayScenario scenario;
    Task task;
    task.time = 9.0 * HOUR;
    task.due = task.time + 1800.0;
    task.from = 0;
    task.to = 4;
    scenario.tasks.push_back(task);
    RobotParams robot;
    robot.robots = 1;
    WaitProfile profile;
    profile.mean.fill(2.5); // 没有别人，按下去开门就能进
    FleetSimulator sim(LiftParams(), robot, day, profile);
    sim.reset(scenario);
    double expected = 0.0;
    while (sim.advance() >= 0)
    {
        const int choice = select_rule(sim);
        const Candidate& item = sim.get_candidates()[choice];
        if (item.kind == DO_TASK)
        {
            expected = sim.get_time() - task.time + item.finish;
        }
        sim.apply(choice);
    }
    const DayResult& result = sim.get_result();
    ASSERT_EQ(result.count[NORMAL], 1);
    EXPECT_NEAR(result.flow[NORMAL] * 60.0, expected, 5.0);
    EXPECT_EQ(result.on_time[NORMAL], 1);
}

TEST(Simulator, SameSeedSameDay)
{
    const DayResult a = run_day(7, select_rule);
    const DayResult b = run_day(7, select_rule);
    EXPECT_DOUBLE_EQ(a.cost, b.cost);
    EXPECT_EQ(a.rides, b.rides);
    EXPECT_NE(a.cost, run_day(8, select_rule).cost);
}

TEST(Simulator, RobotsNeverStopHalfway)
{
    for (uint64_t seed = 100; seed < 130; ++seed)
    {
        Trouble trouble;
        trouble.robot = static_cast<int>(seed % 3);
        trouble.robot_since = 10.0 * HOUR;
        trouble.robot_until = 12.0 * HOUR;
        // 乱选也一样，电量底线不靠派活的办法
        Random random(seed);
        const DayResult result = run_day(
            seed, [&random](FleetSimulator& sim)
            { return random.index(static_cast<int>(sim.get_candidates().size())); }, trouble);
        EXPECT_EQ(result.flat, 0);
        EXPECT_GT(result.lowest, 0.03);
    }
}

TEST(Scheduler, NearestRobotGetsTheTask)
{
    FleetScheduler scheduler(LiftParams(), RobotParams(), WaitProfile(), {"a", "b"},
                             [](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
                             { return make_rule().select(view, items, estimator); });
    FleetScheduler::Order order;
    const double time = 9.0 * HOUR;
    EXPECT_FALSE(scheduler.update(time, order)); // 还没有收到电量，都不能用
    scheduler.set_battery(0, time, 1.0);
    scheduler.set_battery(1, time, 1.0);
    scheduler.set_place(1, 3, 10.0);
    EXPECT_FALSE(scheduler.update(time, order));
    const int id = scheduler.add_task(time, "parcel", make_task(0, NORMAL, 3, 1, time + 1800.0));
    ASSERT_TRUE(scheduler.update(time, order));
    EXPECT_EQ(order.kind, FleetScheduler::Order::Kind::DO_TASK);
    EXPECT_EQ(order.robot, 1);
    EXPECT_EQ(order.task, id);
    EXPECT_FALSE(scheduler.update(time, order));
    EXPECT_FALSE(scheduler.cancel_task(id));

    // 走不过去，东西还没有取：任务放回去，马上换另一台
    scheduler.fail_task(1, time + 60.0, false);
    scheduler.set_offline(1);
    ASSERT_TRUE(scheduler.update(time + 60.0, order));
    EXPECT_EQ(order.robot, 0);
    scheduler.finish_task(0, time + 500.0);
    EXPECT_EQ(scheduler.get_tasks().at(id).status, FleetScheduler::TaskStatus::DONE);
    EXPECT_EQ(scheduler.get_robots()[0].floor, 1);
}

TEST(Scheduler, RemembersTheLatestTasks)
{
    // 先提出来的不急，后做完。留下的应该是最近做完的，不是编号最大的
    FleetScheduler scheduler(LiftParams(), RobotParams(), WaitProfile(), {"a"},
                             [](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
                             { return make_rule().select(view, items, estimator); });
    const double time = 9.0 * HOUR;
    scheduler.set_battery(0, time, 1.0);
    const int slow = scheduler.add_task(time, "patrol", make_task(0, NORMAL, 3, 1, time + 9000.0));
    const int fast = scheduler.add_task(time, "sample", make_task(0, URGENT, 0, 1, time + 600.0));
    FleetScheduler::Order order;
    ASSERT_TRUE(scheduler.update(time, order));
    EXPECT_EQ(order.task, fast);
    scheduler.finish_task(0, time + 200.0);
    ASSERT_TRUE(scheduler.update(time + 200.0, order));
    EXPECT_EQ(order.task, slow);
    scheduler.finish_task(0, time + 900.0);
    EXPECT_EQ(scheduler.get_finished(), (std::vector<int>{slow, fast}));
    scheduler.forget(1);
    EXPECT_EQ(scheduler.get_finished(), (std::vector<int>{slow}));
}

TEST(Scheduler, FullestRobotMakesRoom)
{
    RobotParams robot;
    robot.chargers = 1;
    FleetScheduler scheduler(LiftParams(), robot, WaitProfile(), {"a", "b"},
                             [](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
                             { return make_rule().select(view, items, estimator); });
    FleetScheduler::Order order;
    double time = 9.0 * HOUR;
    scheduler.set_battery(0, time, 0.6);
    scheduler.set_battery(1, time, 1.0);
    ASSERT_TRUE(scheduler.update(time, order));
    EXPECT_EQ(order.kind, FleetScheduler::Order::Kind::GO_CHARGE);
    EXPECT_EQ(order.robot, 0);
    scheduler.arrive_charger(0, time + 60.0);
    // 另一台快没电了，充电的那台让开
    time += 1000.0;
    scheduler.set_battery(0, time, 0.7);
    scheduler.set_battery(1, time, 0.16);
    ASSERT_TRUE(scheduler.update(time, order));
    EXPECT_EQ(order.kind, FleetScheduler::Order::Kind::LEAVE_CHARGER);
    EXPECT_EQ(order.robot, 0);
    ASSERT_TRUE(scheduler.update(time, order));
    EXPECT_EQ(order.kind, FleetScheduler::Order::Kind::GO_CHARGE);
    EXPECT_EQ(order.robot, 1);
    EXPECT_EQ(order.charger, 0);
}

TEST(Scheduler, LearnsWhenTheLiftIsBusy)
{
    FleetScheduler scheduler(LiftParams(), RobotParams(), WaitProfile(), {"a"}, nullptr);
    const double noon = 12.4 * HOUR;
    for (int i = 0; i < 40; ++i)
    {
        scheduler.add_wait(noon, 80.0);
    }
    EXPECT_GT(scheduler.get_profile().get(noon), 60.0);
    EXPECT_NEAR(scheduler.get_profile().get(9.0 * HOUR), 15.0, 1e-6);
    EXPECT_NEAR(scheduler.get_profile().get(noon + 24.0 * HOUR), scheduler.get_profile().get(noon), 1e-6);
    EXPECT_NEAR(scheduler.get_wait_ratio(), 1.0, 0.2);
}

TEST(Net, SavesAndLoads)
{
    PolicyNet net;
    float value = 0.0f;
    net.visit([&value](float& x) { x = std::sin(value += 0.7f); });
    const std::string path = ::testing::TempDir() + "xju_policy_test.txt";
    ASSERT_TRUE(net.save(path));
    PolicyNet copy;
    ASSERT_TRUE(copy.load(path));
    const auto select = [](const PolicyNet& policy)
    {
        return [&policy](FleetSimulator& sim)
        { return policy.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()); };
    };
    EXPECT_DOUBLE_EQ(run_day(3, select(net)).cost, run_day(3, select(copy)).cost);
    EXPECT_FALSE(copy.load(path + ".missing"));
    std::remove(path.c_str());
}

// 带在仓库里的网络要比规则法好。改了输入的算法却没有重新训练，这里会不通过
TEST(Net, ShippedPolicyIsBetterThanTheRules)
{
    PolicyNet net;
    ASSERT_TRUE(net.load(std::string(CONFIG_DIR) + "/policy.txt"));
    double rule = 0.0;
    double learned = 0.0;
    for (uint64_t seed = 1000; seed < 1060; ++seed)
    {
        rule += run_day(seed, select_rule).cost;
        const DayResult result =
            run_day(seed, [&net](FleetSimulator& sim)
                    { return net.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()); });
        learned += result.cost;
        EXPECT_EQ(result.flat, 0);
        EXPECT_EQ(result.unfinished, 0);
    }
    EXPECT_LT(learned, 0.95 * rule);
}
