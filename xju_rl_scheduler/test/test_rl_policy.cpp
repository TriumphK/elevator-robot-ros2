#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <string>

#include "xju_rl_scheduler/rl_policy.hpp"
#include "xju_scheduler/world_sampler.hpp"

using namespace xju_scheduler;
using xju_rl_scheduler::RlPolicy;

namespace
{
// limit 是一趟电梯最多坐几台机器人
FleetSimulator make_day(uint64_t seed, int robots, int limit = 1)
{
    World world;
    world.lift.robot_limit = limit;
    world.robot.robots = robots;
    world.robot.chargers = (robots + 1) / 2;
    world.day.tasks = robots == 1 ? 40.0 : 60.0 * robots;
    Random random(seed);
    FleetSimulator sim(world.lift, world.robot, world.day, world.profile);
    sim.reset(DayGenerator(world.day, static_cast<int>(world.lift.heights.size())).generate(random));
    return sim;
}

DayResult run_rl(const RlPolicy& net, FleetSimulator sim)
{
    while (sim.advance() >= 0)
    {
        sim.apply(net.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()));
    }
    return sim.get_result();
}

// 60 天平均，网络扣的分是规则法的几成
double compare(int robots, int limit = 1, const std::string& file = "rl_v2.txt")
{
    RlPolicy net;
    EXPECT_TRUE(net.load(std::string(CONFIG_DIR) + "/" + file));
    const RulePolicy rule = make_rule();
    double by_rule = 0.0;
    double by_net = 0.0;
    for (uint64_t seed = 1000; seed < 1060; ++seed)
    {
        FleetSimulator sim = make_day(seed, robots, limit);
        const DayResult result = run_rl(net, sim);
        by_rule += run_rule(rule, sim);
        by_net += result.cost;
        EXPECT_EQ(result.flat, 0);
        EXPECT_EQ(result.unfinished, 0);
    }
    return by_net / by_rule;
}
} // namespace

TEST(RlPolicy, SavesAndLoads)
{
    RlPolicy net;
    float value = 0.0f;
    net.visit([&value](float& x) { x = std::sin(value += 0.7f); });
    const std::string path = ::testing::TempDir() + "xju_rl_policy_test.txt";
    ASSERT_TRUE(net.save(path));
    RlPolicy copy;
    ASSERT_TRUE(copy.load(path));
    EXPECT_DOUBLE_EQ(run_rl(net, make_day(3, 3)).cost, run_rl(copy, make_day(3, 3)).cost);
    EXPECT_FALSE(copy.load(path + ".missing"));
    std::remove(path.c_str());
}

// 第一版的网络少几个输入，也还能用，只是最多 4 台
TEST(RlPolicy, FirstVersionStillWorks)
{
    RlPolicy net;
    ASSERT_TRUE(net.load(std::string(CONFIG_DIR) + "/rl_v1.txt"));
    EXPECT_EQ(net.get_max_robots(), 4);
    ASSERT_TRUE(net.load(std::string(CONFIG_DIR) + "/rl_v2.txt"));
    EXPECT_EQ(net.get_max_robots(), MAX_ROBOTS);
    EXPECT_LT(compare(3, 1, "rl_v1.txt"), 0.95);
}

// 带在仓库里的网络要比规则法好。改了输入的算法却没有重新训练，这里会不通过
TEST(RlPolicy, BetterThanTheRulesWithThreeRobots)
{
    EXPECT_LT(compare(3), 0.95);
}

// 台数要都练到：只用 2 到 4 台练出来的网络，1 台时比规则法差得多；只练过 4 台以内的，8 台时也一样
TEST(RlPolicy, BetterThanTheRulesWithOneRobot)
{
    EXPECT_LT(compare(1), 1.0);
}

TEST(RlPolicy, BetterThanTheRulesWithSixRobotsInPairs)
{
    EXPECT_LT(compare(6, 2), 0.85);
}
