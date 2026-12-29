#pragma once

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>
#include <functional>
#include <thread>
#include <utility>
#include <vector>

#include "xju_scheduler/fleet_simulator.hpp"
#include "xju_scheduler/rule_policy.hpp"

namespace xju_scheduler
{
// 一栋楼和在里面干活的机器人
struct World
{
    LiftParams lift;
    RobotParams robot;
    DayParams day;
    WaitProfile profile;
};

// 把 count 件事分给几个线程做，work(i) 是第 i 件
inline void run_parallel(int count, const std::function<std::function<void(int)>()>& make_worker, int threads)
{
    std::atomic<int> next{0};
    const auto loop = [&]
    {
        const std::function<void(int)> work = make_worker();
        for (int i = next++; i < count; i = next++)
        {
            work(i);
        }
    };
    std::vector<std::thread> pool;
    for (int k = 1; k < threads; ++k)
    {
        pool.emplace_back(loop);
    }
    loop();
    for (auto& thread : pool)
    {
        thread.join();
    }
}

inline int get_threads()
{
    return std::max(1u, std::thread::hardware_concurrency());
}

inline RulePolicy make_rule(const RuleParams& params = RuleParams())
{
    return RulePolicy(params, DayParams().weight);
}

inline int select_rule(const RulePolicy& rule, const FleetSimulator& sim)
{
    return rule.select(sim.get_view(), sim.get_candidates(), sim.get_estimator());
}

// 用规则法派完一天，返回扣了多少分
inline double run_rule(const RulePolicy& rule, FleetSimulator& sim)
{
    while (sim.advance() >= 0)
    {
        sim.apply(select_rule(rule, sim));
    }
    return sim.get_result().cost;
}

/*
    量出这栋楼平时什么时候等电梯要等多久：用规则法派活跑很多天，按一刻钟分段取平均
    ---真的机器人每坐一趟都会自己记，攒几个星期也是同样的一份
*/
inline void measure_profile(World& world, int days, uint64_t seed)
{
    const RulePolicy rule = make_rule();
    for (int pass = 0; pass < 2; ++pass)
    {
        std::vector<std::pair<double, double>> log;
        FleetSimulator sim(world.lift, world.robot, world.day, world.profile);
        sim.wait_log = &log;
        const DayGenerator generator(world.day, static_cast<int>(world.lift.heights.size()));
        for (int i = 0; i < days; ++i)
        {
            Random random(seed + i);
            sim.reset(generator.generate(random));
            run_rule(rule, sim);
        }
        std::array<double, WaitProfile::BINS> sum{};
        std::array<double, WaitProfile::BINS> count{};
        for (const auto& item : log)
        {
            const int bin = std::min(WaitProfile::BINS - 1, static_cast<int>(item.first / 900.0));
            sum[bin] += item.second;
            count[bin] += 1.0;
        }
        for (int i = 0; i < WaitProfile::BINS; ++i)
        {
            if (count[i] > 50.0)
            {
                world.profile.mean[i] = sum[i] / count[i];
            }
        }
    }
}

/*
    训练、调参时用的各种各样的楼和机器人，免得只会应付一种情况
    ---1 到 4 台机器人，忙闲不同，楼里 50 到 400 人，期限、急件多少、电池大小、耗电多少都不一样
    ---偶尔有一台机器人坏几个小时，或者电梯停用十几二十分钟
*/
class WorldSampler
{
public:
    WorldSampler()
    {
        for (int i = 0; i < LEVELS; ++i)
        {
            World world;
            world.day.population = 100.0 + 100.0 * i;
            world.day.tasks = 160.0;
            measure_profile(world, 200, 700000 + 1000 * i);
            profiles[i] = world.profile;
        }
    }

    // 楼里有 population 个人时，平时等电梯多久。用量好的几档按比例算
    WaitProfile get_profile(double population) const
    {
        const double x = std::min(std::max((population - 100.0) / 100.0, 0.0), LEVELS - 1.001);
        const int i = static_cast<int>(x);
        WaitProfile profile;
        for (int k = 0; k < WaitProfile::BINS; ++k)
        {
            profile.mean[k] = profiles[i].mean[k] + (x - i) * (profiles[i + 1].mean[k] - profiles[i].mean[k]);
        }
        return profile;
    }

    World sample(Random& random, Trouble& trouble) const
    {
        World world;
        const double size = random.uniform();
        const int robots = size < 0.2 ? 1 : size < 0.45 ? 2 : size < 0.8 ? 3 : 4;
        world.robot.robots = robots;
        world.robot.chargers = robots == 1 || (robots == 2 && random.uniform() < 0.3) ? 1 : 2;
        world.day.tasks = robots * random.uniform(20.0, robots == 1 ? 70.0 : 85.0);
        world.day.population = random.uniform(50.0, 400.0);
        world.day.due[URGENT] *= random.uniform(0.7, 1.5);
        world.day.due[NORMAL] *= random.uniform(0.7, 1.5);
        world.day.due[FLEXIBLE] *= random.uniform(0.5, 1.1);
        world.robot.capacity = random.uniform(500.0, 750.0);
        world.robot.moving_power = random.uniform(100.0, 160.0);
        world.robot.standing_power = 0.5 * world.robot.moving_power * random.uniform(0.9, 1.1);
        world.day.share[URGENT] = random.uniform(0.08, 0.22);
        world.day.share[FLEXIBLE] = random.uniform(0.15, 0.35);
        world.day.share[NORMAL] = 1.0 - world.day.share[URGENT] - world.day.share[FLEXIBLE];
        world.profile = get_profile(world.day.population);
        trouble = Trouble();
        if (random.uniform() < 0.15)
        {
            trouble.robot = random.index(world.robot.robots);
            trouble.robot_since = random.uniform(8.0, 17.0) * HOUR;
            trouble.robot_until = trouble.robot_since + random.uniform(0.5, 3.0) * HOUR;
        }
        if (random.uniform() < 0.10)
        {
            trouble.lift_since = random.uniform(8.0, 18.0) * HOUR;
            trouble.lift_until = trouble.lift_since + random.uniform(600.0, 2400.0);
        }
        return world;
    }

private:
    static constexpr int LEVELS = 4;
    std::array<WaitProfile, LEVELS> profiles;
};

/*
    练习用的一天。扣的分除以规则法在同一天扣的分，再平均，这样忙的日子和闲的日子一样重要
    ---加 60 分是免得很闲的日子除出来太大
*/
struct Lesson
{
    Lesson(const WorldSampler& sampler, uint64_t seed)
    {
        Random random(seed);
        world = sampler.sample(random, trouble);
        day = DayGenerator(world.day, static_cast<int>(world.lift.heights.size())).generate(random);
    }

    FleetSimulator make_simulator() const
    {
        FleetSimulator sim(world.lift, world.robot, world.day, world.profile);
        sim.reset(day, trouble);
        return sim;
    }

    double get_reference(const RulePolicy& rule) const
    {
        FleetSimulator sim = make_simulator();
        return 60.0 + run_rule(rule, sim);
    }

    World world;
    Trouble trouble;
    DayScenario day;
};
} // namespace xju_scheduler
