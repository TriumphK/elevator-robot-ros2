#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "xju_rl_scheduler/rl_policy.hpp"
#include "xju_scheduler/rollout_policy.hpp"
#include "xju_scheduler/world_sampler.hpp"

using namespace xju_scheduler;
using xju_rl_scheduler::RlPolicy;

/*
    比较几种派活的办法，打印成表格
    ---每种都跑同样的日子，这些日子训练和调参时都没有用过
    ---load 是忙闲不同的几种情况；change 是和训练时不一样的情况，看换了条件还行不行
    ---team 是两台机器人能不能坐同一趟电梯，机器人从少到多各比一遍
    用法: compare_policies 网络文件 load|change|team [天数] [往前推演跑几天，0 就不跑]
*/
using Select = std::function<int(const FleetSimulator&)>;
using MakeSelect = std::function<Select()>;

struct Situation
{
    std::string name;
    World world;
    Trouble trouble;
};

static std::vector<DayResult> run_days(const Situation& situation, const MakeSelect& make, int days)
{
    std::vector<DayResult> results(days);
    const DayGenerator generator(situation.world.day, static_cast<int>(situation.world.lift.heights.size()));
    run_parallel(
        days,
        [&]
        {
            const Select select = make();
            return [&, select](int i)
            {
                Random random(3000000000ull + i);
                FleetSimulator sim(situation.world.lift, situation.world.robot, situation.world.day,
                                   situation.world.profile);
                sim.reset(generator.generate(random), situation.trouble);
                while (sim.advance() >= 0)
                {
                    sim.apply(select(sim));
                }
                results[i] = sim.get_result();
            };
        },
        get_threads());
    return results;
}

static double get_mean_cost(const std::vector<DayResult>& results)
{
    double sum = 0.0;
    for (const auto& day : results)
    {
        sum += day.cost;
    }
    return sum / results.size();
}

static DayResult add_days(const std::vector<DayResult>& results)
{
    DayResult sum;
    for (const auto& day : results)
    {
        for (int k = 0; k < 3; ++k)
        {
            sum.count[k] += day.count[k];
            sum.on_time[k] += day.on_time[k];
        }
        sum.people_delay += day.people_delay;
        sum.rides += day.rides;
        sum.trips += day.trips;
        sum.peak_rides += day.peak_rides;
        sum.lift_wait += day.lift_wait;
        sum.price += day.price;
        sum.flat += day.flat;
        sum.lowest = std::min(sum.lowest, day.lowest);
    }
    return sum;
}

// 比 base 多扣百分之几，同一天相减再平均，± 是 95% 的范围
static std::string get_difference(const std::vector<DayResult>& results, const std::vector<DayResult>& base)
{
    if (&results == &base)
    {
        return "";
    }
    const double n = static_cast<double>(results.size());
    double mean = 0.0;
    double base_mean = 0.0;
    for (size_t i = 0; i < results.size(); ++i)
    {
        mean += (results[i].cost - base[i].cost) / n;
        base_mean += base[i].cost / n;
    }
    double square = 0.0;
    for (size_t i = 0; i < results.size(); ++i)
    {
        square += std::pow(results[i].cost - base[i].cost - mean, 2.0);
    }
    char text[64];
    std::snprintf(text, sizeof(text), "%+.1f%% ± %.1f", 100.0 * mean / base_mean,
                  100.0 * 1.96 * std::sqrt(square / (n - 1.0) / n) / base_mean);
    return text;
}

static void print_row(const std::string& name, const std::vector<DayResult>& results,
                      const std::vector<DayResult>& base)
{
    const DayResult sum = add_days(results);
    const double n = static_cast<double>(results.size());
    std::printf("| %s | %.0f | %s |", name.c_str(), get_mean_cost(results), get_difference(results, base).c_str());
    for (int k = 0; k < 3; ++k)
    {
        std::printf(" %.1f%% |", 100.0 * sum.on_time[k] / std::max(1, sum.count[k]));
    }
    std::printf(" %.0f | %.0f, %.0f | %.2f | %.0f%%, %d |\n", sum.people_delay / n, sum.rides / n, sum.peak_rides / n,
                sum.price / n, 100.0 * sum.lowest, sum.flat);
    std::fflush(stdout);
}

static World make_world(int robots, double tasks)
{
    World world;
    world.robot.robots = robots;
    world.robot.chargers = (robots + 1) / 2;
    world.day.tasks = tasks;
    return world;
}

static std::vector<Situation> make_loads()
{
    std::vector<Situation> list;
    const std::vector<std::pair<int, std::vector<double>>> loads = {
        {1, {30.0, 50.0}}, {2, {80.0, 120.0}}, {3, {120.0, 180.0, 230.0}}, {4, {240.0}}, {6, {360.0}}, {8, {480.0}}};
    for (const auto& item : loads)
    {
        for (const double tasks : item.second)
        {
            list.push_back({std::to_string(item.first) + " 台机器人，每天约 " +
                                std::to_string(static_cast<int>(tasks)) + " 件任务",
                            make_world(item.first, tasks),
                            {}});
        }
    }
    return list;
}

static std::vector<Situation> make_changes()
{
    const World usual = make_world(3, 180.0);
    std::vector<Situation> list;
    Trouble trouble;
    trouble.robot = 1;
    trouble.robot_since = 10.0 * HOUR;
    trouble.robot_until = 14.0 * HOUR;
    list.push_back({"一台机器人 10 点到 14 点坏了", usual, trouble});
    trouble = Trouble();
    trouble.lift_since = 12.0 * HOUR;
    trouble.lift_until = 12.5 * HOUR;
    list.push_back({"电梯 12 点停用半小时", usual, trouble});
    World world = usual;
    world.day.population = 500.0;
    list.push_back({"楼里 500 人，训练时最多 400", world, {}});
    world = usual;
    world.day.share = {0.35, 0.50, 0.15};
    list.push_back({"急件占 35%，训练时最多 22%", world, {}});
    world = usual;
    world.robot.capacity = 400.0;
    list.push_back({"电池只剩 400 Wh，训练时最少 500", world, {}});
    world = usual;
    world.lift.heights = {0.0, 4.5, 8.1, 11.7, 15.3, 18.9, 22.5, 26.1};
    world.lift.speed = 1.75;
    list.push_back({"八层楼、快一点的电梯，训练时都是五层", world, {}});
    world = usual;
    world.day.people_weight = 3.0;
    list.push_back({"把让人多等看得重三倍", world, {}});
    return list;
}

// 一趟坐一台和一趟能坐两台，两种派活的办法各比一遍
static void compare_team(const RlPolicy& net, int days)
{
    const std::vector<std::pair<int, double>> loads = {{2, 120.0}, {3, 180.0}, {4, 240.0},
                                                       {5, 300.0}, {6, 360.0}, {8, 480.0}};
    const RulePolicy rule = make_rule();
    std::printf(
        "| 机器人，每天约几件任务 | 派法 | 一趟几台 | 平均一天扣几分 | 和一趟一台比 | 急件准时 | 普通准时 | "
        "让人一共多等 min | 机器人坐几次，电梯几趟 | 机器人每次等电梯 s |\n");
    std::printf("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |\n");
    for (const auto& load : loads)
    {
        std::array<Situation, 2> situations;
        for (int k = 0; k < 2; ++k)
        {
            situations[k].world = make_world(load.first, load.second);
            situations[k].world.lift.robot_limit = k + 1;
            measure_profile(situations[k].world, 300, 800000);
        }
        for (const bool learned : {false, true})
        {
            const auto make = [&]
            {
                return [&, learned](const FleetSimulator& sim) {
                    return learned ? net.select(sim.get_view(), sim.get_candidates(), sim.get_estimator())
                                   : select_rule(rule, sim);
                };
            };
            const auto alone = run_days(situations[0], make, days);
            const auto together = run_days(situations[1], make, days);
            for (const auto* results : {&alone, &together})
            {
                const DayResult sum = add_days(*results);
                const double n = static_cast<double>(days);
                std::printf("| %d 台，%.0f 件 | %s | %d | %.0f | %s | %.1f%% | %.1f%% | %.0f | %.0f, %.0f | %.0f |\n",
                            load.first, load.second, learned ? "RL" : "规则法", results == &alone ? 1 : 2,
                            get_mean_cost(*results), get_difference(*results, alone).c_str(),
                            100.0 * sum.on_time[URGENT] / std::max(1, sum.count[URGENT]),
                            100.0 * sum.on_time[NORMAL] / std::max(1, sum.count[NORMAL]), sum.people_delay / n,
                            sum.rides / n, sum.trips / n, 60.0 * sum.lift_wait / std::max(1, sum.rides));
            }
            std::fflush(stdout);
        }
    }
}

int main(int argc, char** argv)
{
    RlPolicy net;
    if (argc < 3 || !net.load(argv[1]))
    {
        std::printf("用法: compare_policies 网络文件 load|change|team [天数] [往前推演跑几天，0 就不跑]\n");
        return 1;
    }
    const std::string kind = argv[2];
    const int days = argc > 3 ? std::atoi(argv[3]) : 1000;
    const int ahead = std::min(days, argc > 4 ? std::atoi(argv[4]) : 0);
    if (kind == "team")
    {
        compare_team(net, days);
        return 0;
    }
    for (Situation& situation : kind == "change" ? make_changes() : make_loads())
    {
        measure_profile(situation.world, 300, 800000);
        std::printf("\n**%s**，%d 天\n\n", situation.name.c_str(), days);
        std::printf(
            "| 办法 | 平均一天扣几分 | 和规则法比 | 急件准时 | 普通准时 | 不急的准时 | 让人一共多等 min | 坐电梯几趟，"
            "其中高峰 | 电费 元 | 最低电量，断电几次 |\n");
        std::printf("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |\n");
        const RulePolicy rule = make_rule();
        const auto by_rule = run_days(
            situation, [&] { return [&](const FleetSimulator& sim) { return select_rule(rule, sim); }; }, days);
        const auto by_simple = run_days(
            situation,
            []
            {
                return [](const FleetSimulator& sim)
                { return SimplePolicy().select(sim.get_view(), sim.get_candidates(), sim.get_estimator()); };
            },
            days);
        const auto by_net = run_days(
            situation,
            [&]
            {
                return [&](const FleetSimulator& sim)
                { return net.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()); };
            },
            days);
        print_row("常见派法", by_simple, by_rule);
        print_row("规则法", by_rule, by_rule);
        print_row("RL", by_net, by_rule);
        if (ahead > 0)
        {
            const auto start = std::chrono::steady_clock::now();
            const auto by_rollout = run_days(
                situation,
                [&]
                {
                    auto rollout = std::make_shared<RolloutPolicy>(
                        rule, situation.world.day, static_cast<int>(situation.world.lift.heights.size()));
                    return [rollout](const FleetSimulator& sim) { return rollout->select(sim); };
                },
                ahead);
            const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            const std::vector<DayResult> rule_part(by_rule.begin(), by_rule.begin() + ahead);
            const std::vector<DayResult> net_part(by_net.begin(), by_net.begin() + ahead);
            std::printf("\n往前推演算得慢，只跑了前 %d 天，每天要算 %.1f s：\n\n", ahead,
                        seconds * get_threads() / ahead);
            std::printf(
                "| 办法 | 平均一天扣几分 | 和规则法比 | 急件准时 | 普通准时 | 不急的准时 | 让人一共多等 min | "
                "坐电梯几趟，其中高峰 | 电费 元 | 最低电量，断电几次 |\n");
            std::printf("| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |\n");
            print_row("规则法", rule_part, rule_part);
            print_row("RL", net_part, rule_part);
            print_row("往前推演", by_rollout, rule_part);
        }
    }
    return 0;
}
