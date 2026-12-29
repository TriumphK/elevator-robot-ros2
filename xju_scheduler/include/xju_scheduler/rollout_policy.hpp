#pragma once

#include "xju_scheduler/fleet_simulator.hpp"
#include "xju_scheduler/rule_policy.hpp"

#include <algorithm>
#include <vector>

namespace xju_scheduler
{
/*
    往前推演。每种安排都在仿真里往后试一段时间，之后照规则法派，选平均扣分最少的
    ---以后来什么任务、有多少人坐电梯并不知道，每次都随机造一段，几种安排用同一段，才好比较
    ---先每种试几次，差得多的淘汰掉，剩下的再多试几次
    ---比规则法准，但是要一直开着仿真算，而且仿真要和真的楼像
*/
class RolloutPolicy
{
public:
    double horizon = 5400.0;     // 往后推多久 s
    int samples = 32;            // 最后每种一共试几次
    double battery_value = 20.0; // 推完时少一格满电算几分

    RolloutPolicy(const RulePolicy& rule, const DayParams& day_params, int floors):
        base(rule),
        generator(day_params, floors),
        day(day_params),
        random(12345)
    {
    }

    int select(const FleetSimulator& now)
    {
        const int count = static_cast<int>(now.get_candidates().size());
        std::vector<double> cost(count, 0.0);
        std::vector<int> alive(count);
        for (int i = 0; i < count; ++i)
        {
            alive[i] = i;
        }
        const double time = now.get_time();
        for (int done = 0, batch = 8; done < samples && alive.size() > 1; done += batch)
        {
            for (int k = 0; k < batch; ++k)
            {
                FleetSimulator start(now);
                start.replace_future(generator.generate(random, time, std::min(day.end, time + horizon), 1.0, 1.0, 0.0),
                                     random);
                start.set_limit(time + horizon);
                for (int i : alive)
                {
                    FleetSimulator sim(start);
                    sim.take_cost();
                    sim.apply(i);
                    while (sim.advance() >= 0)
                    {
                        sim.apply(base.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()));
                    }
                    cost[i] += sim.take_cost() + battery_value * sim.get_missing_battery();
                }
            }
            std::sort(alive.begin(), alive.end(), [&cost](int a, int b) { return cost[a] < cost[b]; });
            alive.resize(std::max<size_t>(done + batch >= samples ? 1 : 2, (alive.size() + 1) / 2));
        }
        return alive[0];
    }

private:
    RulePolicy base;
    DayGenerator generator;
    DayParams day;
    Random random;
};
} // namespace xju_scheduler
