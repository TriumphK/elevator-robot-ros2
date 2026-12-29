#pragma once

#include "xju_scheduler/fleet_params.hpp"
#include "xju_scheduler/random.hpp"

#include <algorithm>
#include <vector>

namespace xju_scheduler
{
// 要坐电梯的一个人
struct Person
{
    double time; // 什么时候来按电梯
    int from;
    int to;
};

/*
    一件任务：到 from 层取东西，送到 to 层。两层相同就不用坐电梯；work 是在现场花的时间，装卸或者巡检
    ---walk 是取货点、送货点离那一层电梯口多远，按走路的时间算 s
*/
struct Task
{
    double time = 0.0; // 什么时候提出来的
    double due = 0.0;  // 最晚什么时候做完
    int urgency = NORMAL;
    int from = 0;
    int to = 0;
    double from_walk = 30.0;
    double to_walk = 30.0;
    double load_work = 30.0; // 预计
    double unload_work = 30.0;
    double real_load = 30.0; // 实际，调度时不知道
    double real_unload = 30.0;
};

// 一整天：什么时候有人坐电梯，什么时候来任务
struct DayScenario
{
    std::vector<Person> people;
    std::vector<Task> tasks;
};

/*
    随机生成 since 到 until 之间的一天
    ---人和任务都是随机到来，快慢随时间变
    ---每天总人数、任务总数、高峰的早晚也都不一样
*/
class DayGenerator
{
public:
    DayGenerator(const DayParams& day, int floor_count): params(day), floors(floor_count)
    {
    }

    DayScenario generate(Random& random) const
    {
        const double people_scale = random.uniform(1.0 - params.day_spread, 1.0 + params.day_spread);
        const double task_scale = random.uniform(1.0 - params.task_spread, 1.0 + params.task_spread);
        const double shift = random.uniform(-params.peak_shift, params.peak_shift);
        return generate(random, params.start, params.end, people_scale, task_scale, shift);
    }

    DayScenario generate(Random& random, double since, double until, double people_scale, double task_scale,
                         double shift) const
    {
        DayScenario day;
        add_people(random, since, until, people_scale, shift, day.people);
        add_tasks(random, since, until, task_scale, day.tasks);
        return day;
    }

    // 一天里任务来得快慢，平均是 1
    static double get_task_rate(double hour)
    {
        return hour < 8.0    ? 0.0
               : hour < 11.0 ? 1.15
               : hour < 13.0 ? 1.05
               : hour < 17.0 ? 1.10
               : hour < 19.5 ? 0.62
                             : 0.0;
    }

private:
    void add_people(Random& random, double since, double until, double scale, double shift,
                    std::vector<Person>& people) const
    {
        // 按最大的速率产生，再按当时的速率留下一部分
        const double per_second = params.population * params.lift_share * scale / 100.0 / 300.0;
        const double top = 9.0 * per_second;
        for (double t = since + random.exponential(1.0 / top); t < until; t += random.exponential(1.0 / top))
        {
            const TrafficRate rate = get_traffic((t - shift) / HOUR);
            double pick = random.uniform() * 9.0;
            if (pick < rate.up)
            {
                people.push_back({t, 0, 1 + random.index(floors - 1)});
            }
            else if ((pick -= rate.up) < rate.down)
            {
                people.push_back({t, 1 + random.index(floors - 1), 0});
            }
            else if (floors > 2 && (pick -= rate.down) < rate.inter)
            {
                const int from = 1 + random.index(floors - 1);
                int to = 1 + random.index(floors - 2);
                to += to >= from ? 1 : 0;
                people.push_back({t, from, to});
            }
        }
    }

    void add_tasks(Random& random, double since, double until, double scale, std::vector<Task>& tasks) const
    {
        const double first = std::max(since, params.task_start);
        const double last = std::min(until, params.task_end);
        const double per_second = params.tasks * scale / (params.task_end - params.task_start);
        const double top = 1.2 * per_second;
        for (double t = first + random.exponential(1.0 / top); t < last; t += random.exponential(1.0 / top))
        {
            if (random.uniform() * 1.2 < get_task_rate(t / HOUR))
            {
                tasks.push_back(make_task(random, t));
            }
        }
    }

    Task make_task(Random& random, double time) const
    {
        Task task;
        task.time = time;
        const double kind = random.uniform();
        task.urgency = kind < params.share[0] ? URGENT : kind < params.share[0] + params.share[1] ? NORMAL : FLEXIBLE;
        task.due = time + params.due[task.urgency] * random.uniform(0.8, 1.2);
        task.from_walk = random.uniform(15.0, 60.0);
        task.to_walk = random.uniform(15.0, 60.0);
        if (task.urgency == FLEXIBLE)
        {
            // 巡检、清洁：就在一层里，一去几分钟
            task.from = task.to = random.index(floors);
            task.load_work = random.uniform(240.0, 600.0);
            task.unload_work = 0.0;
        }
        else
        {
            // 一半从一楼送上去，四分之一送到一楼，其余在楼上几层之间或者同一层里
            const double way = random.uniform();
            task.from = way < 0.5 ? 0 : 1 + random.index(floors - 1);
            task.to = way >= 0.5 && way < 0.75 ? 0 : 1 + random.index(floors - 1);
            task.load_work = 30.0;
            task.unload_work = 40.0;
        }
        task.real_load = task.load_work * random.uniform(0.7, 1.5);
        task.real_unload = task.unload_work * random.uniform(0.5, 2.0);
        return task;
    }

    DayParams params;
    int floors;
};
} // namespace xju_scheduler
