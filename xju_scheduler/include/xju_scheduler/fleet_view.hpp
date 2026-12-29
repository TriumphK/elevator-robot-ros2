#pragma once

#include "xju_scheduler/fleet_params.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace xju_scheduler
{
/*
    这栋楼平时什么时候等电梯等得久。机器人每次乘梯都记下等了多久，按一刻钟分段取平均
*/
class WaitProfile
{
public:
    static constexpr int BINS = 96;

    WaitProfile()
    {
        mean.fill(15.0);
    }

    // 一天里 time 秒的时候，平均要等多久 s。两段之间按比例过渡
    double get(double time) const
    {
        const double x = std::min(std::max(std::fmod(time, 24.0 * HOUR) / 900.0 - 0.5, 0.0), BINS - 1.001);
        const int i = static_cast<int>(x);
        return mean[i] + (x - i) * (mean[i + 1] - mean[i]);
    }

    std::array<double, BINS> mean;
};

// 调度时看得到的一台机器人
struct RobotView
{
    bool available = false; // 空闲着，或者在充电、随时可以走
    bool charging = false;
    int floor = 0;          // 空闲时的位置；忙的时候是做完手头的事以后的位置
    double walk = 20.0;     // 离电梯口多远 s
    double battery = 1.0;   // 忙的时候是做完手头的事以后预计剩多少
    double free_time = 0.0; // 预计多久以后空出来 s
};

// 还没有派出去的一件任务
struct TaskView
{
    int id = 0;
    int urgency = NORMAL;
    int from = 0;
    int to = 0;
    double from_walk = 30.0;
    double to_walk = 30.0;
    double load_work = 30.0;
    double unload_work = 30.0;
    double time = 0.0;
    double due = 0.0;
};

/*
    调度时知道的所有事情，仿真和真的机器人用同一套
    ---wait_ratio 是最近几趟实际等电梯的时间和平时比，大于 1 说明今天比平时挤
*/
struct FleetView
{
    double time = 0.0;
    int robot = 0; // 现在给哪一台派活
    std::vector<RobotView> robots;
    std::vector<TaskView> tasks;
    int free_chargers = 0;
    double wait_ratio = 1.0;
    int lift_waiting = 0; // 有几台机器人在等电梯
    int lift_inside = 0;  // 轿厢里有几台机器人
};

enum CandidateKind
{
    DO_TASK = 0,
    GO_CHARGE = 1, // 去充电，或者接着充
    STAY = 2       // 先等着
};

// 可以选的一种安排
struct Candidate
{
    int kind = STAY;
    int task = -1;            // FleetView::tasks 里的第几件
    double start = 0.0;       // 多久以后到取货点 s
    double finish = 0.0;      // 多久以后做完 s
    int rides = 0;            // 要坐几趟电梯
    double lift_wait = 0.0;   // 其中等电梯大约多久 s
    double battery = 0.0;     // 做完再回到充电桩，剩多少电
    double other_start = 0.0; // 换一台机器人去，最快多久能到取货点 s
    bool other_idle = false;  // 那一台现在是不是空着
};

// 估计一件事要花多久、用多少电
class Estimator
{
public:
    struct Cost
    {
        double start = 0.0;
        double finish = 0.0;
        double moving = 0.0;
        double wait = 0.0;
        int rides = 0;
    };

    Estimator(const LiftParams& lift_params, const RobotParams& robot_params, const WaitProfile& wait_profile):
        lift(lift_params),
        robot(robot_params),
        profile(wait_profile)
    {
    }

    // 同一层里从一处走到另一处，a、b 是各自到电梯口的时间
    static double walk_between(double a, double b)
    {
        return 0.6 * (a + b);
    }

    double ride(int from, int to) const
    {
        return lift.robot_enter + lift.door_close + lift.start_stop +
               std::abs(lift.heights[from] - lift.heights[to]) / lift.speed + lift.door_open + lift.robot_leave;
    }

    Cost estimate(double time, double ratio, int floor, double walk, const TaskView& task) const
    {
        Cost cost;
        go(time, ratio, floor, walk, task.from, task.from_walk, cost);
        cost.start = cost.finish;
        cost.finish += task.load_work;
        if (task.from != task.to || task.unload_work > 0.0)
        {
            go(time, ratio, task.from, task.from_walk, task.to, task.to_walk, cost);
        }
        cost.finish += task.unload_work;
        return cost;
    }

    // 从一处走到另一处，不在一层就坐电梯
    void go(double time, double ratio, int from, double from_walk, int to, double to_walk, Cost& cost) const
    {
        if (from == to)
        {
            const double t = walk_between(from_walk, to_walk);
            cost.finish += t;
            cost.moving += t;
            return;
        }
        const double wait = std::min(600.0, profile.get(time + cost.finish) * ratio);
        cost.finish += from_walk + wait + ride(from, to) + to_walk;
        cost.moving += from_walk + to_walk;
        cost.wait += wait;
        ++cost.rides;
    }

    // 用掉多少电，占总容量的比例
    double get_use(const Cost& cost) const
    {
        return (cost.moving * robot.moving_power + (cost.finish - cost.moving) * robot.standing_power) / HOUR /
               robot.capacity;
    }

    /*
        列出现在能选的安排。电量底线在这里把关，不管用哪种办法派活都越不过去
        ---做完任务、回到充电桩还剩 reserve 的任务才列出来；太多时留下最急的 max_tasks 件
        ---再等一会儿就回不去了，就不能等着，要去充电。充电桩都占着也去，到了请充得最满的那台让出来
        ---平时充电桩有空位才能去充电；正在充电的可以接着充
    */
    void list(const FleetView& view, std::vector<Candidate>& candidates, int max_tasks = 16) const
    {
        candidates.clear();
        const RobotView& self = view.robots[view.robot];
        const bool can_leave = !self.charging || self.battery >= robot.leave_level;
        Cost home;
        if (!self.charging)
        {
            go(view.time, view.wait_ratio, self.floor, self.walk, robot.charger_floor, robot.charger_walk, home);
        }
        const double wait_use = 600.0 * robot.standing_power / HOUR / robot.capacity;
        const bool must_charge = !self.charging && self.battery - get_use(home) - wait_use < robot.reserve;
        for (int i = 0; can_leave && i < static_cast<int>(view.tasks.size()); ++i)
        {
            const TaskView& task = view.tasks[i];
            const Cost cost = estimate(view.time, view.wait_ratio, self.floor, self.walk, task);
            Cost back;
            go(view.time + cost.finish, view.wait_ratio, task.to, task.to_walk, robot.charger_floor, robot.charger_walk,
               back);
            Candidate item;
            item.kind = DO_TASK;
            item.task = i;
            item.start = cost.start;
            item.finish = cost.finish;
            item.rides = cost.rides;
            item.lift_wait = cost.wait;
            item.battery = self.battery - get_use(cost) - get_use(back);
            if (item.battery < robot.reserve)
            {
                continue;
            }
            item.other_start = 7200.0;
            for (int k = 0; k < static_cast<int>(view.robots.size()); ++k)
            {
                const RobotView& other = view.robots[k];
                if (k == view.robot || other.battery < robot.reserve + 0.1)
                {
                    continue;
                }
                Cost reach;
                go(view.time + other.free_time, view.wait_ratio, other.floor, other.walk, task.from, task.from_walk,
                   reach);
                const double start = other.free_time + reach.finish;
                if (start < item.other_start)
                {
                    item.other_start = start;
                    item.other_idle = other.available && !other.charging;
                }
            }
            candidates.push_back(item);
        }
        if (static_cast<int>(candidates.size()) > max_tasks)
        {
            std::partial_sort(candidates.begin(), candidates.begin() + max_tasks, candidates.end(),
                              [&view](const Candidate& a, const Candidate& b)
                              { return view.tasks[a.task].due < view.tasks[b.task].due; });
            candidates.resize(max_tasks);
        }
        if (self.charging || must_charge || (view.free_chargers > 0 && self.battery < 0.95))
        {
            Candidate item;
            item.kind = GO_CHARGE;
            item.start = item.finish = home.finish;
            item.rides = home.rides;
            item.lift_wait = home.wait;
            item.battery = self.battery - get_use(home);
            candidates.push_back(item);
        }
        if (!self.charging && !must_charge)
        {
            Candidate item;
            item.kind = STAY;
            item.battery = self.battery;
            candidates.push_back(item);
        }
    }

    LiftParams lift;
    RobotParams robot;
    WaitProfile profile;
};
} // namespace xju_scheduler
