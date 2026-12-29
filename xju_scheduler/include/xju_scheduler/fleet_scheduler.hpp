#pragma once

#include "xju_scheduler/fleet_params.hpp"
#include "xju_scheduler/fleet_view.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace xju_scheduler
{
/*
    管着几台真的机器人：记住每台在哪、剩多少电、在做什么，有机器人空出来或者来了新任务，就问一次派活的办法
    ---不依赖 ROS。task_scheduler_node 把动作的结果、电量告诉它，再照它给的命令去做
    ---什么时候问、问的时候看得到什么，都和 FleetSimulator 一样，仿真里练出来的网络拿来就能用
*/
class FleetScheduler
{
public:
    enum class State
    {
        OFFLINE, // 没有收到过电量，或者断了联系、出了故障
        IDLE,
        WORKING,
        GOING_CHARGE,
        CHARGING
    };

    // 在不在用电梯
    enum class LiftUse
    {
        NONE,
        WAITING, // 在电梯口等
        INSIDE   // 在轿厢里
    };

    struct Robot
    {
        std::string name;
        State state = State::OFFLINE;
        LiftUse lift_use = LiftUse::NONE;
        int floor = 0;      // 做完手头的事以后在哪一层
        double walk = 20.0; // 离电梯口多远 s
        double battery = 1.0;
        int task = -1;         // 在做的任务
        int charger = -1;      // 占着几号充电桩，-1 是没有占
        double estimate = 0.0; // 预计什么时候做完
        double ask_time = 0.0; // 什么时候再问一次
    };

    enum class TaskStatus
    {
        WAITING,
        DOING,
        DONE,
        FAILED
    };

    struct Task
    {
        TaskView view;
        std::string name;
        TaskStatus status = TaskStatus::WAITING;
        int robot = -1;
        double finish_time = 0.0;
    };

    // 要某台机器人去做的事
    struct Order
    {
        enum class Kind
        {
            DO_TASK,
            GO_CHARGE,
            LEAVE_CHARGER // 给别人腾地方
        };
        Kind kind = Kind::DO_TASK;
        int robot = 0;
        int task = -1;
        int charger = -1;
    };

    using Policy = std::function<int(const FleetView&, const std::vector<Candidate>&, const Estimator&)>;

    static constexpr double STAY_TIME = 180.0;
    static constexpr double CHARGE_TIME = 600.0;

    FleetScheduler(const LiftParams& lift, const RobotParams& robot_params, const WaitProfile& profile,
                   const std::vector<std::string>& names, Policy select):
        estimator(lift, robot_params, profile),
        params(robot_params),
        policy(std::move(select)),
        chargers(robot_params.chargers, -1)
    {
        for (const auto& name : names)
        {
            Robot robot;
            robot.name = name;
            robot.floor = robot_params.charger_floor;
            robot.walk = robot_params.charger_walk;
            robots.push_back(robot);
        }
    }

    const std::vector<Robot>& get_robots() const
    {
        return robots;
    }

    const std::map<int, Task>& get_tasks() const
    {
        return tasks;
    }

    const WaitProfile& get_profile() const
    {
        return estimator.profile;
    }

    double get_wait_ratio() const
    {
        return wait_ratio;
    }

    int add_task(double time, const std::string& name, TaskView view)
    {
        view.id = next_id++;
        view.time = time;
        tasks[view.id] = {view, name, TaskStatus::WAITING, -1, 0.0};
        // 空着的、在充电的，谁离得近先问谁
        std::vector<std::pair<double, int>> order;
        for (int i = 0; i < static_cast<int>(robots.size()); ++i)
        {
            const Robot& robot = robots[i];
            if (robot.state == State::IDLE || robot.state == State::CHARGING)
            {
                Estimator::Cost cost;
                estimator.go(time, wait_ratio, robot.floor, robot.walk, view.from, view.from_walk, cost);
                order.push_back({cost.finish + (robot.state == State::CHARGING ? 60.0 : 0.0), i});
            }
        }
        std::sort(order.begin(), order.end());
        for (const auto& item : order)
        {
            ask(item.second);
        }
        return view.id;
    }

    // 还没有开始做的才能取消
    bool cancel_task(int id)
    {
        const auto it = tasks.find(id);
        if (it == tasks.end() || it->second.status != TaskStatus::WAITING)
        {
            return false;
        }
        tasks.erase(it);
        return true;
    }

    // 做完的和出了问题的任务，最近的排在前面
    std::vector<int> get_finished() const
    {
        std::vector<int> ids;
        for (const auto& item : tasks)
        {
            if (item.second.status == TaskStatus::DONE || item.second.status == TaskStatus::FAILED)
            {
                ids.push_back(item.first);
            }
        }
        std::stable_sort(ids.begin(), ids.end(),
                         [this](int a, int b) { return tasks.at(a).finish_time > tasks.at(b).finish_time; });
        return ids;
    }

    // 做完的任务只留最近 count 件
    void forget(size_t count)
    {
        const std::vector<int> ids = get_finished();
        for (size_t i = count; i < ids.size(); ++i)
        {
            tasks.erase(ids[i]);
        }
    }

    void set_battery(int id, double time, double battery)
    {
        Robot& robot = robots[id];
        robot.battery = battery;
        if (robot.state == State::OFFLINE)
        {
            robot.state = State::IDLE;
            robot.task = -1;
            robot.ask_time = time;
        }
    }

    void set_place(int id, int floor, double walk)
    {
        robots[id].floor = floor;
        robots[id].walk = walk;
    }

    void set_lift_use(int id, LiftUse use)
    {
        robots[id].lift_use = use;
    }

    // 联系不上了，或者出了故障。手头的任务由 fail_task 处理
    void set_offline(int id)
    {
        robots[id].state = State::OFFLINE;
        robots[id].lift_use = LiftUse::NONE;
        release_charger(id);
    }

    void finish_task(int id, double time)
    {
        Robot& robot = robots[id];
        if (robot.task >= 0)
        {
            Task& task = tasks[robot.task];
            task.status = TaskStatus::DONE;
            task.finish_time = time;
        }
        set_idle(id, time);
    }

    // 没做成。东西还没有取到的话，放回去给别人做
    void fail_task(int id, double time, bool loaded)
    {
        Robot& robot = robots[id];
        if (robot.task >= 0)
        {
            Task& task = tasks[robot.task];
            task.status = loaded ? TaskStatus::FAILED : TaskStatus::WAITING;
            task.finish_time = time;
            task.robot = loaded ? id : -1;
            for (int i = 0; i < static_cast<int>(robots.size()); ++i)
            {
                if (!loaded && i != id)
                {
                    ask(i);
                }
            }
        }
        robot.task = -1;
    }

    void arrive_charger(int id, double time)
    {
        Robot& robot = robots[id];
        robot.state = State::CHARGING;
        robot.ask_time = time + CHARGE_TIME;
        ask_later(id);
    }

    void set_idle(int id, double time)
    {
        Robot& robot = robots[id];
        robot.task = -1;
        robot.state = State::IDLE;
        robot.ask_time = time;
    }

    // time 秒时叫的电梯，等了 wait 秒。今天比平时挤不挤，还有平时什么时候挤，都从这里学
    void add_wait(double time, double wait)
    {
        const double usual = std::max(5.0, estimator.profile.get(time));
        wait_ratio += 0.2 * (std::min(4.0, std::max(0.25, (wait + 5.0) / (usual + 5.0))) - wait_ratio);
        double& mean = estimator.profile.mean[static_cast<int>(time / 900.0) % WaitProfile::BINS];
        mean += 0.1 * (std::min(wait, 600.0) - mean);
    }

    /*
        看看现在要不要派活，要就返回 true，order 是要做的事。反复调用，直到返回 false
    */
    bool update(double time, Order& order)
    {
        for (int i = 0; i < static_cast<int>(robots.size()); ++i)
        {
            const Robot& robot = robots[i];
            if ((robot.state == State::IDLE || robot.state == State::CHARGING) && time >= robot.ask_time)
            {
                ask(i);
            }
        }
        while (!pending.empty())
        {
            const int id = pending.front();
            pending.erase(pending.begin());
            Robot& robot = robots[id];
            if (robot.state != State::IDLE && robot.state != State::CHARGING)
            {
                continue;
            }
            make_view(time, id);
            estimator.list(view, candidates);
            const int choice = candidates.size() == 1 ? 0 : policy(view, candidates, estimator);
            const Candidate& item = candidates[choice];
            if (item.kind == STAY || (item.kind == GO_CHARGE && robot.state == State::CHARGING))
            {
                robot.ask_time = time + (item.kind == STAY ? STAY_TIME : CHARGE_TIME);
                continue;
            }
            robot.estimate = time + item.finish;
            if (item.kind == GO_CHARGE)
            {
                if (take_charger(id, order))
                {
                    ask_first(id); // 先让别人腾地方，下一次再派它去
                    return true;
                }
                robot.state = State::GOING_CHARGE;
                robot.floor = params.charger_floor;
                robot.walk = params.charger_walk;
                order = {Order::Kind::GO_CHARGE, id, -1, robot.charger};
                return true;
            }
            release_charger(id);
            Task& task = tasks[view.tasks[item.task].id];
            task.status = TaskStatus::DOING;
            task.robot = id;
            robot.state = State::WORKING;
            robot.task = task.view.id;
            robot.floor = task.view.to;
            robot.walk = task.view.to_walk;
            order = {Order::Kind::DO_TASK, id, robot.task, -1};
            return true;
        }
        return false;
    }

private:
    void ask(int id)
    {
        if (std::find(pending.begin(), pending.end(), id) == pending.end())
        {
            pending.push_back(id);
        }
    }

    void ask_first(int id)
    {
        pending.insert(pending.begin(), id);
    }

    void ask_later(int id)
    {
        pending.erase(std::remove(pending.begin(), pending.end(), id), pending.end());
    }

    void release_charger(int id)
    {
        for (int& robot : chargers)
        {
            robot = robot == id ? -1 : robot;
        }
        robots[id].charger = -1;
    }

    // 占一个空的充电桩。都占着就请充得最满的那台让出来，这时返回 true，order 是让它挪开
    bool take_charger(int id, Order& order)
    {
        int fullest = -1;
        for (int i = 0; i < static_cast<int>(chargers.size()); ++i)
        {
            const int other = chargers[i];
            if (other < 0 || other == id)
            {
                release_charger(id);
                chargers[i] = id;
                robots[id].charger = i;
                return false;
            }
            if (robots[other].state != State::GOING_CHARGE &&
                (fullest < 0 || robots[other].battery > robots[fullest].battery))
            {
                fullest = other;
            }
        }
        if (fullest < 0)
        {
            // 占着的都还在路上，和第一台说好轮流用
            robots[id].charger = 0;
            return false;
        }
        const int charger = robots[fullest].charger;
        release_charger(fullest);
        robots[fullest].state = State::IDLE;
        robots[fullest].ask_time = 1e18; // 挪开以后由 set_idle 恢复
        order = {Order::Kind::LEAVE_CHARGER, fullest, -1, charger};
        return true;
    }

    void make_view(double time, int id)
    {
        view.time = time;
        view.robot = id;
        view.wait_ratio = wait_ratio;
        view.lift_waiting = 0;
        view.lift_inside = 0;
        view.robots.resize(robots.size());
        int used = 0;
        for (size_t i = 0; i < robots.size(); ++i)
        {
            const Robot& robot = robots[i];
            RobotView& out = view.robots[i];
            out.available = robot.state == State::IDLE || robot.state == State::CHARGING;
            out.charging = robot.state == State::CHARGING && robot.battery < 0.995;
            out.floor = robot.floor;
            out.walk = robot.walk;
            out.battery = robot.battery;
            out.free_time = 0.0;
            used += out.charging || robot.state == State::GOING_CHARGE ? 1 : 0;
            view.lift_waiting += robot.lift_use == LiftUse::WAITING ? 1 : 0;
            view.lift_inside += robot.lift_use == LiftUse::INSIDE ? 1 : 0;
            if (robot.state == State::OFFLINE)
            {
                out.free_time = 7200.0;
            }
            else if (!out.available)
            {
                out.free_time = std::max(20.0, robot.estimate - time);
                out.battery -=
                    out.free_time * 0.5 * (params.moving_power + params.standing_power) / HOUR / params.capacity;
            }
        }
        view.free_chargers = params.chargers - used;
        view.tasks.clear();
        for (const auto& item : tasks)
        {
            if (item.second.status == TaskStatus::WAITING)
            {
                view.tasks.push_back(item.second.view);
            }
        }
    }

    Estimator estimator;
    RobotParams params;
    Policy policy;
    std::vector<Robot> robots;
    std::vector<int> chargers; // 每个充电桩被哪一台占着
    std::map<int, Task> tasks;
    std::vector<int> pending;
    int next_id = 1;
    double wait_ratio = 1.0;
    FleetView view;
    std::vector<Candidate> candidates;
};
} // namespace xju_scheduler
