#pragma once

#include "xju_scheduler/day_scenario.hpp"
#include "xju_scheduler/fleet_params.hpp"
#include "xju_scheduler/fleet_view.hpp"
#include "xju_scheduler/lift_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace xju_scheduler
{
// 途中出的事，用来试调度方法扛不扛得住
struct Trouble
{
    int robot = -1; // 哪台机器人停用，-1 表示没有
    double robot_since = 0.0;
    double robot_until = 0.0;
    double lift_since = 0.0; // 电梯停用
    double lift_until = 0.0;
};

// 一天下来的结果
struct DayResult
{
    std::array<int, 3> count{}; // 三种任务各几件
    std::array<int, 3> on_time{};
    std::array<double, 3> late{}; // 一共晚了多少分钟
    std::array<double, 3> flow{}; // 从提出到做完一共多少分钟
    double people_delay = 0.0;    // 因为机器人，所有人一共多花了多少分钟
    int people = 0;               // 多少人次坐电梯
    double energy = 0.0;          // 充电用的电 kWh
    double price = 0.0;           // 电费 元
    int rides = 0;                // 机器人坐了几次电梯
    int trips = 0;                // 电梯有几趟是有机器人坐的，两台一起坐算一趟
    int peak_rides = 0;           // 其中在高峰的
    double lift_wait = 0.0;       // 机器人一共等了多久电梯 min
    double lowest = 1.0;          // 最低剩多少电
    int flat = 0;                 // 没电停在半路几次
    int unfinished = 0;           // 到最后也没做完的
    int decisions = 0;
    double cost = 0.0; // 总分，越低越好
};

/*
    几台机器人在一栋楼里工作一天，按事件往前推
    ---advance() 推进到有机器人要派活为止，返回它的编号；一天结束返回 -1
    ---get_view()、get_candidates() 是这时候看得到的情况和可以选的安排，apply() 照选的做
    ---take_cost() 是上次取之后又扣了多少分：任务晚了、让人多等了、电费
*/
class FleetSimulator
{
public:
    static constexpr double NEVER = 1e18;        // s
    static constexpr double STAY_TIME = 180.0;   // 等着的时候，隔多久再问一次 s
    static constexpr double CHARGE_TIME = 600.0; // 充电的时候，隔多久再问一次 s
    static constexpr double EXTRA_TIME = 4.0 * HOUR; // 下班以后最多再干多久。不急的任务最晚的也过了时间

    FleetSimulator(const LiftParams& lift_params, const RobotParams& robot_params, const DayParams& day_params,
                   const WaitProfile& profile):
        lift(lift_params),
        estimator(lift_params, robot_params, profile),
        robot_params(robot_params),
        day(day_params)
    {
    }

    void reset(const DayScenario& scenario, const Trouble& trouble_params = Trouble())
    {
        trouble = trouble_params;
        people = scenario.people;
        tasks = scenario.tasks;
        next_person = 0;
        released = 0;
        now = day.start;
        lift.reset(now);
        lift.pause(trouble.lift_since, trouble.lift_until);
        make_baseline();
        states.assign(tasks.size(), TaskState());
        open.clear();
        robots.assign(robot_params.robots, Robot());
        for (auto& robot : robots)
        {
            robot.floor = robot_params.charger_floor;
            robot.walk = robot_params.charger_walk;
            robot.battery = robot_params.morning_level;
            robot.power = robot_params.standing_power;
            robot.next = now;
            robot.updated = now;
        }
        pending.clear();
        result = DayResult();
        result.people = static_cast<int>(people.size());
        cost_people = 0.0;
        wait_ratio = 1.0;
        cost_sum = 0.0;
        finished = false;
        track_people = true;
        limit = NEVER;
    }

    int advance()
    {
        while (true)
        {
            while (!pending.empty())
            {
                const int id = pending.front();
                pending.erase(pending.begin());
                Robot& robot = robots[id];
                if (robot.state != State::IDLE && robot.state != State::CHARGING)
                {
                    continue;
                }
                if (stop_for_trouble(id))
                {
                    continue;
                }
                update_battery(robot);
                if (robot.state == State::CHARGING && robot.battery >= 0.995)
                {
                    robot.state = State::IDLE;
                }
                active = id;
                make_view();
                estimator.list(view, candidates);
                if (candidates.size() == 1)
                {
                    apply(0);
                    continue;
                }
                ++result.decisions;
                return id;
            }
            if (!step())
            {
                finish();
                return -1;
            }
        }
    }

    const FleetView& get_view() const
    {
        return view;
    }

    const std::vector<Candidate>& get_candidates() const
    {
        return candidates;
    }

    const Estimator& get_estimator() const
    {
        return estimator;
    }

    double get_time() const
    {
        return now;
    }

    // 往前推演时，到 time 就停下来，不算没做完的
    void set_limit(double time)
    {
        limit = time;
    }

    void apply(int index)
    {
        const Candidate& item = candidates[index];
        Robot& robot = robots[active];
        if (item.kind == STAY)
        {
            robot.state = State::IDLE;
            robot.next = now + STAY_TIME;
            return;
        }
        robot.steps.clear();
        robot.step = 0;
        if (item.kind == GO_CHARGE)
        {
            if (robot.state == State::CHARGING)
            {
                robot.next = now + CHARGE_TIME;
                return;
            }
            robot.job = CHARGE_JOB;
            add_trip(robot, robot.floor, robot.walk, robot_params.charger_floor, robot_params.charger_walk);
        }
        else
        {
            robot.job = view.tasks[item.task].id;
            const Task& task = tasks[robot.job];
            states[robot.job].taken = true;
            add_trip(robot, robot.floor, robot.walk, task.from, task.from_walk);
            robot.steps.push_back({StepType::WORK, task.real_load, task.load_work, 0});
            if (task.from != task.to || task.unload_work > 0.0)
            {
                add_trip(robot, task.from, task.from_walk, task.to, task.to_walk);
            }
            robot.steps.push_back({StepType::WORK, task.real_unload, task.unload_work, 0});
        }
        robot.state = State::BUSY;
        robot.estimate = now + item.finish;
        start_step(active);
    }

    double take_cost()
    {
        add_cost();
        const double value = cost_sum;
        cost_sum = 0.0;
        return value;
    }

    const DayResult& get_result() const
    {
        return result;
    }

    // 所有机器人一共差多少电才满，一台全空算 1
    double get_missing_battery() const
    {
        double sum = 0.0;
        for (const auto& robot : robots)
        {
            sum += 1.0 - robot.battery;
        }
        return sum;
    }

    /*
        把以后的事换成另外随机的一天，用来往前推演。已经提出来的任务、机器人和电梯现在的状态不变
        ---手头的事实际还要多久调度时并不知道，也重新随机
    */
    void replace_future(const DayScenario& future, Random& random)
    {
        people = future.people;
        next_person = 0;
        tasks.resize(released);
        states.resize(released);
        for (int id : open)
        {
            if (!states[id].taken)
            {
                tasks[id].real_load = tasks[id].load_work * random.uniform(0.7, 1.5);
                tasks[id].real_unload = tasks[id].unload_work * random.uniform(0.5, 2.0);
            }
        }
        tasks.insert(tasks.end(), future.tasks.begin(), future.tasks.end());
        states.resize(tasks.size());
        for (auto& robot : robots)
        {
            if (robot.state != State::BUSY)
            {
                continue;
            }
            for (size_t i = robot.step; i < robot.steps.size(); ++i)
            {
                Step& step = robot.steps[i];
                if (step.type == StepType::WORK)
                {
                    step.time = step.plan * random.uniform(0.6, 1.6);
                    if (static_cast<int>(i) == robot.step)
                    {
                        robot.next = std::max(now + 1.0, robot.step_start + step.time);
                    }
                }
            }
        }
        trouble.robot = -1;
        track_people = false;
        cost_people = lift.get_people_time(now);
    }

private:
    static constexpr int CHARGE_JOB = -2;
    static constexpr int NO_JOB = -1;

    enum class State
    {
        IDLE,
        BUSY,
        CHARGING,
        STOPPED // 坏了
    };

    enum class StepType
    {
        WALK,
        RIDE,
        WORK
    };

    struct Step
    {
        StepType type;
        double time; // 实际要多久 s；乘电梯不用填
        double plan; // 预计要多久
        int floor;   // 做完以后在哪一层
    };

    struct Robot
    {
        State state = State::IDLE;
        int floor = 0;
        double walk = 20.0;
        double battery = 1.0;
        double updated = 0.0;
        double power = 65.0;
        double next = 0.0;
        double step_start = 0.0;
        double estimate = 0.0; // 预计什么时候做完
        int job = NO_JOB;
        int step = 0;
        std::vector<Step> steps;
    };

    struct TaskState
    {
        bool taken = false;
        double counted = 0.0; // 晚到的分已经扣到什么时候
        bool late = false;
    };

    // 没有机器人的时候，人坐电梯一共要花多少时间
    void make_baseline()
    {
        baseline.clear();
        LiftModel alone(lift);
        size_t i = 0;
        for (double t = day.start; t <= day.end + EXTRA_TIME + 60.0; t += 60.0)
        {
            while (true)
            {
                const double person = i < people.size() ? people[i].time : NEVER;
                if (std::min(person, alone.get_next()) > t)
                {
                    break;
                }
                if (person <= alone.get_next())
                {
                    alone.add_person(people[i++]);
                }
                else
                {
                    alone.process();
                }
            }
            baseline.push_back(alone.get_people_time(t));
        }
    }

    double get_baseline(double time) const
    {
        const double x = std::max(0.0, (time - day.start) / 60.0);
        const size_t i = std::min(static_cast<size_t>(x), baseline.size() - 2);
        return baseline[i] + std::min(1.0, x - i) * (baseline[i + 1] - baseline[i]);
    }

    void add_trip(Robot& robot, int from, double from_walk, int to, double to_walk)
    {
        if (from == to)
        {
            robot.steps.push_back({StepType::WALK, Estimator::walk_between(from_walk, to_walk), 0.0, to});
        }
        else
        {
            robot.steps.push_back({StepType::WALK, from_walk, 0.0, from});
            robot.steps.push_back({StepType::RIDE, 0.0, 0.0, to});
            robot.steps.push_back({StepType::WALK, to_walk, 0.0, to});
        }
        robot.steps.back().plan = to_walk; // 走完以后离电梯口多远
    }

    void start_step(int id)
    {
        Robot& robot = robots[id];
        update_battery(robot);
        if (robot.step >= static_cast<int>(robot.steps.size()))
        {
            finish_job(id);
            return;
        }
        const Step& step = robot.steps[robot.step];
        robot.step_start = now;
        if (step.type == StepType::RIDE)
        {
            robot.power = robot_params.standing_power;
            robot.next = NEVER;
            lift.call(now, id, robot.floor, step.floor);
            ++result.rides;
            const TrafficRate rate = get_traffic(now / HOUR);
            result.peak_rides += rate.up + rate.down > 4.0 ? 1 : 0;
        }
        else
        {
            robot.power = step.type == StepType::WALK ? robot_params.moving_power : robot_params.standing_power;
            robot.next = now + step.time;
        }
    }

    void finish_step(int id)
    {
        Robot& robot = robots[id];
        const Step& step = robot.steps[robot.step];
        if (step.type != StepType::WORK)
        {
            robot.floor = step.floor;
        }
        if (step.type == StepType::WALK)
        {
            robot.walk = robot.step + 1 < static_cast<int>(robot.steps.size()) &&
                                 robot.steps[robot.step + 1].type == StepType::RIDE
                             ? 0.0
                             : step.plan;
        }
        ++robot.step;
        start_step(id);
    }

    void finish_job(int id)
    {
        Robot& robot = robots[id];
        robot.power = robot_params.standing_power;
        if (robot.job == CHARGE_JOB)
        {
            make_room();
            robot.state = State::CHARGING;
            robot.next = now + CHARGE_TIME;
            robot.job = NO_JOB;
            return;
        }
        complete_task(robot.job);
        robot.job = NO_JOB;
        robot.state = State::IDLE;
        robot.next = now + STAY_TIME;
        pending.push_back(id);
    }

    void complete_task(int id)
    {
        add_cost();
        const Task& task = tasks[id];
        ++result.count[task.urgency];
        const double late = std::max(0.0, now - task.due) / 60.0;
        result.late[task.urgency] += late;
        result.on_time[task.urgency] += late <= 0.0 ? 1 : 0;
        result.flow[task.urgency] += (now - task.time) / 60.0;
        open.erase(std::find(open.begin(), open.end(), id));
    }

    void update_battery(Robot& robot)
    {
        const double seconds = now - robot.updated;
        robot.updated = now;
        if (seconds <= 0.0)
        {
            return;
        }
        if (robot.state == State::CHARGING)
        {
            const double before = robot.battery;
            robot.battery = robot_params.charge(robot.battery, seconds);
            const double energy =
                (robot.battery - before) * robot_params.capacity / robot_params.charger_efficiency / 1000.0;
            const double price = energy * day.price[static_cast<int>((now - 0.5 * seconds) / HOUR) % 24];
            result.energy += energy;
            result.price += price;
            cost_sum += price * day.price_weight;
            result.cost += price * day.price_weight;
        }
        else
        {
            robot.battery -= robot.power * seconds / HOUR / robot_params.capacity;
            result.lowest = std::min(result.lowest, robot.battery);
            if (robot.battery <= 0.0)
            {
                // 没电停在半路，要叫人来推
                robot.battery = 0.02;
                ++result.flat;
                cost_sum += 100.0;
                result.cost += 100.0;
            }
        }
    }

    // 充电桩都占着，又来了一台不充不行的：充得最满的那台让出来
    void make_room()
    {
        int used = 0;
        Robot* fullest = nullptr;
        for (auto& robot : robots)
        {
            if (robot.state == State::CHARGING)
            {
                update_battery(robot);
                ++used;
                fullest = fullest == nullptr || robot.battery > fullest->battery ? &robot : fullest;
            }
        }
        if (used >= robot_params.chargers)
        {
            fullest->state = State::IDLE;
            fullest->next = now;
        }
    }

    // 从上次到现在：过了时间还没做完的任务、因为机器人多等的人
    void add_cost()
    {
        double cost = 0.0;
        for (int id : open)
        {
            const Task& task = tasks[id];
            const double since = std::max(task.due, states[id].counted);
            if (now > since)
            {
                cost += day.weight[task.urgency] * ((now - since) / 60.0 + (states[id].late ? 0.0 : day.late_start));
                states[id].counted = now;
                states[id].late = true;
            }
        }
        double extra = lift.get_people_time(now);
        if (track_people)
        {
            extra -= get_baseline(now);
        }
        const double delay = (extra - cost_people) / 60.0;
        cost_people = extra;
        result.people_delay += delay;
        cost += delay * day.people_weight;
        cost_sum += cost;
        result.cost += cost;
    }

    bool stop_for_trouble(int id)
    {
        if (id != trouble.robot || now < trouble.robot_since || now >= trouble.robot_until)
        {
            return false;
        }
        Robot& robot = robots[id];
        update_battery(robot);
        robot.state = State::STOPPED;
        robot.next = trouble.robot_until;
        return true;
    }

    // 处理下一件事，一天结束返回 false
    bool step()
    {
        const double person = next_person < people.size() ? people[next_person].time : NEVER;
        const double task = released < static_cast<int>(tasks.size()) ? tasks[released].time : NEVER;
        int first = -1;
        double robot_time = NEVER;
        bool busy = false;
        for (int i = 0; i < static_cast<int>(robots.size()); ++i)
        {
            busy = busy || robots[i].state == State::BUSY;
            if (robots[i].next < robot_time)
            {
                robot_time = robots[i].next;
                first = i;
            }
        }
        const double time = std::min({person, task, robot_time, lift.get_next()});
        if (time > limit)
        {
            now = std::max(now, limit);
            return false;
        }
        if ((time > day.end && open.empty() && !busy) || time > day.end + EXTRA_TIME || time == NEVER)
        {
            now = std::max(now, std::min(time, day.end + EXTRA_TIME));
            return false;
        }
        now = std::max(now, time);
        if (person <= time)
        {
            lift.add_person(people[next_person++]);
        }
        else if (lift.get_next() <= time)
        {
            lift.process();
            for (const auto& item : lift.get_arrived())
            {
                Robot& robot = robots[item.robot];
                robot.next = item.time;
                const double waited = lift.get_robot_wait(item.robot);
                result.lift_wait += waited / 60.0;
                const double usual = std::max(5.0, estimator.profile.get(robot.step_start));
                wait_ratio += 0.2 * (std::min(4.0, std::max(0.25, (waited + 5.0) / (usual + 5.0))) - wait_ratio);
                if (wait_log != nullptr)
                {
                    wait_log->push_back({robot.step_start, waited});
                }
            }
        }
        else if (task <= time)
        {
            release_task();
        }
        else
        {
            Robot& robot = robots[first];
            if (robot.state == State::BUSY)
            {
                finish_step(first);
            }
            else
            {
                if (robot.state == State::STOPPED)
                {
                    robot.state = State::IDLE;
                    robot.updated = now;
                }
                robot.next = now + STAY_TIME;
                pending.push_back(first);
            }
        }
        return true;
    }

    // 新来了一件任务，空着的和正在充电的机器人按离得近不近，挨个问一遍
    void release_task()
    {
        const int id = released++;
        states[id].counted = tasks[id].due;
        open.push_back(id);
        std::array<std::pair<double, int>, MAX_ROBOTS> order;
        int count = 0;
        for (int i = 0; i < static_cast<int>(robots.size()); ++i)
        {
            const Robot& robot = robots[i];
            if (robot.state == State::IDLE || robot.state == State::CHARGING)
            {
                Estimator::Cost cost;
                estimator.go(now, wait_ratio, robot.floor, robot.walk, tasks[id].from, tasks[id].from_walk, cost);
                const std::pair<double, int> item(cost.finish + (robot.state == State::CHARGING ? 60.0 : 0.0), i);
                int place = count++;
                for (; place > 0 && item < order[place - 1]; --place)
                {
                    order[place] = order[place - 1];
                }
                order[place] = item;
            }
        }
        for (int i = 0; i < count; ++i)
        {
            if (std::find(pending.begin(), pending.end(), order[i].second) == pending.end())
            {
                pending.push_back(order[i].second);
            }
        }
    }

    void make_view()
    {
        view.time = now;
        view.robot = active;
        view.wait_ratio = wait_ratio;
        view.robots.resize(robots.size());
        int used = 0;
        for (size_t i = 0; i < robots.size(); ++i)
        {
            Robot& robot = robots[i];
            update_battery(robot);
            RobotView& out = view.robots[i];
            out.available = robot.state == State::IDLE || robot.state == State::CHARGING;
            out.charging = robot.state == State::CHARGING;
            out.floor = robot.floor;
            out.walk = robot.walk;
            out.battery = robot.battery;
            out.free_time = 0.0;
            used += out.charging || robot.job == CHARGE_JOB ? 1 : 0;
            if (robot.state == State::STOPPED)
            {
                out.free_time = 7200.0;
            }
            else if (robot.state == State::BUSY)
            {
                out.free_time = std::max(20.0, robot.estimate - now);
                if (robot.job == CHARGE_JOB)
                {
                    out.floor = robot_params.charger_floor;
                    out.walk = robot_params.charger_walk;
                }
                else
                {
                    out.floor = tasks[robot.job].to;
                    out.walk = tasks[robot.job].to_walk;
                }
                out.battery -= out.free_time * 0.5 * (robot_params.moving_power + robot_params.standing_power) / HOUR /
                               robot_params.capacity;
            }
        }
        view.free_chargers = robot_params.chargers - used;
        view.lift_waiting = lift.count_waiting();
        view.lift_inside = lift.count_riding();
        view.tasks.clear();
        for (int id : open)
        {
            if (!states[id].taken)
            {
                const Task& task = tasks[id];
                view.tasks.push_back({id, task.urgency, task.from, task.to, task.from_walk, task.to_walk,
                                      task.load_work, task.unload_work, task.time, task.due});
            }
        }
    }

    void finish()
    {
        if (finished)
        {
            return;
        }
        finished = true;
        result.trips = lift.trips;
        add_cost();
        if (now >= limit)
        {
            return;
        }
        // 没做完的按再晚一个小时算；电池晚上按谷价补满
        for (int id : open)
        {
            const Task& task = tasks[id];
            ++result.unfinished;
            ++result.count[task.urgency];
            result.late[task.urgency] += std::max(0.0, now - task.due) / 60.0 + 60.0;
            cost_sum += day.weight[task.urgency] * 60.0;
            result.cost += day.weight[task.urgency] * 60.0;
        }
        for (auto& robot : robots)
        {
            update_battery(robot);
            const double energy =
                std::max(0.0, 1.0 - robot.battery) * robot_params.capacity / robot_params.charger_efficiency / 1000.0;
            result.energy += energy;
            result.price += energy * day.price[2];
            cost_sum += energy * day.price[2] * day.price_weight;
            result.cost += energy * day.price[2] * day.price_weight;
        }
    }

public:
    // 不为空时，把每一趟什么时候叫的电梯、等了多久记下来，用来统计平时等多久
    std::vector<std::pair<double, double>>* wait_log = nullptr;

private:
    LiftModel lift;
    Estimator estimator;
    RobotParams robot_params;
    DayParams day;
    Trouble trouble;
    std::vector<Person> people;
    std::vector<Task> tasks;
    std::vector<TaskState> states;
    std::vector<int> open; // 提出来了、还没有做完的
    std::vector<Robot> robots;
    std::vector<int> pending;
    std::vector<double> baseline;
    size_t next_person = 0;
    int released = 0;
    int active = 0;
    double now = 0.0;
    double cost_people = 0.0;
    double cost_sum = 0.0;
    double wait_ratio = 1.0;
    double limit = NEVER;
    bool finished = false;
    bool track_people = true;
    DayResult result;
    FleetView view;
    std::vector<Candidate> candidates;
};
} // namespace xju_scheduler
