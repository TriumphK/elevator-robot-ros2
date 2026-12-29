#pragma once

#include "xju_scheduler/day_scenario.hpp"
#include "xju_scheduler/fleet_params.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace xju_scheduler
{
/*
    一部电梯，人和机器人一起用
    ---顺着一个方向走，沿途停靠同方向的人，走完再掉头；没有人叫就停在原地
    ---人先出先进，机器人最后进；位置不够，或者里面已经有一台机器人，就等下一趟。和现在的乘梯程序一样
    ---按事件往前推：get_next() 是下一件事的时刻，到时候调用 process()
*/
class LiftModel
{
public:
    static constexpr double NEVER = 1e18; // s

    explicit LiftModel(const LiftParams& lift = LiftParams()):
        params(lift),
        floors(static_cast<int>(lift.heights.size()))
    {
        reset(0.0);
    }

    void reset(double time)
    {
        for (int i = 0; i < MAX_FLOORS; ++i)
        {
            inside[i] = 0;
            waiting[i][0].clear();
            waiting[i][1].clear();
        }
        for (auto& robot : robots)
        {
            robot = Robot();
        }
        phase = Phase::IDLE;
        floor = 0;
        dir = 0;
        load = 0;
        rider = -1;
        next = NEVER;
        people = 0;
        people_time = 0.0;
        updated = time;
        stops = 0;
    }

    // 这段时间里电梯停用，门关着不走
    void pause(double since, double until)
    {
        pause_since = since;
        pause_until = until;
    }

    double get_next() const
    {
        return next;
    }

    // 到 time 为止，所有人等电梯和坐电梯的时间加起来 s
    double get_people_time(double time) const
    {
        return people_time + people * std::max(0.0, time - updated);
    }

    // 正在等电梯和坐电梯的有几个人
    int get_people() const
    {
        return people;
    }

    void add_person(const Person& person)
    {
        auto& queue = waiting[person.from][person.to > person.from];
        if (static_cast<int>(queue.size()) >= params.queue_limit)
        {
            people_time += params.stairs * std::abs(person.to - person.from);
            return;
        }
        count_people(person.time, 1);
        queue.push_back(person.to);
        wake(person.time, person.from, person.to > person.from ? 1 : -1);
    }

    // 机器人在 from 层叫电梯，要去 to 层
    void call(double time, int robot, int from, int to)
    {
        robots[robot] = {true, from, to, time, 0.0};
        if (can_take_robot())
        {
            wake(time, from, to > from ? 1 : -1);
        }
    }

    // 机器人这一趟等了多久 s，进了轿厢才知道
    double get_robot_wait(int robot) const
    {
        return robots[robot].waited;
    }

    // 这台机器人现在在不在轿厢里
    bool is_riding(int robot) const
    {
        return rider == robot;
    }

    // 处理 get_next() 时刻的事。有机器人到站就返回它的编号，leave_time 是它完全出来的时刻；否则返回 -1
    int process(double& leave_time)
    {
        const double time = next;
        int arrived = -1;
        switch (phase)
        {
            case Phase::MOVING:
                arrived = arrive(time, leave_time);
                break;
            case Phase::BOARDING:
                board(time);
                break;
            case Phase::CLOSING:
                depart(time);
                break;
            case Phase::IDLE:
                next = NEVER;
                break;
        }
        return arrived;
    }

    int stops = 0; // 一共停靠了几次

private:
    enum class Phase
    {
        IDLE,
        MOVING,
        BOARDING,
        CLOSING
    };

    struct Robot
    {
        bool calling = false;
        int from = 0;
        int to = 0;
        double time = 0.0;
        double waited = 0.0;
    };

    void count_people(double time, int change)
    {
        // 人出来的时刻可能比别的事件稍晚，按先后补齐
        people_time += people * (time - updated);
        updated = time;
        people += change;
    }

    bool can_take_robot() const
    {
        return rider < 0 && load + params.robot_size <= params.capacity;
    }

    int find_robot(int at, int way) const
    {
        int best = -1;
        for (int i = 0; i < MAX_ROBOTS; ++i)
        {
            const Robot& robot = robots[i];
            if (robot.calling && robot.from == at && (robot.to > at ? 1 : -1) == way &&
                (best < 0 || robot.time < robots[best].time))
            {
                best = i;
            }
        }
        return best;
    }

    // at 层有没有人或者机器人在等着往 way 方向走，而且还装得下
    bool has_call(int at, int way) const
    {
        return (load < params.capacity && !waiting[at][way > 0].empty()) ||
               (can_take_robot() && find_robot(at, way) >= 0);
    }

    bool has_stop(int at) const
    {
        return inside[at] > 0 || (rider >= 0 && robots[rider].to == at);
    }

    // 现在的方向上，前面还有没有要停的地方
    bool has_ahead(int way) const
    {
        for (int i = floor + way; i >= 0 && i < floors; i += way)
        {
            if (has_stop(i) || has_call(i, 1) || has_call(i, -1))
            {
                return true;
            }
        }
        return false;
    }

    // 下一个停哪一层，没有就返回 -1
    int select_target()
    {
        if (dir == 0)
        {
            int best = -1;
            for (int i = 0; i < floors; ++i)
            {
                if ((has_call(i, 1) || has_call(i, -1)) && (best < 0 || std::abs(i - floor) < std::abs(best - floor)))
                {
                    best = i;
                }
            }
            if (best >= 0)
            {
                dir = best > floor ? 1 : best < floor ? -1 : has_call(best, 1) ? 1 : -1;
            }
            return best;
        }
        for (int k = 0; k < 2; ++k)
        {
            int far = -1;
            for (int i = floor + dir; i >= 0 && i < floors; i += dir)
            {
                if (has_stop(i) || has_call(i, dir))
                {
                    return i;
                }
                if (has_call(i, -dir))
                {
                    far = i;
                }
            }
            if (far >= 0)
            {
                return far;
            }
            if (has_call(floor, -dir))
            {
                dir = -dir;
                return floor;
            }
            dir = -dir;
        }
        if (has_call(floor, 1) || has_call(floor, -1))
        {
            dir = has_call(floor, 1) ? 1 : -1;
            return floor;
        }
        dir = 0;
        return -1;
    }

    void start(double time, int target)
    {
        if (target >= 0 && time >= pause_since && time < pause_until)
        {
            phase = Phase::CLOSING;
            next = pause_until;
        }
        else if (target < 0)
        {
            phase = Phase::IDLE;
            next = NEVER;
        }
        else if (target == floor)
        {
            phase = Phase::BOARDING;
            next = time + params.door_open;
        }
        else
        {
            phase = Phase::MOVING;
            goal = target;
            depart_time = time;
            next = time + get_travel(floor, target);
        }
    }

    double get_travel(int a, int b) const
    {
        return params.start_stop + std::abs(params.heights[a] - params.heights[b]) / params.speed;
    }

    // 又有人叫了
    void wake(double time, int from, int way)
    {
        if (phase == Phase::IDLE)
        {
            dir = 0;
            start(time, select_target());
        }
        else if (phase == Phase::MOVING && load < params.capacity)
        {
            // 顺路、还没有开过去，就先停这一层
            const int heading = goal > floor ? 1 : -1;
            if (way == heading && (from - floor) * heading > 0 && (goal - from) * heading > 0)
            {
                const double arrival = depart_time + get_travel(floor, from);
                if (arrival - time > params.start_stop)
                {
                    goal = from;
                    next = arrival;
                }
            }
        }
    }

    int arrive(double time, double& leave_time)
    {
        ++stops;
        floor = goal;
        double t = time + params.door_open;
        for (int i = 0; i < inside[floor]; ++i)
        {
            t += params.person_move;
        }
        if (inside[floor] > 0)
        {
            leaving.push_back({t, inside[floor]});
            load -= inside[floor];
            inside[floor] = 0;
        }
        int arrived = -1;
        if (rider >= 0 && robots[rider].to == floor)
        {
            t += params.robot_leave;
            leave_time = t;
            arrived = rider;
            load -= params.robot_size;
            rider = -1;
        }
        phase = Phase::BOARDING;
        next = t;
        return arrived;
    }

    void board(double time)
    {
        for (const Leaving& group : leaving)
        {
            count_people(std::max(group.time, updated), -group.count);
        }
        leaving.clear();
        // 前面没有要停的地方了，就看有没有人要往回走
        if (dir == 0 || (!has_ahead(dir) && !has_call(floor, dir)))
        {
            const int back = dir == 0 ? 1 : -dir;
            dir = has_ahead(back) || has_call(floor, back) ? back : dir == 0 && has_call(floor, -1) ? -1 : dir;
        }
        double t = time;
        if (dir != 0)
        {
            auto& queue = waiting[floor][dir > 0];
            size_t count = 0;
            while (count < queue.size() && load < params.capacity)
            {
                ++inside[queue[count++]];
                ++load;
                t += params.person_move;
            }
            queue.erase(queue.begin(), queue.begin() + static_cast<long>(count));
            const int robot = find_robot(floor, dir);
            if (robot >= 0 && can_take_robot())
            {
                robots[robot].calling = false;
                robots[robot].waited = t - robots[robot].time;
                rider = robot;
                load += params.robot_size;
                t += params.robot_enter;
            }
        }
        if (t > time)
        {
            next = t; // 进来的这段时间里也许又有人到，再看一次
        }
        else
        {
            phase = Phase::CLOSING;
            next = time + params.door_close;
        }
    }

    void depart(double time)
    {
        // 正关门时又来了人，重新打开
        if (dir != 0 && has_call(floor, dir))
        {
            phase = Phase::BOARDING;
            next = time + params.door_open;
            return;
        }
        start(time, select_target());
    }

    struct Leaving
    {
        double time;
        int count;
    };

    LiftParams params;
    int floors;
    std::array<int, MAX_FLOORS> inside{};                            // 轿厢里要去每一层的人数
    std::array<std::array<std::vector<int>, 2>, MAX_FLOORS> waiting; // 每一层往下、往上等着的人，记的是要去几层
    std::array<Robot, MAX_ROBOTS> robots;
    std::vector<Leaving> leaving;
    Phase phase = Phase::IDLE;
    int floor = 0;
    int goal = 0;
    int dir = 0;
    int load = 0;
    int rider = -1;
    double depart_time = 0.0;
    double next = NEVER;
    int people = 0;
    double people_time = 0.0;
    double updated = 0.0;
    double pause_since = 0.0;
    double pause_until = 0.0;
};
} // namespace xju_scheduler
