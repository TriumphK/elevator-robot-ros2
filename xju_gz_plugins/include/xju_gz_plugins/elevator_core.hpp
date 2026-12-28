#pragma once

#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace xju_gz_plugins
{
// 速度改变 speed 的一段：加加速度、加速度都有上限，先慢慢加上去，再慢慢松开
class SpeedRamp
{
public:
    SpeedRamp() = default;

    SpeedRamp(double speed, double max_acc, double max_jerk): speed(speed), jerk(max_jerk)
    {
        jerk_time = std::min(max_acc / jerk, std::sqrt(speed / jerk));
        acc = jerk * jerk_time;
        time = acc > 0.0 ? speed / acc + jerk_time : 0.0;
    }

    double get_time() const
    {
        return time;
    }

    double get_length() const
    {
        return 0.5 * speed * time;
    }

    // 从 0 开始加速，t 时刻的位移和速度
    std::pair<double, double> get(double t) const
    {
        if (t <= jerk_time)
        {
            return {jerk * t * t * t / 6.0, 0.5 * jerk * t * t};
        }
        if (t <= time - jerk_time)
        {
            const double x0 = jerk * jerk_time * jerk_time * jerk_time / 6.0;
            const double v0 = 0.5 * jerk * jerk_time * jerk_time;
            const double s = t - jerk_time;
            return {x0 + v0 * s + 0.5 * acc * s * s, v0 + acc * s};
        }
        const double s = time - t;
        return {get_length() - speed * s + jerk * s * s * s / 6.0, speed - 0.5 * jerk * s * s};
    }

private:
    double speed = 0.0;
    double jerk = 1.0;
    double acc = 0.0;
    double jerk_time = 0.0;
    double time = 0.0;
};

/*
    从静止到静止的升降曲线，速度、加速度、加加速度都有上限，和真实电梯一样起步和停车都是缓的
    ---机器人的 IMU 靠起步、停车时的加速度判断电梯在动，所以曲线要像真的
    ---creep_speed 大于 0 时，停之前先减到这个速度，爬行 creep_time 秒再停。双速梯、液压梯就是这样平层的
*/
class MotionProfile
{
public:
    MotionProfile() = default;

    MotionProfile(double distance, double max_speed, double max_acc, double max_jerk, double creep_speed = 0.0,
                  double creep_time = 0.0):
        sign(distance < 0.0 ? -1.0 : 1.0),
        length(std::fabs(distance)),
        speed(max_speed),
        creep(std::min(creep_speed, max_speed)),
        creep_time(creep > 0.0 ? creep_time : 0.0)
    {
        landing = SpeedRamp(creep, max_acc, max_jerk);
        const auto set_speed = [&](double value)
        {
            speed = value;
            start = SpeedRamp(value, max_acc, max_jerk);
            brake = SpeedRamp(value - creep, max_acc, max_jerk);
        };
        set_speed(max_speed);
        // 距离太短时达不到最高速度，用二分法找能达到的速度
        if (get_ramp_length() > length)
        {
            double low = creep;
            double high = max_speed;
            for (int i = 0; i < 60; ++i)
            {
                set_speed(0.5 * (low + high));
                (get_ramp_length() > length ? high : low) = speed;
            }
            set_speed(low);
        }
        if (get_ramp_length() > length + 1e-6)
        {
            *this = MotionProfile(distance, max_speed, max_acc, max_jerk); // 短到没有地方爬行
            return;
        }
        cruise_time = speed > 0.0 ? std::max(0.0, (length - get_ramp_length()) / speed) : 0.0;
    }

    double get_duration() const
    {
        return start.get_time() + cruise_time + brake.get_time() + creep_time + landing.get_time();
    }

    double get_position(double t) const
    {
        return sign * get(t).first;
    }

    double get_velocity(double t) const
    {
        return sign * get(t).second;
    }

private:
    // 除了匀速，其他几段一共多长
    double get_ramp_length() const
    {
        return start.get_length() + brake.get_length() + creep * (brake.get_time() + creep_time) + landing.get_length();
    }

    std::pair<double, double> get(double t) const
    {
        t = std::clamp(t, 0.0, get_duration());
        if (t <= start.get_time())
        {
            return start.get(t);
        }
        if (t <= start.get_time() + cruise_time)
        {
            return {start.get_length() + speed * (t - start.get_time()), speed};
        }
        // 减速和加速对称，从停的地方往回算
        double left = get_duration() - t;
        if (left <= landing.get_time())
        {
            const auto [position, velocity] = landing.get(left);
            return {length - position, velocity};
        }
        left -= landing.get_time();
        double rest = length - landing.get_length();
        if (left <= creep_time)
        {
            return {rest - creep * left, creep};
        }
        left -= creep_time;
        rest -= creep * creep_time;
        const auto [position, velocity] = brake.get(left);
        return {rest - creep * left - position, creep + velocity};
    }

    double sign = 1.0;
    double length = 0.0;
    double speed = 0.0;
    double creep = 0.0;
    double creep_time = 0.0;
    double cruise_time = 0.0;
    SpeedRamp start;   // 起步
    SpeedRamp brake;   // 减到爬行的速度，不爬行就是减到停
    SpeedRamp landing; // 从爬行到停
};

struct ElevatorParams
{
    std::vector<double> floor_heights{0.0, 4.5, 8.1};
    double max_speed = 1.0;   // m/s
    double max_acc = 0.7;     // m/s^2
    double max_jerk = 1.0;    // m/s^3
    double door_time = 2.0;   // 开门或关门要多久
    double door_dwell = 5.0;  // 门开着等多久
    double start_delay = 0.8; // 关好门以后多久起步
    double stop_delay = 0.5;  // 停稳以后多久开门
    double creep_speed = 0.0; // 停层前爬行的速度，0 表示不爬行 m/s
    double creep_time = 0.0;  // 爬行多久
};

enum class ElevatorState
{
    IDLE, // 停着，门关着
    OPENING,
    OPEN,
    CLOSING,
    STARTING, // 门关好了，准备起步
    MOVING,
    STOPPING // 停稳了，准备开门
};

/*
    一部普通电梯的控制逻辑：记住按过的楼层，顺着当前方向依次停靠，到站开门，过一会儿关门
    ---门口有东西挡着时不关门，正在关的会重新打开（光幕）
    ---Gazebo 插件 elevator_system 和单元测试都用它
*/
class ElevatorCore
{
public:
    explicit ElevatorCore(const ElevatorParams& params = ElevatorParams(), int floor = 0): params(params), floor(floor)
    {
        height = params.floor_heights.at(floor);
    }

    // 楼层键。厅外的呼梯键和轿厢里的楼层键效果一样
    void press_floor(int target)
    {
        if (target < 0 || target >= static_cast<int>(params.floor_heights.size()))
        {
            return;
        }
        // 就在这一层，而且还没走：把门打开
        if (target == floor && state != ElevatorState::MOVING && state != ElevatorState::STOPPING)
        {
            press_open();
            return;
        }
        calls.insert(target);
    }

    // 开门键：重新开门，并且重新计时
    void press_open()
    {
        if (state == ElevatorState::MOVING || state == ElevatorState::STOPPING)
        {
            return;
        }
        if (state != ElevatorState::OPEN)
        {
            set_state(ElevatorState::OPENING);
        }
        else
        {
            state_time = 0.0;
        }
    }

    // 关门键
    void press_close()
    {
        if (state == ElevatorState::OPEN)
        {
            state_time = params.door_dwell;
        }
    }

    // 停层前以 speed 爬行 time 秒，从下一趟开始
    void set_creep(double speed, double time)
    {
        params.creep_speed = std::max(speed, 0.0);
        params.creep_time = std::max(time, 0.0);
    }

    void update(double dt, bool doorway_blocked)
    {
        state_time += dt;
        switch (state)
        {
            case ElevatorState::IDLE:
                if (!calls.empty())
                {
                    set_state(ElevatorState::STARTING);
                }
                break;
            case ElevatorState::OPENING:
                door = std::min(1.0, door + dt / params.door_time);
                if (door >= 1.0)
                {
                    set_state(ElevatorState::OPEN);
                }
                break;
            case ElevatorState::OPEN:
                if (doorway_blocked)
                {
                    // 光幕被挡住：至少再等 1 s
                    state_time = std::min(state_time, params.door_dwell - 1.0);
                }
                if (state_time >= params.door_dwell)
                {
                    set_state(ElevatorState::CLOSING);
                }
                break;
            case ElevatorState::CLOSING:
                if (doorway_blocked)
                {
                    set_state(ElevatorState::OPENING);
                    break;
                }
                door = std::max(0.0, door - dt / params.door_time);
                if (door <= 0.0)
                {
                    set_state(calls.empty() ? ElevatorState::IDLE : ElevatorState::STARTING);
                }
                break;
            case ElevatorState::STARTING:
                if (state_time >= params.start_delay)
                {
                    start();
                }
                break;
            case ElevatorState::MOVING:
                velocity = profile.get_velocity(state_time);
                height = start_height + profile.get_position(state_time);
                if (state_time >= profile.get_duration())
                {
                    floor = target;
                    height = params.floor_heights[floor];
                    velocity = 0.0;
                    calls.erase(floor);
                    set_state(ElevatorState::STOPPING);
                }
                break;
            case ElevatorState::STOPPING:
                if (state_time >= params.stop_delay)
                {
                    set_state(ElevatorState::OPENING);
                }
                break;
        }
    }

    ElevatorState get_state() const
    {
        return state;
    }

    // 轿厢地面的高度 m
    double get_height() const
    {
        return height;
    }

    double get_velocity() const
    {
        return velocity;
    }

    // 门开了多少，0 关着，1 全开
    double get_door() const
    {
        return door;
    }

    // 停着的楼层，运行中是出发的楼层
    int get_floor() const
    {
        return floor;
    }

    static std::string get_state_name(ElevatorState state)
    {
        static const char* names[] = {"IDLE", "OPENING", "OPEN", "CLOSING", "STARTING", "MOVING", "STOPPING"};
        return names[static_cast<int>(state)];
    }

private:
    void set_state(ElevatorState value)
    {
        state = value;
        state_time = 0.0;
    }

    // 顺着当前方向找最近的一层，没有就掉头
    void start()
    {
        calls.erase(floor);
        if (calls.empty())
        {
            set_state(ElevatorState::IDLE);
            return;
        }
        const auto above = calls.upper_bound(floor);
        const bool has_above = above != calls.end();
        const bool has_below = *calls.begin() < floor;
        if ((direction >= 0 && has_above) || !has_below)
        {
            target = *above;
            direction = 1;
        }
        else
        {
            target = *std::prev(calls.lower_bound(floor));
            direction = -1;
        }
        start_height = height;
        profile = MotionProfile(params.floor_heights[target] - height, params.max_speed, params.max_acc,
                                params.max_jerk, params.creep_speed, params.creep_time);
        set_state(ElevatorState::MOVING);
    }

    ElevatorParams params;
    int floor;
    int target = 0;
    int direction = 1;
    std::set<int> calls;
    ElevatorState state = ElevatorState::IDLE;
    double state_time = 0.0;
    double height = 0.0;
    double start_height = 0.0;
    double velocity = 0.0;
    double door = 0.0;
    MotionProfile profile;
};
} // namespace xju_gz_plugins
