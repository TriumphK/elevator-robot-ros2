#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace xju_scheduler
{
constexpr int MAX_FLOORS = 16;
constexpr int MAX_ROBOTS = 8;
constexpr double HOUR = 3600.0;

// 任务的缓急
enum Urgency
{
    URGENT = 0,  // 急件
    NORMAL = 1,  // 普通配送
    FLEXIBLE = 2 // 不急的，例如巡检、收垃圾，几个小时里做完就行
};

/*
    电梯。时间取自 xju_simu 五层楼场景的实测：83 趟一次坐成的乘梯，取中位数
    ---升降：3.5 s 加上高度除以 1 m/s。一层到五层 18.8 s
    ---机器人进轿厢 12.5 s，进去以后门再开 5 s，关门 3 s；停稳以后连开门一共 8.2 s 出来
    ---两台坐同一趟的时间是估的：等前一台停好，后一台才开始进
*/
struct LiftParams
{
    std::vector<double> heights = {0.0, 4.5, 8.1, 11.7, 15.3};
    double speed = 1.0;         // m/s
    double start_stop = 3.5;    // 加速和减速多花的时间 s
    double door_open = 2.5;     // 开门 s
    double door_close = 3.0;    // 关门 s
    double person_move = 1.0;   // 进出一个人 s
    double robot_enter = 17.5;  // 机器人进去，直到开始关门 s
    double robot_leave = 5.7;   // 门开了以后机器人出来 s
    int capacity = 10;          // 轿厢里最多站几个人
    int queue_limit = 8;        // 门口已经等着这么多人，后来的人就走楼梯
    double stairs = 30.0;       // 走楼梯一层 s
    int robot_size = 4;         // 一台机器人占几个人的位置
    int robot_limit = 1;        // 一趟最多坐几台机器人
    double robot_follow = 12.5; // 两台从同一层一起上，后面那台多花的时间 s
    double robot_pass = 1.5;    // 轿厢里还有别的机器人时，出来要绕过它 s
};

/*
    机器人和充电桩
    ---电池、充电时间参照普渡 BellaBot Pro：25.6 Ah，约 0.66 kWh，4.5 h 充满
    ---功率是估的：BellaBot Pro 空载 10 h，平均 66 W；带机械臂和电脑的按 1.5 倍算
*/
struct RobotParams
{
    int robots = 3;
    int chargers = 2; // 充电桩都在 charger_floor
    int charger_floor = 0;
    double charger_walk = 20.0;   // 充电桩离电梯口多远 s
    double capacity = 660.0;      // Wh
    double moving_power = 130.0;  // 走路时 W
    double standing_power = 65.0; // 停着、乘电梯、等待时 W
    double charge_power = 180.0;  // 电量 80% 以下 W
    double full_power = 35.0;     // 快充满时 W，80% 以上从 charge_power 慢慢降到这个值
    double charger_efficiency = 0.9;
    double reserve = 0.15;      // 电量底线：做完任务、回到充电桩时至少剩这么多
    double leave_level = 0.30;  // 电量到这么多才可以离开充电桩
    double morning_level = 1.0; // 早上开始时的电量

    // 充电 seconds 以后的电量
    double charge(double level, double seconds) const
    {
        const double knee = 0.8;
        const double hours = seconds / HOUR;
        double left = hours;
        if (level < knee)
        {
            const double need = (knee - level) * capacity / charge_power;
            if (need >= hours)
            {
                return level + hours * charge_power / capacity;
            }
            level = knee;
            left = hours - need;
        }
        // 功率随电量线性下降：dE/dt = charge_power - slope * (level - knee)
        const double slope = (charge_power - full_power) / (1.0 - knee);
        const double top = charge_power / slope;
        return std::min(1.0, knee + top - (top - (level - knee)) * std::exp(-slope * left / capacity));
    }
};

// 一天里的事情
struct DayParams
{
    double start = 7.5 * HOUR;
    double end = 20.0 * HOUR;
    double task_start = 8.0 * HOUR;
    double task_end = 19.5 * HOUR;
    double tasks = 180.0;                                 // 平均一天几件任务
    std::array<double, 3> share = {0.15, 0.60, 0.25};     // 急件、普通、不急的各占多少
    std::array<double, 3> due = {600.0, 1800.0, 10800.0}; // 提出以后多久之内要做完 s
    std::array<double, 3> weight = {3.0, 1.0, 0.5};       // 晚一分钟算几分
    double late_start = 3.0;                              // 一过时间，先按晚了这么多分钟算
    double population = 300.0;                            // 楼里多少人
    double lift_share = 0.7;                              // 多少人次坐电梯，其余走楼梯
    double day_spread = 0.25;                             // 每天人多人少，上下差多少
    double task_spread = 0.20;                            // 每天任务多少，上下差多少
    double peak_shift = 900.0;                            // 高峰每天会早一点或者晚一点 s
    double people_weight = 1.0;                           // 让一个人多等一分钟算几分
    double price_weight = 1.0;                            // 一元电费算几分

    // 分时电价 元/kWh，按小时
    std::array<double, 24> price = {0.35, 0.35, 0.35, 0.35, 0.35, 0.35, 0.65, 0.65, 0.65, 0.35, 0.35, 0.20,
                                    0.20, 0.20, 0.35, 0.65, 0.65, 1.10, 1.10, 1.10, 0.65, 0.65, 0.35, 0.35};
};

/*
    人坐电梯的规律：每 5 分钟有百分之几的人要上楼、下楼、在楼上几层之间走动
    ---午间和早高峰的数取自 Stanhope 2004 年对伦敦办公楼的调查，平峰是估的
*/
struct TrafficRate
{
    double up = 0.0;
    double down = 0.0;
    double inter = 0.0;
};

inline TrafficRate get_traffic(double hour)
{
    struct Point
    {
        double hour, up, down, inter;
    };
    static const std::vector<Point> table = {
        {7.5, 0.5, 0.0, 0.0},  {8.25, 2.0, 0.2, 0.1},  {8.75, 6.0, 0.3, 0.2}, {9.25, 2.0, 0.4, 0.3},
        {9.75, 0.6, 0.6, 0.4}, {11.75, 0.6, 0.8, 0.4}, {12.0, 3.0, 5.0, 0.3}, {12.6, 3.0, 5.0, 0.3},
        {12.7, 3.0, 3.0, 0.3}, {13.3, 3.0, 3.0, 0.3},  {13.4, 5.0, 3.0, 0.3}, {13.95, 5.0, 3.0, 0.3},
        {14.2, 0.6, 0.6, 0.4}, {17.0, 0.6, 0.8, 0.4},  {17.5, 0.4, 3.0, 0.2}, {17.9, 0.3, 6.0, 0.1},
        {18.4, 0.2, 3.0, 0.1}, {19.0, 0.1, 1.0, 0.05}, {20.0, 0.1, 0.4, 0.0}};
    if (hour <= table.front().hour || hour >= table.back().hour)
    {
        return {};
    }
    size_t i = 1;
    while (table[i].hour < hour)
    {
        ++i;
    }
    const Point& a = table[i - 1];
    const Point& b = table[i];
    const double k = (hour - a.hour) / (b.hour - a.hour);
    return {a.up + k * (b.up - a.up), a.down + k * (b.down - a.down), a.inter + k * (b.inter - a.inter)};
}
} // namespace xju_scheduler
