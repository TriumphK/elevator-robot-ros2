#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <vector>

#include "xju_elevator/ride_estimator.hpp"

namespace xju_elevator
{
/*
    单元测试用的电梯：按速度曲线走，加上传感器噪声，喂给 RideEstimator
    ---传感器的好坏和 sensor_guard_node 一样判断：0.3 s 没有 IMU 数据算断流，恢复 2 s 以后才算好
*/
class RideSimulator
{
public:
    explicit RideSimulator(unsigned int seed = 1): random(seed)
    {
        estimator.set_health(0.0, SensorState::OK, SensorState::OK);
    }

    // 停着不动
    void wait(double duration)
    {
        run(duration, [](double) { return 0.0; });
    }

    /*
        升降 distance 米，最高速度 speed，加速度 acc
        ---landing_speed 大于 0：先减到这个速度，再慢慢走 landing_time 秒，最后以 landing_acc 停下
           双速梯、液压梯停层前会爬行；landing_time 取 0、landing_acc 取小一点，就是停得很缓的电梯
    */
    void ride(double distance, double speed = 1.0, double acc = 0.7, double landing_speed = 0.0,
              double landing_time = 0.0, double landing_acc = 0.7)
    {
        const double sign = distance < 0.0 ? -1.0 : 1.0;
        const double last = landing_speed > 0.0 ? landing_time + 0.5 * landing_speed / landing_acc : 0.0;
        const double length = std::fabs(distance) - landing_speed * last;
        // 不够长就达不到 speed
        const double drop = landing_speed * landing_speed;
        const double top = std::min(speed, std::sqrt(acc * length + 0.5 * drop));
        const double up = top / acc;
        const double cruise = std::max((length - 0.5 * top * top / acc - 0.5 * (top * top - drop) / acc) / top, 0.0);
        const double down = (top - landing_speed) / acc;
        const double slow = up + cruise + down;
        const double stop = landing_speed > 0.0 ? landing_speed / landing_acc : 0.0;
        run(slow + (landing_speed > 0.0 ? landing_time + stop : 0.0),
            [=](double t)
            {
                return t < up                    ? sign * acc
                       : t < up + cruise         ? 0.0
                       : t < slow                ? -sign * acc
                       : t < slow + landing_time ? 0.0
                                                 : -sign * landing_acc;
            });
        velocity = 0.0;
    }

    // 按 acc(t) 给加速度，走 duration 秒
    void run(double duration, const std::function<double(double)>& acc)
    {
        const int steps = static_cast<int>(std::lround(duration / DT));
        for (int i = 0; i < steps; ++i)
        {
            const double a = acc(i * DT);
            time += DT;
            velocity += a * DT;
            height += velocity * DT;
            drift += drift_rate * DT;
            if (on_step)
            {
                on_step(time);
            }
            const bool gap = time > gap_from && time < gap_to;
            if (time > gap_from + 0.3 && time < gap_to + 2.0)
            {
                estimator.set_health(time, SensorState::LOST, baro_alive ? SensorState::OK : SensorState::FROZEN);
            }
            else if (time > gap_to + 2.0)
            {
                gap_from = gap_to = std::numeric_limits<double>::infinity();
                set_health();
            }
            if (imu_alive && !gap)
            {
                estimator.add_imu(time, time - imu_time, 9.81 + imu_bias + a + acc_noise * noise(random), stationary,
                                  in_cabin);
                imu_time = time;
            }
            if (baro_alive && ++count % 3 == 0)
            {
                const double drop = 0.0341632 * air_pressure / (273.15 + air_temperature) * height;
                const double value = air_pressure - drop + drift + 3.0 * noise(random);
                estimator.add_pressure(time, count <= 3 * bad_pressures ? 101325.0 : value, in_cabin);
            }
            max_state = std::max(max_state, static_cast<int>(estimator.get_state()));
        }
    }

    // 传感器坏了，健康监视过 0.4 s 才发现，这里直接告诉它
    void fail_imu()
    {
        imu_alive = false;
        set_health();
    }

    void fail_baro()
    {
        baro_alive = false;
        set_health();
    }

    // 过 delay 秒以后，IMU 断 duration 秒
    void lose_imu(double delay, double duration)
    {
        gap_from = time + delay;
        gap_to = gap_from + duration;
    }

    void set_door(bool open, bool closed)
    {
        estimator.set_door(time, open, closed);
    }

    RideEstimator estimator;
    double time = 0.0;
    double velocity = 0.0;
    double height = 0.0;
    double drift = 0.0;      // 气压漂移 Pa
    double drift_rate = 0.0; // Pa/s
    double imu_bias = 0.05;
    double acc_noise = 0.03;
    double air_pressure = 101325.0; // 起点的气压 Pa
    double air_temperature = 15.0;  // 井道里的气温
    int bad_pressures = 0;          // 气压计上电以后，头几个读数是默认值
    bool stationary = true;
    bool in_cabin = true;
    bool imu_alive = true;
    bool baro_alive = true;
    int max_state = 0;
    std::function<void(double)> on_step;

private:
    static constexpr double DT = 0.02;

    // 坏了的算作卡死，马上就不能用
    void set_health()
    {
        estimator.set_health(time, imu_alive ? SensorState::OK : SensorState::FROZEN,
                             baro_alive ? SensorState::OK : SensorState::FROZEN);
    }

    std::mt19937 random;
    std::normal_distribution<double> noise{0.0, 1.0};
    int count = 0;
    double imu_time = 0.0;
    double gap_from = std::numeric_limits<double>::infinity();
    double gap_to = std::numeric_limits<double>::infinity();
};
} // namespace xju_elevator
