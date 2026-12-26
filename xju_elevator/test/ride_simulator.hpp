#pragma once

#include <cmath>
#include <functional>
#include <limits>
#include <random>

#include "xju_elevator/ride_estimator.hpp"

namespace xju_elevator
{
/*
    单元测试用的电梯：梯形速度曲线，加上传感器噪声，喂给 RideEstimator
*/
class RideSimulator
{
public:
    explicit RideSimulator(unsigned int seed = 1): random(seed)
    {
        estimator.set_health(true, true);
    }

    // 停着不动
    void wait(double duration)
    {
        run(duration, [](double) { return 0.0; });
    }

    // 升降 distance 米，最高速度 speed，加速度 acc
    void ride(double distance, double speed = 1.0, double acc = 0.7)
    {
        const double sign = distance < 0.0 ? -1.0 : 1.0;
        const double length = std::fabs(distance);
        double ramp = speed / acc;
        double cruise = length / speed - ramp;
        if (cruise < 0.0)
        {
            ramp = std::sqrt(length / acc);
            cruise = 0.0;
        }
        run(2.0 * ramp + cruise,
            [=](double t) { return t < ramp            ? sign * acc
                                   : t < ramp + cruise ? 0.0
                                                       : -sign * acc; });
        velocity = 0.0;
    }

    // 按 acc(t) 给加速度，走 duration 秒
    void run(double duration, const std::function<double(double)>& acc)
    {
        const double dt = 0.02;
        const int steps = static_cast<int>(std::lround(duration / dt));
        for (int i = 0; i < steps; ++i)
        {
            const double a = acc(i * dt);
            time += dt;
            velocity += a * dt;
            height += velocity * dt;
            drift += drift_rate * dt;
            if (on_step)
            {
                on_step(time);
            }
            if (imu_alive)
            {
                estimator.add_imu(time, 9.81 + imu_bias + a + 0.03 * noise(random), stationary, in_cabin);
            }
            if (baro_alive && ++count % 3 == 0)
            {
                estimator.add_pressure(time, 101000.0 - 12.0 * height + drift + 3.0 * noise(random), in_cabin);
            }
            max_state = std::max(max_state, static_cast<int>(estimator.get_state()));
        }
    }

    // 传感器坏了，健康监视过 0.4 s 才发现，这里直接告诉它
    void fail_imu()
    {
        imu_alive = false;
        estimator.set_health(false, baro_alive);
    }

    void fail_baro()
    {
        baro_alive = false;
        estimator.set_health(imu_alive, false);
    }

    RideEstimator estimator;
    double time = 0.0;
    double velocity = 0.0;
    double height = 0.0;
    double drift = 0.0;      // 气压漂移 Pa
    double drift_rate = 0.0; // Pa/s
    double imu_bias = 0.05;
    bool stationary = true;
    bool in_cabin = true;
    bool imu_alive = true;
    bool baro_alive = true;
    int max_state = 0;
    std::function<void(double)> on_step;

private:
    std::mt19937 random;
    std::normal_distribution<double> noise{0.0, 1.0};
    int count = 0;
};
} // namespace xju_elevator
