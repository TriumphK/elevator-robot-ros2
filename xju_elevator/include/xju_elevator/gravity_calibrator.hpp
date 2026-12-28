#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

#include "xju_elevator/air_pressure.hpp"

namespace xju_elevator
{
/*
    0.2 s 的低通，用来量噪声里的低频成分
    ---加速度要积分成速度，只有低频的噪声会累积。IMU 的片内低通很窄，或者帧率很高时，相邻的读数是相关的，
       标准差一样大，积分出来的速度误差能大好几倍；固定频率的振动反过来，几乎不累积
*/
class LowPass
{
public:
    double update(double x, double dt)
    {
        const double k = std::min(dt / 0.2, 1.0);
        y = started ? y + k * (x - y) : x;
        started = true;
        gain = (2.0 - k) / k;
        return y;
    }

    // 白噪声的方差是低通以后的几倍
    double get_gain() const
    {
        return gain;
    }

private:
    double y = 0.0;
    double gain = 1.0;
    bool started = false;
};

/*
    车停着的时候标定重力和噪声。窗口分成 4 段，发现下面任何一种情况就作废重来：
    ---平均值不像重力：单位错了、重力被去掉了、z 轴朝下，或者整个窗口都在加速的电梯里
    ---各段平均值不一致：电梯正好在这段时间里起步或者停下
    ---首尾气压差太大：电梯在匀速运行，加速度看不出来，只有气压知道
    ---和以前确定正确的重力差得多：整个窗口都在平稳加速的电梯里，各段才会彼此一致
*/
class GravityCalibrator
{
public:
    struct Params
    {
        double time = 2.0;        // 要连续静止多久 s
        double min_gravity = 9.3; // 合理的范围，包含加速度计的零偏 m/s^2
        double max_gravity = 10.3;
        double max_change = 0.15;  // 各段平均值最多差多少，噪声大时自动放宽 m/s^2
        double max_climb = 0.5;    // 首尾气压折算成高度最多差多少 m
        double max_jump = 0.2;     // 和以前确定正确的重力最多差多少 m/s^2
        double max_dt = 0.2;       // IMU 中断超过它就重来，起步的那一下可能正好在中断里 s
        double pa_per_meter = 0.0; // 见 air_pressure.hpp
    };

    enum class Status
    {
        RUNNING,
        DONE,
        REJECTED // 刚攒满一个窗口，但是不合格
    };

    GravityCalibrator() = default;

    explicit GravityCalibrator(const Params& params): params(params)
    {
    }

    // 丢掉已经累计的数据，重新开始
    void restart()
    {
        parts = {};
        time = 0.0;
        low_pass = LowPass();
        low = diff = Part();
    }

    // 重力确实是 value：不是在轿厢里标定出来的
    void trust(double value)
    {
        trusted = value;
        has_trusted = true;
        odd_count = 0;
    }

    // 像不像重力，和以前确定正确的值差得多不多
    bool is_plausible(double value) const
    {
        return value >= params.min_gravity && value <= params.max_gravity &&
               !(has_trusted && std::fabs(value - trusted) > params.max_jump);
    }

    // 每帧 IMU 调用一次，pressure 没有新读数时给 NaN
    Status update(double acc, double dt, bool stationary, double pressure)
    {
        if (!stationary || dt > params.max_dt)
        {
            restart();
            return Status::RUNNING;
        }
        const auto index = static_cast<size_t>(time / params.time * static_cast<double>(PARTS));
        Part& part = parts[std::min(index, PARTS - 1)];
        if (time > 0.0)
        {
            diff.square += 0.5 * (acc - last_acc) * (acc - last_acc) * dt;
            diff.time += dt;
        }
        last_acc = acc;
        const double smooth = low_pass.update(acc, dt);
        if (time > 0.2 * params.time) // 低通要先稳定下来
        {
            low.sum += smooth * dt;
            low.square += smooth * smooth * dt;
            low.time += dt;
        }
        part.sum += acc * dt;
        part.square += acc * acc * dt;
        part.time += dt;
        ++part.count;
        if (std::isfinite(pressure))
        {
            part.pressure += pressure;
            ++part.readings;
        }
        time += dt;
        return time < params.time ? Status::RUNNING : check();
    }

    double get_gravity() const
    {
        return gravity;
    }

    // 静止时加速度的标准差 m/s^2
    double get_noise() const
    {
        return noise;
    }

    // 噪声前后相关的程度，白噪声都是 1
    // color：低频成分是同样大小的白噪声的几倍。spread：噪声的方差是相邻两帧之差的方差的一半的几倍
    double get_color() const
    {
        return color;
    }

    double get_spread() const
    {
        return spread;
    }

private:
    static constexpr size_t PARTS = 4;

    struct Part
    {
        double sum = 0.0;
        double square = 0.0;
        double time = 0.0;
        double pressure = 0.0;
        int count = 0;
        int readings = 0;

        double get_variance() const
        {
            return time > 0.0 ? square / time - sum / time * sum / time : 1e9;
        }
    };

    // 攒满一个窗口，看合不合格
    Status check()
    {
        double sum = 0.0;
        double square = 0.0;
        double lowest = 1e9;
        double highest = -1e9;
        double calm = 1e9;
        int fewest = parts[0].count;
        for (const Part& part : parts)
        {
            const double mean = part.time > 0.0 ? part.sum / part.time : 1e9; // 帧率太低，有一段是空的，作废
            sum += part.sum;
            square += part.square;
            calm = std::min(calm, part.get_variance());
            lowest = std::min(lowest, mean);
            highest = std::max(highest, mean);
            fewest = std::min(fewest, part.count);
        }
        const double mean = sum / time;
        const double variance = std::max(square / time - mean * mean, 0.0);
        const double limit = std::max(params.max_change, 8.0 * std::sqrt(variance) / std::sqrt(std::max(fewest, 1)));
        const Part& first = parts.front();
        const Part& last = parts.back();
        double climb = 0.0;
        if (first.readings > 0 && last.readings > 0)
        {
            const double start = first.pressure / first.readings;
            climb = (start - last.pressure / last.readings) / get_pa_per_meter(params.pa_per_meter, start);
        }
        // 白噪声的方差等于相邻两帧之差的方差的一半，前后相关时大得多
        const double wide = variance / std::max(diff.get_variance(), 1e-12);
        // 窗口只有 2 s，去掉平均值以后，低频成分会少算三分之一左右，补回来
        const double slow = 1.5 * low.get_variance() * low_pass.get_gain() / std::max(variance, 1e-12);
        restart();

        if (mean < params.min_gravity || mean > params.max_gravity || highest - lowest > limit ||
            std::fabs(climb) > params.max_climb)
        {
            odd_count = 0;
            return Status::REJECTED;
        }
        if (!is_plausible(mean) && ++odd_count < 3)
        {
            return Status::REJECTED; // 连续 3 个窗口都是这个值就认了：电梯不会平稳加速 6 s，是以前的值不对
        }
        odd_count = 0;
        gravity = mean;
        // 各段的噪声差得多：标定时有人上下、轿厢在晃，或者有人碰了机器人，不能算成 IMU 的噪声，取最安静的那一段
        // 差得不多、又前后相关，是 IMU 自己的特性，用整个窗口的，一段太短会偏小
        const bool correlated = wide > 1.3 && variance < 3.0 * calm;
        noise = std::sqrt(correlated ? variance : std::max(calm, 0.0));
        spread = correlated ? std::min(wide, 10.0) : 1.0;
        color = correlated ? std::clamp(slow, 1.0, 20.0) : 1.0;
        return Status::DONE;
    }

    Params params;
    std::array<Part, PARTS> parts{};
    double time = 0.0;
    LowPass low_pass;
    Part low;  // 低通以后的加速度
    Part diff; // 相邻两帧之差
    double last_acc = 0.0;
    double gravity = 9.80665;
    double noise = 0.0;
    double color = 1.0;
    double spread = 1.0;
    bool has_trusted = false;
    double trusted = 9.80665; // 以前确定正确的重力
    int odd_count = 0;        // 连续几个窗口都和它差得多
};
} // namespace xju_elevator
