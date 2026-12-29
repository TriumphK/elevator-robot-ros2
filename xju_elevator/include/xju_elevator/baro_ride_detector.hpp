#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>
#include <vector>

#include "xju_elevator/air_pressure.hpp"
#include "xju_elevator/imm_ride_detector.hpp"

namespace xju_elevator
{
/*
    只用气压计判断电梯的升降，IMU 坏了时用
    ---取最近 window 秒的高度做直线拟合，斜率就是升降速度
    ---比 IMU 慢 2 到 3 s，但是不怕小车自己在动
    ---气压换算成高度的系数按当地测到的气压算，见 air_pressure.hpp
*/
class BaroRideDetector
{
public:
    struct Params
    {
        double pa_per_meter = 0.0;     // 每升高 1 m 气压下降多少 Pa，0 表示按测到的气压算
        double noise = 3.0;            // 单次气压的标准差 Pa
        double window = 2.0;           // 拟合用多长的数据 s
        double start_speed = 0.35;     // 速度超过它，而且
        double start_height = 1.0;     // 离开原来的高度超过它，是起步 m
        double slow_start_speed = 0.2; // 慢速梯的速度达不到 start_speed，离开得更远才算
        double slow_start_height = 1.5;
        double stop_speed = 0.15; // 速度低于它持续 stop_time，是停稳
        double stop_time = 1.0;
        double min_height = 1.5; // 高度变化比它小，是误触发 m
        double max_ride_time = 180.0;
        double timeout = 1.0;      // 气压断流超过它就重新开始 s
        double scale_error = 0.06; // 气压换算高度的比例误差，气温差 3 度就差 1%
        double door_error = 0.4;   // 开关门、通风引起的气压变化，折算成高度 m
    };

    BaroRideDetector() = default;

    explicit BaroRideDetector(const Params& params): params(params)
    {
    }

    bool is_riding() const
    {
        return riding;
    }

    double get_velocity() const
    {
        return speed;
    }

    // 最近的数据够不够算速度
    bool is_ready() const
    {
        return ready;
    }

    int get_direction() const
    {
        return direction;
    }

    const RideResult& get_result() const
    {
        return result;
    }

    // 电梯刚开动，记下开动前的气压，get_change 从这里算起。取 0.5 s 以前的，没有的话就用现在的
    void mark(double time)
    {
        if (riding)
        {
            marked_pressure = start_pressure; // 自己先发现的，起点已经记下了
            return;
        }
        size_t count = 0;
        marked_pressure = std::numeric_limits<double>::quiet_NaN();
        get_median(time - 3.0, time - 0.5, marked_pressure, count) ||
            get_median(time - 0.5, time, marked_pressure, count);
    }

    // 从 mark 到现在升降了多少 m，不知道时是 NaN
    double get_change(double time) const
    {
        size_t count = 0;
        double pressure = std::numeric_limits<double>::quiet_NaN();
        get_median(time - 1.0, time, pressure, count);
        return (marked_pressure - pressure) / pa_per_meter;
    }

    // 用气压差算出来的高度，标准差是多少
    double get_std(double height) const
    {
        return std::hypot(params.door_error, params.scale_error * height);
    }

    // 把现在的高度当作新的起点
    void reset()
    {
        samples.clear();
        riding = ready = false;
        speed = 0.0;
    }

    // 气压整个跳到了另一个数，以前的都不能用
    void forget()
    {
        reset();
        marked_pressure = std::numeric_limits<double>::quiet_NaN();
    }

    RideEvent update(double time, double pressure)
    {
        if (!samples.empty() && time - samples.back().time > params.timeout)
        {
            const bool was_riding = riding;
            reset();
            if (was_riding)
            {
                result = RideResult();
                result.direction = direction;
                result.note = "baro_gap";
                samples.push_back({time, pressure});
                return RideEvent::REJECTED;
            }
        }
        samples.push_back({time, pressure});
        pa_per_meter = riding ? pa_per_meter : get_pa_per_meter(params.pa_per_meter, pressure);
        while (samples.front().time < time - 10.0)
        {
            samples.pop_front();
        }
        if (time - samples.front().time < params.window)
        {
            return RideEvent::NONE;
        }
        fit_speed(time);
        return riding ? update_ride(time) : try_start(time);
    }

    // 看到门开了，不用再等气压稳定：开门时气压会变，可能要等好几秒。速度还没有降下来就不算
    RideEvent finish_now(double time)
    {
        return riding && std::fabs(speed) < 0.5 * peak_speed ? finish(time, false) : RideEvent::NONE;
    }

private:
    struct Sample
    {
        double time;
        double pressure;
    };

    // 最近 window 秒的升降速度
    void fit_speed(double time)
    {
        double n = 0.0;
        double sum_t = 0.0;
        double sum_p = 0.0;
        for (auto it = samples.rbegin(); it != samples.rend() && it->time >= time - params.window; ++it)
        {
            n += 1.0;
            sum_t += it->time;
            sum_p += it->pressure;
        }
        double sum_tt = 0.0;
        double sum_tp = 0.0;
        for (auto it = samples.rbegin(); it != samples.rend() && it->time >= time - params.window; ++it)
        {
            sum_tt += (it->time - sum_t / n) * (it->time - sum_t / n);
            sum_tp += (it->time - sum_t / n) * (it->pressure - sum_p / n);
        }
        ready = n > 4.0 && sum_tt > 0.0;
        speed = ready ? -sum_tp / sum_tt / pa_per_meter : 0.0;
    }

    // [from, to] 时间内的气压中位数
    bool get_median(double from, double to, double& pressure, size_t& count) const
    {
        std::vector<double> values;
        for (const auto& sample : samples)
        {
            if (sample.time >= from && sample.time <= to)
            {
                values.push_back(sample.pressure);
            }
        }
        count = values.size();
        if (values.empty())
        {
            return false;
        }
        std::nth_element(values.begin(), values.begin() + count / 2, values.end());
        pressure = values[count / 2];
        return true;
    }

    RideEvent try_start(double time)
    {
        // 3 s 以前的气压作为起点，这时候电梯还没有动
        double reference = 0.0;
        double current = 0.0;
        size_t count = 0;
        if (!get_median(time - 8.0, time - 3.0, reference, count) || count < 10 ||
            !get_median(time - 0.6, time, current, count))
        {
            return RideEvent::NONE;
        }
        const double height = (reference - current) / pa_per_meter;
        const auto left = [this, height](double min_speed, double min_height)
        { return std::fabs(speed) > min_speed && std::fabs(height) > min_height && speed * height > 0.0; };
        if (!left(params.start_speed, params.start_height) && !left(params.slow_start_speed, params.slow_start_height))
        {
            return RideEvent::NONE;
        }
        riding = true;
        direction = speed > 0.0 ? 1 : -1;
        start_time = time;
        start_pressure = reference;
        peak_speed = std::fabs(speed);
        quiet_since = -1.0;
        return RideEvent::STARTED;
    }

    RideEvent update_ride(double time)
    {
        peak_speed = std::max(peak_speed, std::fabs(speed));
        if (std::fabs(speed) >= params.stop_speed)
        {
            quiet_since = -1.0;
        }
        else if (quiet_since < 0.0)
        {
            quiet_since = time;
        }
        const bool timeout = time - start_time > params.max_ride_time;
        if (!timeout && (quiet_since < 0.0 || time - quiet_since < params.stop_time))
        {
            return RideEvent::NONE;
        }
        return finish(time, timeout);
    }

    RideEvent finish(double time, bool timeout)
    {
        double pressure = 0.0;
        size_t count = 0;
        get_median(time - 1.5, time, pressure, count);
        result = RideResult();
        result.height = result.height_baro = (start_pressure - pressure) / pa_per_meter;
        result.direction = result.height >= 0.0 ? 1 : -1;
        result.duration = time - start_time;
        result.peak_speed = peak_speed;
        const double noise = 1.25 * params.noise / pa_per_meter / std::sqrt(std::max<double>(count, 1.0));
        result.height_std = std::hypot(noise, get_std(result.height));
        riding = false;
        if (timeout)
        {
            result.note = "timeout";
        }
        else if (std::fabs(result.height) < params.min_height)
        {
            result.note = "too_short";
        }
        return result.note.empty() ? RideEvent::FINISHED : RideEvent::REJECTED;
    }

    Params params;
    std::deque<Sample> samples;
    RideResult result;
    bool riding = false;
    bool ready = false;
    int direction = 0;
    double speed = 0.0;
    double peak_speed = 0.0;
    double start_time = 0.0;
    double start_pressure = 0.0;
    double marked_pressure = std::numeric_limits<double>::quiet_NaN();
    double pa_per_meter = 12.0; // 现在用的系数，途中不变
    double quiet_since = -1.0;
};
} // namespace xju_elevator
