#pragma once

#include <cmath>
#include <limits>
#include <string>

#include "xju_elevator/baro_ride_detector.hpp"
#include "xju_elevator/imm_ride_detector.hpp"

namespace xju_elevator
{
/*
    升降判断的总入口：两个检测器一起跑，谁的传感器坏了就用另一个
    ---都正常：以 IMU 为主（反应快），气压计参与高度计算，还能发现两者对不上
    ---IMU 坏了（包括坐到一半时坏）：气压计接着判断
    ---气压计坏了：只用 IMU
    ---都坏了：判断不了，由看门的开关和楼层标签来判断
    ---小车在动时 IMU 不可靠，这期间电梯动了，由气压计补上
*/
class RideEstimator
{
public:
    enum class State
    {
        UNKNOWN,
        STILL,
        RIDING
    };

    RideEstimator() = default;

    RideEstimator(const ImmRideDetector::Params& imm_params, const BaroRideDetector::Params& baro_params)
    : imm(imm_params), baro(baro_params)
    {
    }

    // 传感器是不是正常，由健康监视给出
    void set_health(bool imu_ok, bool baro_ok)
    {
        if (this->imu_ok && !imu_ok)
        {
            lose_imu();
        }
        if (this->baro_ok && !baro_ok)
        {
            lose_baro();
        }
        this->imu_ok = imu_ok;
        this->baro_ok = baro_ok;
    }

    void add_imu(double time, double vertical_acc, bool stationary, bool in_cabin)
    {
        if (!stationary)
        {
            motion_time = time;
        }
        const double dt = time - imu_time;
        imu_time = time;
        if (!imu_ok || !std::isfinite(dt) || dt <= 0.0)
        {
            return;
        }
        const double pressure = baro_ok ? new_pressure : std::numeric_limits<double>::quiet_NaN();
        new_pressure = std::numeric_limits<double>::quiet_NaN();
        const RideEvent event = imm.update(vertical_acc, dt, stationary, stationary && in_cabin, pressure);
        if (event == RideEvent::STARTED && !riding)
        {
            start();
        }
        else if (event == RideEvent::FINISHED && riding)
        {
            finish(imm.get_result());
        }
        else if (event == RideEvent::REJECTED && riding && !by_baro)
        {
            const RideResult& result = imm.get_result();
            if (baro_ok && baro.is_riding() && result.note != "baro_disagree")
            {
                by_baro = true;    // 气压计还在跟着，交给它
            }
            else if (result.note == "too_slow" || result.note == "too_short")
            {
                riding = false;    // 只是晃了一下
            }
            else
            {
                finish(result);
            }
        }
    }

    void add_pressure(double time, double pressure, bool in_cabin)
    {
        if (!baro_ok)
        {
            return;
        }
        new_pressure = pressure;
        const RideEvent event = baro.update(time, pressure);
        if (event == RideEvent::STARTED && !riding)
        {
            // IMU 正常而且小车一直停着，IMU 又没有感觉到加速，多半是开关门引起的气压变化
            const bool imu_blind = !imu_ok || !imm.is_calibrated() || time - motion_time < 8.0;
            if (in_cabin && imu_blind)
            {
                start();
                by_baro = true;
            }
            else
            {
                baro.reset();
            }
        }
        else if (event == RideEvent::FINISHED && riding && by_baro)
        {
            finish(baro.get_result());
        }
        else if (event == RideEvent::REJECTED && riding && by_baro)
        {
            if (baro.get_result().note == "too_short")
            {
                riding = false;
            }
            else
            {
                finish(baro.get_result());
            }
        }
    }

    State get_state() const
    {
        if (riding)
        {
            return State::RIDING;
        }
        return (imu_ok && imm.is_calibrated()) || baro_ok ? State::STILL : State::UNKNOWN;
    }

    std::string get_source() const
    {
        const bool use_imu = imu_ok && imm.is_calibrated();
        return use_imu && baro_ok ? "imu+barometer" : use_imu ? "imu" : baro_ok ? "barometer" : "none";
    }

    double get_velocity() const
    {
        return !riding ? 0.0 : by_baro ? baro.get_velocity() : imm.get_velocity();
    }

    int get_direction() const
    {
        return !riding ? 0 : by_baro ? baro.get_direction() : imm.get_direction();
    }

    // 每停稳一次加 1，不管结果可不可信
    unsigned int get_ride_count() const
    {
        return ride_count;
    }

    const RideResult& get_result() const
    {
        return result;
    }

    const ImmRideDetector& get_imm() const
    {
        return imm;
    }

private:
    void start()
    {
        riding = true;
        by_baro = false;
    }

    void finish(const RideResult& value)
    {
        result = value;
        riding = false;
        by_baro = false;
        ++ride_count;
        // 两个检测器都从现在的高度重新开始，避免同一趟算两次
        baro.reset();
        imm.cancel();
    }

    void lose_imu()
    {
        imm.cancel();
        if (!riding || by_baro)
        {
            return;
        }
        if (baro_ok && baro.is_riding())
        {
            by_baro = true;
            return;
        }
        if (baro_ok)
        {
            // 刚起步 IMU 就坏了，气压计还没有反应过来，等它判断
            riding = false;
            motion_time = imu_time;
            return;
        }
        RideResult lost;
        lost.note = "imu_lost";
        finish(lost);
    }

    void lose_baro()
    {
        if (riding && by_baro)
        {
            RideResult lost;
            lost.note = "baro_lost";
            finish(lost);
        }
        baro.reset();
        new_pressure = std::numeric_limits<double>::quiet_NaN();
    }

    ImmRideDetector imm;
    BaroRideDetector baro;
    bool imu_ok = false;
    bool baro_ok = false;
    bool riding = false;
    bool by_baro = false;    // 这一趟由气压计判断什么时候停
    double imu_time = std::numeric_limits<double>::quiet_NaN();
    double motion_time = -1e9;
    double new_pressure = std::numeric_limits<double>::quiet_NaN();
    unsigned int ride_count = 0;
    RideResult result;
};
} // namespace xju_elevator
