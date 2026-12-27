#pragma once

#include <cmath>
#include <limits>
#include <string>

#include "xju_elevator/baro_ride_detector.hpp"
#include "xju_elevator/imm_ride_detector.hpp"

namespace xju_elevator
{
/*
    升降判断的总入口：几个检测器一起跑，谁的传感器坏了就用另一个
    ---都正常：IMU 和气压计一起用。另外单独用 IMU 算一遍，气压计漂移时能发现
    ---IMU 坏了（包括坐到一半时坏）：气压计接着判断
    ---气压计坏了：只用 IMU
    ---都坏了：判断不了，由看门和楼层标签来判断
    ---小车在动时 IMU 不可靠，这期间电梯动了，由气压计补上
    ---没赶上起步的话，IMU 会把停下来时的减速当成反方向的起步，以为一直在动。气压计或者门能发现它错了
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

    RideEstimator(const ImmRideDetector::Params& imm_params, const BaroRideDetector::Params& baro_params):
        fused(imm_params),
        pure(imm_params),
        baro(baro_params)
    {
    }

    // 传感器是不是正常，由健康监视给出
    void set_health(bool imu_ok, bool baro_ok)
    {
        if (this->imu_ok && !imu_ok)
        {
            this->imu_ok = false;
            lose_imu();
        }
        if (this->baro_ok && !baro_ok)
        {
            this->baro_ok = false;
            lose_baro();
        }
        this->imu_ok = imu_ok;
        this->baro_ok = baro_ok;
    }

    // 门开着电梯不会动。玻璃门、镜面会被激光一直看成开着，所以见过它关上，才相信它开着
    void set_door(bool open, bool closed)
    {
        door_open = open;
        door_trusted = door_trusted || closed;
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
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double pressure = is_baro_usable() ? new_pressure : nan;
        new_pressure = nan;
        const bool armed = stationary && in_cabin;
        const RideEvent pure_event = pure.update(vertical_acc, dt, stationary, armed);
        const RideEvent fused_event = fused.update(vertical_acc, dt, stationary, armed, pressure);

        if (!riding && (fused_event == RideEvent::STARTED || pure_event == RideEvent::STARTED))
        {
            riding = true;
            by_baro = false;
            pure_stop_time = -1.0;
            baro_agreed = false;
            baro_doubt_time = door_doubt_time = time;
            if (is_baro_usable() && baro.is_riding() && baro.get_direction() != get_direction())
            {
                by_baro = true; // 没赶上起步，这是停下来时的减速
            }
        }
        else if (riding && !by_baro)
        {
            update_ride(time, fused_event, pure_event);
            check_others(time);
        }
    }

    void add_pressure(double time, double pressure, bool in_cabin)
    {
        if (!baro_ok)
        {
            return;
        }
        new_pressure = pressure;
        RideEvent event = baro.update(time, pressure);
        if (event == RideEvent::NONE && riding && by_baro && door_open)
        {
            event = baro.finish_now(time);
        }
        check_drift(time);
        if (riding && by_baro && handover_time >= 0.0)
        {
            if (baro.is_riding())
            {
                handover_time = -1.0;
            }
            else if (time - handover_time > 4.0)
            {
                riding = false; // 气压一直没有变，IMU 坏之前只是晃了一下
                handover_time = -1.0;
            }
        }
        if (event == RideEvent::STARTED && !riding)
        {
            // IMU 正常而且小车一直停着，IMU 又没有感觉到加速，那是开关门、漂移引起的气压变化，不理它
            const bool imu_blind = !imu_ok || !fused.is_calibrated() || time - motion_time < 8.0;
            if (in_cabin && imu_blind && !is_door_open() && !drifting)
            {
                riding = true;
                by_baro = true;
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
        return (imu_ok && fused.is_calibrated()) || is_baro_usable() ? State::STILL : State::UNKNOWN;
    }

    std::string get_source() const
    {
        const bool use_imu = imu_ok && fused.is_calibrated();
        return use_imu && is_baro_usable() ? "imu+barometer"
               : use_imu                   ? "imu"
               : is_baro_usable()          ? "barometer"
                                           : "none";
    }

    double get_velocity() const
    {
        return !riding             ? 0.0
               : by_baro           ? baro.get_velocity()
               : fused.is_riding() ? fused.get_velocity()
                                   : pure.get_velocity();
    }

    int get_direction() const
    {
        return !riding             ? 0
               : by_baro           ? baro.get_direction()
               : fused.is_riding() ? fused.get_direction()
                                   : pure.get_direction();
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
        return fused;
    }

private:
    bool is_baro_usable() const
    {
        return baro_ok && !drifting;
    }

    bool is_door_open() const
    {
        return door_open && door_trusted;
    }

    void update_ride(double time, RideEvent fused_event, RideEvent pure_event)
    {
        if (fused_event == RideEvent::FINISHED ||
            (fused_event == RideEvent::REJECTED && fused.get_result().note == "baro_disagree"))
        {
            finish(fused.get_result());
            return;
        }
        if (fused_event == RideEvent::REJECTED && !pure.is_riding() && pure_event != RideEvent::FINISHED)
        {
            give_up(fused.get_result());
            return;
        }
        if (pure_event == RideEvent::REJECTED && !fused.is_riding())
        {
            give_up(pure.get_result()); // 只有单独用 IMU 的说在动，现在它也放弃了
            return;
        }
        // 单独用 IMU 算已经停稳了，再等 1.5 s。合在一起算的还说在动，就是气压计在漂
        if (pure_event == RideEvent::FINISHED)
        {
            pure_stop_time = time;
        }
        if (pure_stop_time > 0.0 && time - pure_stop_time > 1.5)
        {
            if (fused.is_riding())
            {
                fused.finish_now(1.5);
                RideResult conflict = fused.get_result();
                conflict.note = "baro_disagree";
                finish(conflict);
            }
            else
            {
                finish(pure.get_result());
            }
        }
    }

    // 几个用 IMU 的都没有给出可信的结果
    void give_up(const RideResult& value)
    {
        if (is_baro_usable() && baro.is_riding())
        {
            by_baro = true; // 气压计还在跟着，交给它
        }
        else if (value.note == "too_slow" || value.note == "too_short")
        {
            riding = false; // 只是晃了一下
        }
        else
        {
            finish(value);
        }
    }

    // IMU 说在动，看看气压计和门同不同意
    void check_others(double time)
    {
        if (!riding || by_baro)
        {
            return;
        }
        if (!is_baro_usable() || !baro.is_ready())
        {
            baro_doubt_time = time;
            if (!is_door_open())
            {
                door_doubt_time = time;
            }
            else if (time - door_doubt_time > 1.5)
            {
                RideResult wrong; // 门都开了，电梯不会还在动。不知道是从哪里开始错的，高度不能用
                wrong.note = "door_open";
                finish(wrong);
            }
            return;
        }
        door_doubt_time = time;
        if (baro.is_riding() && !fused.is_riding() && pure_stop_time < 0.0)
        {
            by_baro = true; // 合在一起算的没有同意，听气压计的
        }
        else if (baro.is_riding() || std::fabs(baro.get_velocity()) > 0.15)
        {
            baro_agreed = baro_agreed || baro.is_riding();
            baro_doubt_time = time;
        }
        else if (baro_agreed && fused.is_riding())
        {
            // 气压变过，现在不变了：停下来的时候 IMU 没有发现
            if (time - baro_doubt_time > 1.5)
            {
                fused.finish_now(3.0);
                finish(fused.get_result());
            }
        }
        else if (time - baro_doubt_time > 4.0)
        {
            riding = false; // 气压一直没有变，只是晃了一下
            fused.cancel();
            pure.cancel();
        }
    }

    // 电梯没有动，气压却一直往一个方向变，是气压计在漂。天气引起的变化要慢几十倍
    void check_drift(double time)
    {
        const double dt = std::min(time - baro_time, 1.0);
        baro_time = time;
        mean_speed += dt / 3.0 * (baro.get_velocity() - mean_speed);
        const bool still = imu_ok && pure.is_calibrated() && !riding && time - motion_time > 1.0 &&
                           pure.get_probabilities()[ImmRideDetector::STILL] > 0.8;
        if (!still || std::fabs(mean_speed) < 0.12)
        {
            drift_since = time;
        }
        else if (time - drift_since > 5.0)
        {
            drifting = true;
        }
        if (std::fabs(mean_speed) > 0.1)
        {
            steady_since = time;
        }
        else if (time - steady_since > 10.0)
        {
            drifting = false;
        }
    }

    void finish(const RideResult& value)
    {
        result = value;
        riding = false;
        by_baro = false;
        handover_time = -1.0;
        pure_stop_time = -1.0;
        ++ride_count;
        // 几个检测器都从现在的高度重新开始，避免同一趟算两次
        baro.reset();
        fused.cancel();
        pure.cancel();
    }

    void lose_imu()
    {
        fused.cancel();
        pure.cancel();
        if (!riding || by_baro)
        {
            return;
        }
        if (is_baro_usable())
        {
            // 交给气压计。刚起步 IMU 就坏了的话，气压计还没有反应过来，要等它几秒
            by_baro = true;
            handover_time = baro.is_riding() ? -1.0 : baro_time;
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

    ImmRideDetector fused; // IMU 加气压计
    ImmRideDetector pure;  // 只用 IMU
    BaroRideDetector baro; // 只用气压计
    bool imu_ok = false;
    bool baro_ok = false;
    bool door_open = false;
    bool door_trusted = false; // 见过门关上，不是玻璃门
    bool drifting = false;     // 气压计在漂，暂时不用
    double mean_speed = 0.0;   // 气压算出来的升降速度，平滑过的
    double baro_time = 0.0;
    double drift_since = 0.0;
    double steady_since = 0.0;
    bool riding = false;
    bool by_baro = false;        // 这一趟由气压计判断什么时候停
    double handover_time = -1.0; // IMU 坏了，什么时候交给气压计的。气压计反应过来以后是 -1
    double pure_stop_time = -1.0;
    bool baro_agreed = false;     // 这一趟气压计也说过在动
    double baro_doubt_time = 0.0; // 气压计、门从什么时候开始不同意
    double door_doubt_time = 0.0;
    double imu_time = std::numeric_limits<double>::quiet_NaN();
    double motion_time = -1e9;
    double new_pressure = std::numeric_limits<double>::quiet_NaN();
    unsigned int ride_count = 0;
    RideResult result;
};
} // namespace xju_elevator
