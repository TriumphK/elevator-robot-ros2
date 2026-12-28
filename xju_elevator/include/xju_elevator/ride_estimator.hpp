#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

#include "xju_elevator/baro_ride_detector.hpp"
#include "xju_elevator/imm_ride_detector.hpp"
#include "xju_elevator/sensor_monitor.hpp"

namespace xju_elevator
{
/*
    升降判断的总入口：几个检测器一起跑，谁的传感器坏了就用另一个
    ---都正常：IMU 和气压计一起用。另外单独用 IMU 算一遍，气压计漂移时能发现
    ---IMU 断一小会儿：等它几秒，恢复以后检测器自己推算过去。这期间电梯停了，由气压计来说
    ---IMU 坏了，包括坐到一半时坏：气压计接着判断
    ---气压计坏了：只用 IMU
    ---都坏了：判断不了，由看门和楼层标签来判断
    ---IMU 没有感觉到起步，或者那时候正好断了：由气压计补上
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
        baro(baro_params),
        max_silence(imm_params.max_ride_dt)
    {
    }

    // 传感器是不是正常，由健康监视给出，隔一会儿就要调用一次
    void set_health(double time, SensorState imu_state, SensorState baro_state)
    {
        if (imu_state == SensorState::OK)
        {
            imu_lost = false;
        }
        else if (!imu_lost)
        {
            // 断流时先等一等。卡死、读数不对，说明数据已经不能用了，不用等
            imu_silent = imu_state == SensorState::LOST && time - imu_time > 0.3;
            if (imu_state != SensorState::LOST || time - imu_time > max_silence)
            {
                lose_imu(time);
            }
        }
        const bool ok = baro_state == SensorState::OK;
        if (baro_ok && !ok)
        {
            lose_baro();
        }
        baro_ok = ok;
    }

    // 门开着电梯不会动。玻璃门、镜面会被激光一直看成开着，所以见过它关上，才相信它开着
    void set_door(double time, bool open, bool closed)
    {
        door_time = open != door_open ? time : door_time;
        door_open = open;
        door_trusted = door_trusted || closed;
    }

    // time 是收到的时间，dt 是和上一帧隔了多久，按数据自己的时间戳算
    void add_imu(double time, double dt, double vertical_acc, bool stationary, bool in_cabin)
    {
        if (!stationary)
        {
            motion_time = time;
        }
        if (imu_lost)
        {
            imu_skipped = true;
            return;
        }
        if (imu_skipped && imu_time > 0.0)
        {
            dt = time - imu_time; // 坏了的那一阵，检测器没有看到
        }
        imu_skipped = imu_silent = false;
        imu_time = time;
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const double pressure = is_baro_usable() ? new_pressure : nan;
        new_pressure = nan;
        const bool armed = in_cabin && (stationary || !is_door_open()); // 门开着，车在进出，颠簸不用管
        const RideEvent pure_event = pure.update(vertical_acc, dt, stationary, armed);
        const RideEvent fused_event = fused.update(vertical_acc, dt, stationary, armed, pressure);

        if (riding)
        {
            fused_track.follow(time, fused_event, fused.get_result());
            pure_track.follow(time, pure_event, pure.get_result());
            if (!by_baro)
            {
                update_ride(time);
                check_others(time);
                check_door(time);
            }
            else if (pure_track.done && !pure_track.broken)
            {
                finish(pure_track.result); // 从起步到停稳，IMU 完整地跟了一趟：气压计刚才看到的只是风
                fused.follow(pure);
            }
        }
        else if (fused_event == RideEvent::STARTED || pure_event == RideEvent::STARTED)
        {
            begin_ride(time);
            // 气压计早就说在走了，方向正好相反：没赶上起步，这是停下来时的减速。风吹一下，气压变不了这么多
            by_baro = is_baro_usable() && baro.is_riding() && baro.get_direction() != get_direction() &&
                      std::fabs(baro.get_velocity()) > 0.6 && std::fabs(baro.get_change(time)) > 1.2;
        }
        else if (fused_event == RideEvent::MISSED || pure_event == RideEvent::MISSED)
        {
            miss(time, (fused_event == RideEvent::MISSED ? fused : pure).get_result().note);
        }
    }

    void add_pressure(double time, double pressure, bool in_cabin)
    {
        // 总线受干扰时会冒出一个坏读数。跳了 300 Pa 以上，下一个还差不多才信
        const bool jump = std::fabs(pressure - raw_pressure) > MAX_JUMP;
        raw_pressure = pressure;
        if (!baro_ok || jump)
        {
            return;
        }
        if (std::fabs(pressure - good_pressure) > MAX_JUMP)
        {
            // 25 m 一下子就过去了，不会是电梯。有的气压计上电以后头几个读数是默认值，也是这样
            if (riding && by_baro)
            {
                finish_unknown("baro_lost");
            }
            baro.forget();
            mean_speed = 0.0;
        }
        new_pressure = good_pressure = pressure;
        RideEvent event = baro.update(time, pressure);
        if (event == RideEvent::NONE && riding && by_baro && door_open)
        {
            event = baro.finish_now(time);
        }
        check_drift(time);
        if (by_baro)
        {
            check_door(time);
        }
        if (riding && by_baro && handover_time >= 0.0)
        {
            if (baro.is_riding())
            {
                handover_time = -1.0;
            }
            else if (time - handover_time > (is_door_open() ? 1.0 : 4.0))
            {
                finish_change(time, "too_slow"); // 气压不再变了
            }
        }
        baro_done = baro_done && event != RideEvent::STARTED;
        if (event == RideEvent::FINISHED || event == RideEvent::REJECTED)
        {
            finish_baro(time, in_cabin);
        }
        else if (!riding && baro.is_riding() && in_cabin && !is_door_open() && !drifting)
        {
            // IMU 正常而且小车一直停着，IMU 又没有感觉到加速，那是开关门、漂移引起的气压变化，不理它
            const bool imu_gone = !is_imu_usable() || !fused.is_calibrated();
            if (imu_gone || (event == RideEvent::STARTED && (time - motion_time < 8.0 || time < blind_until)))
            {
                begin_ride(time);
                by_baro = true;
            }
        }
    }

    State get_state() const
    {
        if (riding)
        {
            return State::RIDING;
        }
        return (is_imu_usable() && fused.is_calibrated()) || is_baro_usable() ? State::STILL : State::UNKNOWN;
    }

    std::string get_source() const
    {
        const bool use_imu = is_imu_usable() && fused.is_calibrated();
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

    // note 不是空的，高度就不可信：能用的那几个高度还留着，不能用的是 NaN
    const RideResult& get_result() const
    {
        return result;
    }

    const ImmRideDetector& get_imm() const
    {
        return fused;
    }

private:
    static constexpr double MAX_JUMP = 300.0; // 气压相邻两个读数最多差多少 Pa

    bool is_imu_usable() const
    {
        return !imu_lost && !imu_silent;
    }

    bool is_baro_usable() const
    {
        return baro_ok && !drifting;
    }

    bool is_door_open() const
    {
        return door_open && door_trusted;
    }

    // 一个用 IMU 的检测器，在这一趟里怎么样了
    struct Track
    {
        bool broken = false;     // 没有从头跟到尾，给出的高度只是一截
        bool done = false;       // 停稳了，结果在 result 里
        double start_time = 0.0; // 最近一次感觉到起步的时间
        double done_time = 0.0;
        std::string note; // 为什么放弃
        RideResult result;

        void follow(double time, RideEvent event, const RideResult& value)
        {
            // 停稳以后才发现和气压计对不上的话，两个高度都有
            const bool conflict = value.note == "baro_disagree" && std::isfinite(value.height_baro);
            if (event == RideEvent::FINISHED || (event == RideEvent::REJECTED && conflict))
            {
                done = true;
                done_time = time;
                result = value;
            }
            else if (event == RideEvent::REJECTED)
            {
                note = value.note;
                broken = broken || note != "too_short";
            }
            else if (event != RideEvent::NONE)
            {
                broken = broken || done; // 刚说停稳，又动了
                done = false;
                start_time = time;
            }
        }
    };

    // ---------- 乘梯中，由 IMU 判断 ----------
    void begin_ride(double time)
    {
        riding = true;
        by_baro = baro_done = baro_agreed = false;
        fused_track = Track();
        fused_track.start_time = time;
        pure_track = fused_track;
        start_time = baro_doubt_time = height_doubt_time = time;
        baro.mark(time);
    }

    void update_ride(double time)
    {
        if (fused_track.done && !pure_track.broken && pure.is_unbraked())
        {
            // 根本没有减速过，不可能停了，是气压计在漂。接着用 IMU 算
            fused_track.done = false;
            fused_track.broken = true;
            fused_track.note = "baro_disagree";
            distrust_baro(time);
        }
        else if (fused_track.done)
        {
            finish_track(time, fused_track);
            pure.follow(fused);
        }
        else if (pure_track.done && (!fused.is_riding() || time - pure_track.done_time > (is_door_open() ? 0.5 : 3.0)))
        {
            // 单独用 IMU 算，已经停稳了，加上气压计却不同意
            // 双速梯停层前会爬行，这时也会不同意，所以要多等几秒。看到门开了就不用等
            settle_conflict(time);
            fused.follow(pure);
        }
        else if (!fused.is_riding() && !pure.is_riding())
        {
            give_up(time);
        }
    }

    void finish_track(double time, const Track& track)
    {
        if (track.broken)
        {
            finish_change(time, track.note);
        }
        else
        {
            finish(track.result);
        }
    }

    void settle_conflict(double time)
    {
        RideResult value = pure_track.result;
        if (pure_track.broken || !is_baro_usable())
        {
            finish_track(time, pure_track);
            return;
        }
        if (std::fabs(baro.get_velocity()) > 0.2)
        {
            distrust_baro(time); // 停稳了气压还在变
        }
        else
        {
            value.height_baro = baro.get_change(time);
            value.note = std::fabs(value.height_imu - value.height_baro) > 1.0 ? "baro_disagree" : "";
        }
        finish(value);
    }

    // 两个用 IMU 的都说不清，就看气压计
    void give_up(double time)
    {
        const std::string note = fused_track.broken ? fused_track.note : pure_track.note;
        const double change = get_change(time);
        const bool unmoved = !fused_track.broken && !pure_track.broken;
        if (unmoved || (!baro_agreed && std::fabs(change) < 0.8))
        {
            // 只是晃了一下。气压计说还在走的话，由它接着跟
            if (is_baro_usable() && baro.is_riding())
            {
                by_baro = true;
            }
            else
            {
                stop_riding();
            }
        }
        else if (is_baro_usable() && baro_done)
        {
            finish_change(time, note);
        }
        else if (std::isfinite(change))
        {
            by_baro = true; // 气压变过了，等它稳定下来
            handover_time = baro.is_riding() ? -1.0 : time;
        }
        else
        {
            finish_unknown(note);
        }
    }

    // IMU 说在动，看看气压计和门同不同意
    void check_others(double time)
    {
        if (!riding || by_baro)
        {
            return;
        }
        // 不能排除还在爬行时，它会多等几秒。看到门开了，或者 IMU 断过、气压计已经说停了，就不用等
        if ((is_door_open() && fused.is_quiet()) || (baro_done && fused.is_gapped()))
        {
            finish_fused(time, 0.5);
            return;
        }
        if (!is_baro_usable() || !baro.is_ready())
        {
            baro_doubt_time = height_doubt_time = time;
            return;
        }
        if (std::fabs(baro.get_change(time)) > 0.3 * std::fabs(pure.get_height()))
        {
            height_doubt_time = time;
        }
        if (baro.is_riding() && !fused.is_riding() && !pure_track.done && !fused_track.broken)
        {
            by_baro = true; // 合在一起算的没有同意，听气压计的
        }
        else if (baro.is_riding() || std::fabs(baro.get_velocity()) > 0.15)
        {
            baro_agreed = baro_agreed || baro.is_riding();
            baro_doubt_time = time;
        }
        else if (baro_done && time - baro_doubt_time > 2.0 && (pure_track.broken || !pure.is_unbraked()))
        {
            finish_change(time, "baro_disagree"); // 气压变过，早就不变了：停下来的时候 IMU 没有发现
        }
        if (riding && !baro_agreed && time - std::min(baro_doubt_time, height_doubt_time) > 4.0)
        {
            stop_riding(); // 气压一直没有变，只是晃了一下
            cancel_imu();
        }
    }

    // 门是起步以后打开的，电梯不可能还在动。平时早就发现停了，到这里说明哪里错了，高度不能用
    void check_door(double time)
    {
        // 玻璃门可能看错。有气压计就多等一会儿，它说还走得很快就听它的
        const bool has_baro = is_baro_usable() && baro.is_ready();
        const double opened = std::max(door_time, start_time);
        if (!riding || !is_door_open() || time - opened < (has_baro ? 3.0 : 1.5) ||
            (has_baro && (door_time < start_time || std::fabs(baro.get_velocity()) > 0.5)))
        {
            return;
        }
        if (door_time > start_time && door_time - start_time < 3.0)
        {
            stop_riding(); // 刚起步就开了门，走一层楼都来不及，本来就没有动
        }
        else
        {
            finish_unknown("door_open");
        }
        cancel_imu();
    }

    // 别的办法知道电梯停了至少 quiet 秒，合在一起算的按现有的数据给出结果
    void finish_fused(double time, double quiet)
    {
        fused.finish_now(quiet);
        const RideResult& value = fused.get_result();
        if (fused_track.broken)
        {
            finish_change(time, fused_track.note);
        }
        else if (value.note == "too_short")
        {
            stop_riding();
        }
        else if (!value.note.empty() && baro_done)
        {
            finish_change(time, value.note);
        }
        else
        {
            finish(value);
        }
        pure.follow(fused);
    }

    // 没有在乘梯，IMU 却说电梯可能动过，或者上一趟报停稳报早了，那时候还在爬行
    void miss(double time, const std::string& note)
    {
        if (note == "inconsistent")
        {
            if (std::isnan(last_height) || std::fabs(get_change(time) - last_height) < 0.8)
            {
                return; // 本来就说了不知道，或者气压计说那个高度是对的
            }
        }
        else
        {
            blind_until = time + 8.0; // 这以后气压计说在动，就信它
            if (is_baro_usable() || (is_door_open() && time - door_time > 5.0))
            {
                return; // 气压计一直看着，真的动了它会知道；门一直开着，动不了
            }
        }
        finish_unknown(note);
    }

    // ---------- 气压计 ----------
    // 气压计说停稳了
    void finish_baro(double time, bool in_cabin)
    {
        const RideResult& value = baro.get_result();
        if (riding && (by_baro || (imu_silent && value.note.empty())))
        {
            // 没赶上起步，把减速当成起步的话，气压计说停稳的时候已经过去 3 s 以上了
            const bool just_started = value.note == "too_short" || time - pure_track.start_time < 2.0;
            if (pure.is_riding() && !pure_track.broken && just_started)
            {
                by_baro = false; // 刚才是风，电梯是后来才开的，IMU 感觉到了，接着由它来算
                baro_doubt_time = height_doubt_time = time;
            }
            else if (value.note.empty() || std::fabs(get_change(time)) > 1.5)
            {
                finish_change(time, value.note); // 它自己可能只跟踪了后半截，所以和起步前的气压比
            }
            else if (value.note == "too_short")
            {
                stop_riding();
                cancel_imu();
            }
            else
            {
                finish_unknown(value.note);
                cancel_imu();
            }
        }
        else if (riding && value.note.empty())
        {
            baro_done = true;
            baro_height = get_change(time);
        }
        else if (!riding && in_cabin && value.note.empty() && std::fabs(value.height) > 2.5 && !drifting &&
                 !is_door_open() && time - door_time > 6.0)
        {
            // IMU 没有感觉到，气压却变了一层楼那么多。开关门、空调引起的变化没有这么大
            RideResult missed = value;
            missed.note = "imu_missed";
            finish(missed);
            cancel_imu();
        }
    }

    // 电梯没有动，气压却一直往一个方向变，是气压计在漂。天气引起的变化要慢几十倍
    void check_drift(double time)
    {
        const double dt = std::min(time - baro_time, 1.0);
        baro_time = time;
        mean_speed += dt / 3.0 * (std::clamp(baro.get_velocity(), -1.0, 1.0) - mean_speed);
        const bool still = is_imu_usable() && pure.is_calibrated() && !riding && time - motion_time > 1.0 &&
                           pure.get_probabilities()[ImmRideDetector::STILL] > 0.8;
        if (!still || std::fabs(mean_speed) < 0.12)
        {
            drift_since = time;
        }
        else if (time - drift_since > 5.0)
        {
            distrust_baro(time);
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

    void distrust_baro(double time)
    {
        drifting = true;
        steady_since = time;
    }

    // 气压计说，从起步到现在升降了多少 m，不知道时是 NaN
    double get_change(double time) const
    {
        return is_baro_usable() ? baro.get_change(time) : std::numeric_limits<double>::quiet_NaN();
    }

    // ---------- 结束 ----------
    void finish(const RideResult& value)
    {
        result = value;
        if (!result.note.empty() && result.note != "baro_disagree")
        {
            result.height_imu = std::numeric_limits<double>::quiet_NaN(); // 只用 IMU 算的靠不住
        }
        ++ride_count;
        stop_riding();
        last_height = result.note.empty() ? result.height : std::numeric_limits<double>::quiet_NaN();
        baro.reset(); // 从现在的高度重新开始，避免同一趟算两次
        mean_speed = 0.0;
    }

    // 知道停了，但是没有完整地跟踪这一趟：比较起步前和现在的气压
    void finish_change(double time, const std::string& note)
    {
        const double change = baro_done && is_baro_usable() ? baro_height : get_change(time);
        if (!baro_agreed && std::fabs(change) < 0.8)
        {
            stop_riding(); // 没有动过，只是晃了一下
        }
        else if (std::fabs(change) > 1.5)
        {
            RideResult value;
            value.direction = change > 0.0 ? 1 : -1;
            value.height = value.height_baro = change;
            value.height_std = baro.get_std(change);
            finish(value);
        }
        else
        {
            finish_unknown(note.empty() ? "baro_disagree" : note);
        }
        cancel_imu();
    }

    // 不知道升降了多少
    void finish_unknown(const std::string& note)
    {
        RideResult value;
        value.note = note;
        finish(value);
    }

    void stop_riding()
    {
        riding = by_baro = false;
        handover_time = -1.0;
        last_height = 0.0;
    }

    // 不是 IMU 自己发现停了的
    void cancel_imu()
    {
        fused.cancel();
        pure.cancel();
    }

    void lose_imu(double time)
    {
        imu_lost = true;
        fused.drop();
        pure.drop();
        fused_track.broken = pure_track.broken = true;
        if (!riding || by_baro)
        {
            return;
        }
        if (!is_baro_usable())
        {
            finish_unknown("imu_lost");
        }
        else if (baro_done)
        {
            finish_change(time, "imu_lost"); // 气压计已经说停了
        }
        else
        {
            // 交给气压计。刚起步 IMU 就坏了的话，气压计还没有反应过来，要等它几秒
            by_baro = true;
            handover_time = baro.is_riding() ? -1.0 : time;
        }
    }

    void lose_baro()
    {
        baro_ok = false;
        if (riding && by_baro)
        {
            finish_unknown("baro_lost");
        }
        baro.reset();
        new_pressure = std::numeric_limits<double>::quiet_NaN();
    }

    ImmRideDetector fused; // IMU 加气压计
    ImmRideDetector pure;  // 只用 IMU
    BaroRideDetector baro; // 只用气压计

    // IMU
    double max_silence = 3.0; // 断流多久以后就不等了 s
    bool imu_lost = true;     // 不能用了，等健康监视说恢复
    bool imu_silent = false;  // 这会儿没有数据，可能马上恢复
    bool imu_skipped = false; // 有些数据没有交给检测器
    double imu_time = -1.0;   // 最近一帧是什么时候给检测器的
    double motion_time = -1e9;
    double blind_until = -1e9; // 在这以前，IMU 可能漏掉了起步，气压计说在动就信它

    // 气压计
    bool baro_ok = false;
    double raw_pressure = 0.0;  // 刚收到的，不管好坏
    double good_pressure = 0.0; // 最近一个能用的
    double new_pressure = std::numeric_limits<double>::quiet_NaN();
    bool drifting = false;   // 在漂，暂时不用
    double mean_speed = 0.0; // 气压算出来的升降速度，平滑过的
    double baro_time = 0.0;
    double drift_since = 0.0;
    double steady_since = 0.0;

    // 门
    bool door_open = false;
    bool door_trusted = false; // 见过门关上，不是玻璃门
    double door_time = -1e9;   // 上次打开或者关上的时间

    // 这一趟
    bool riding = false;
    bool by_baro = false;        // 由气压计判断什么时候停
    double handover_time = -1.0; // IMU 坏了，什么时候交给气压计的。气压计反应过来以后是 -1
    Track fused_track;
    Track pure_track;
    bool baro_done = false;   // 气压计也说停稳了
    double baro_height = 0.0; // 那时候气压说升降了多少
    double start_time = 0.0;
    bool baro_agreed = false;       // 气压计也说过在动
    double baro_doubt_time = 0.0;   // 从什么时候开始，气压计说没有动
    double height_doubt_time = 0.0; // 从什么时候开始，气压变化比 IMU 说的少得多
    double last_height = 0.0;       // 上一趟升降了多少，不知道时是 NaN

    unsigned int ride_count = 0;
    RideResult result;
};
} // namespace xju_elevator
