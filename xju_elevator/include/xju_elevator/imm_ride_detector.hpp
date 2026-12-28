#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include "xju_elevator/air_pressure.hpp"
#include "xju_elevator/gravity_calibrator.hpp"
#include "xju_elevator/kalman_5d.hpp"

namespace xju_elevator
{
// 一趟乘梯的结果
struct RideResult
{
    int direction = 0;       // 1 上行，-1 下行
    double duration = 0.0;   // s
    double peak_speed = 0.0; // m/s
    double height = 0.0;     // 高度变化 m
    double height_std = std::numeric_limits<double>::infinity();
    double height_imu = std::numeric_limits<double>::quiet_NaN();  // 只用 IMU 算的
    double height_baro = std::numeric_limits<double>::quiet_NaN(); // 只用气压计算的
    std::string note;                                              // 不可信时的原因，空的表示可信
};

enum class RideEvent
{
    NONE,
    STARTED,
    FINISHED,
    REJECTED, // 这一趟的高度不能用，原因在 note 里。too_short 是只晃了一下，没有换楼层
    MISSED // 没有在乘梯，但是电梯可能动过，或者上一趟报停稳报早了：不知道在哪一层了
};

/*
    用 IMU 判断电梯的升降，交互多模型（IMM），气压计有数据时一起用
    ---三个运动模型一直并行滤波，每帧给出各自的概率：静止、变加速、匀速
       匀速不能直接变成静止，所以有人在轿厢里跳、开门时气压突变，都不容易被当成停梯
    ---起步有两条判据，满足一条就算：滤波器认为在动；或者只看加速度计，肯定已经有了速度（慢速梯起步很缓，滤波器会犹豫）
    ---停稳：不再加减速，速度回到接近 0，持续一会儿。不能排除还在慢慢爬行时多等几秒，双速梯、液压梯停层前都会爬行
    ---途中 IMU 断一小会儿，按运动模型推算过去。看不清楚到底停没停，就说高度不可信，不猜
    ---停稳以后把整段数据重新滤一遍，起步前和停稳后的速度为 0 当作量测，得到高度变化和它的标准差
    ---算法来自 elevator_floor_switch v0.3 的 ImmElevatorDetector
*/
class ImmRideDetector
{
public:
    enum Model
    {
        STILL = 0,
        ACC = 1,
        CRUISE = 2
    };
    static constexpr int M = 3;

    struct Params
    {
        double calib_time = 2.0;      // 上电以后静止多久用来标定重力 s
        double min_height = 1.5;      // 高度变化比它小，是误触发 m
        double max_ride_time = 180.0; // s
        double max_dt = 0.5; // 没在乘梯时 IMU 最长能断多久 s。快梯起步加速只有 1 s 左右，再长就可能整段没看到
        double max_ride_dt = 3.0;  // 乘梯时最长能断多久，按运动模型推算过去 s
        double max_blind_dt = 1.0; // 没有气压计时，断得比它久就只跟踪到停稳，高度不算数 s
        double max_travel = 0.0;   // 整栋楼有多高，算出来比它还高就是跟丢了，0 表示不检查 m
        double pa_per_meter = 0.0; // 每升高 1 m 气压下降多少 Pa，0 表示按测到的气压算，见 air_pressure.hpp
        double baro_timeout = 1.0; // s

        // 传感器的误差
        double acc_noise = 0.08;        // 单帧加速度的标准差 m/s^2，实际更大时自动放宽
        double baro_noise = 3.0;        // 单次气压的标准差 Pa
        double bias_walk = 0.0005;      // 加速度零偏随机游走 m/s^2/sqrt(s)
        double noise_adapt_time = 20.0; // 静止时在线估计实际噪声的时间常数 s
        double noise_diff_time = 1.0;   // 用相邻两帧之差估计噪声的时间常数 s
        double baro_walk = 0.05; // 风、空调、开关门引起的气压起伏，折算成高度 m/sqrt(s)。小了，给出的标准差会偏小
        double baro_scale_error = 0.06; // 气压换算成高度的比例误差，气温差 3 度就差 1%。走得越远，气压的高度越不可信
        double acc_scale_error = 0.01; // 加速度计的比例误差
        double baro_lag = 0.0;         // 气压计片内的低通让读数慢多少 s

        // 运动模型
        double jerk_noise = 2.0;    // 变加速模型的加加速度强度
        double cruise_noise = 0.03; // 匀速模型的速度扰动强度
        double still_noise = 0.003; // 静止模型每帧的速度扰动 m/s
        double vibration = 0.03;    // 静止、匀速时残余的振动 m/s^2

        // 各阶段平均停留多久，用来算模型之间的转移概率 s
        double still_dwell = 30.0;
        double acc_dwell = 1.5;
        double cruise_dwell = 4.0;
        double acc_to_still = 0.5; // 变加速结束后直接停下的比例，其余进入匀速
        double min_prob = 1e-6;    // 模型概率的下限，防止锁死

        // 起步
        double start_still_prob = 0.1; // 静止概率低于它，滤波器认为在动
        double start_speed = 0.15;     // 速度至少要这么大 m/s
        double sure_time = 0.4;        // 只看加速度计判断时，还要持续这么久 s
        double start_speed_moving = 0.2; // 底盘还在动时，过门槛、压到线缆也有竖直加速度，滤波器那条的速度门限提高 m/s
        double start_rise_moving = 0.04; // 还要已经升降了这么多，颠一下速度很大，但是只有一两厘米 m
        double start_rise = 0.02;        // 途中找减速、找又开走的那一下，升降了这么多才算 m
        double restart_speed = 0.4; // 刚停稳时的速度门限，这时多半是平层微动 m/s
        double restart_time = 4.0;  // 停稳以后多久以内算刚停，开关门都来不及 s
        double shake_acc = 1.5; // 底盘在动，相邻两帧又差这么多，是在过门槛，电梯不可能动 m/s^2

        // 停稳
        double stop_speed = 0.15;       // 速度门限 m/s
        double stop_speed_ratio = 0.25; // 或者低于最高速度的这个比例
        double quiet_time = 0.5;        // 条件要持续多久 s
        // 双速梯、液压梯停层前会以 0.1 到 0.2 m/s 爬行一两秒，这时就收尾的话，高度能差 1 到 2 m
        double creep_speed = 0.12; // 沿行驶方向的速度，加上 creep_sigma 倍标准差超过它，不能排除在爬行 m/s
        double creep_sigma = 1.5;      // 倍
        double min_creep_speed = 0.05; // 速度本身超过它，也不能排除 m/s
        double creep_stop_time = 3.0;  // 不能排除时，要持续这么久才算停稳 s
        double slow_speed = 0.6;       // 比它还慢算慢速梯 m/s
        double slow_time = 12.0;       // 没有气压计时，慢速走了这么久就算不准了，不再跟踪 s
        double brake_speed = 0.25; // 速度估不准时改看有没有减速，减了这么多才算，慢速梯按最高速度的四成 m/s
        double unsure_travel = 3.0; // 断过以后没有看到减速，还在走的话该走这么远了，气压却没有变，就是断的时候停的 m
        double unsure_time = 6.0;     // 分不清是停了还是在走，最多等多久 s
        double doubt_time = 1.5;      // 没在乘梯时断过，之后留意多久有没有漏掉起步 s
        double guard_time = 0.15;     // 零速区间离运动段留多少间隔 s
        double pre_time = 1.0;        // 重新滤波时保留起步前多久的数据 s
        double min_rest = 0.2;        // 起步前至少要看到这么久的静止数据，高度才算数 s
        double disagree_height = 2.0; // IMU 和气压计的高度差超过它（或 20%），是对不上 m
    };

    ImmRideDetector(): ImmRideDetector(Params())
    {
    }

    explicit ImmRideDetector(const Params& params): params(params)
    {
        GravityCalibrator::Params calib;
        calib.time = params.calib_time;
        calib.pa_per_meter = params.pa_per_meter;
        calibrator = GravityCalibrator(calib);
        init_filter();
    }

    bool is_calibrated() const
    {
        return calibrated;
    }

    bool is_riding() const
    {
        return riding;
    }

    int get_direction() const
    {
        return direction;
    }

    double get_velocity() const
    {
        return riding ? ride.x[kalman_5d::V] : 0.0;
    }

    // 乘梯中：从起步到现在升降了多少 m
    double get_height() const
    {
        return riding ? ride.x[kalman_5d::H] : 0.0;
    }

    double get_acceleration() const
    {
        return fused[kalman_5d::A];
    }

    double get_gravity() const
    {
        return gravity + fused[kalman_5d::B];
    }

    // 乘梯中：看样子是停了，还没有报出来，多半是在多等几秒，确认不是在爬行
    bool is_quiet() const
    {
        return riding && quiet_for >= params.quiet_time;
    }

    // 乘梯中：IMU 断过，速度估得不准，要多等几秒才敢说停了。慢速梯不算，气压被风一吹，看上去就像停了
    bool is_gapped() const
    {
        return riding && gapped && peak_speed > params.slow_speed;
    }

    // 乘梯中，没有用气压计：IMU 没有断过，没有看到减速，速度也没有降下来，不可能已经停了
    bool is_unbraked() const
    {
        const double speed = std::fabs(ride.x[kalman_5d::V]);
        const double speed_std = std::sqrt(std::max(ride.p[kalman_5d::V][kalman_5d::V], 0.0));
        return riding && !use_baro && !gapped && !braked && speed > std::max(0.5 * peak_speed, 4.0 * speed_std);
    }

    const std::array<double, M>& get_probabilities() const
    {
        return mu;
    }

    const GravityCalibrator& get_calibrator() const
    {
        return calibrator;
    }

    const RideResult& get_result() const
    {
        return result;
    }

    /*
        每来一帧 IMU 调用一次
        ---vertical_acc：竖直方向的加速度，包含重力，静止时约 9.8
        ---stationary：底盘没有动。armed：在轿厢里，允许触发
        ---pressure：这一帧新到的气压，没有就给 NaN。同一个读数不要重复给，否则会被当成好几次独立的测量
    */
    RideEvent update(double vertical_acc, double dt, bool stationary, bool armed,
                     double pressure = std::numeric_limits<double>::quiet_NaN())
    {
        if (!(dt > 0.0) || !std::isfinite(vertical_acc))
        {
            return RideEvent::NONE; // 混进一个 NaN，滤波器就一直不能用了
        }
        if (dt > (riding ? params.max_ride_dt : params.max_dt))
        {
            forget();
            calibrator.restart();
            return riding ? reject("imu_gap") : armed ? miss("imu_gap") : RideEvent::NONE;
        }
        time += dt;

        double z_baro = std::numeric_limits<double>::quiet_NaN();
        double baro_dt = dt; // 离上一个气压读数多久，气压计一般比 IMU 慢
        if (std::isfinite(pressure))
        {
            baro_dt = std::min(baro_age + dt, params.baro_timeout);
            follow_pressure(pressure);
            z_baro = (reference_pressure - pressure) / pa_per_meter;
            baro_age = 0.0;
        }
        else
        {
            baro_age += dt;
        }
        if (!calibrated)
        {
            return calibrate(vertical_acc, dt, stationary, armed, pressure);
        }

        const double z_acc = vertical_acc - gravity;
        if (is_shaken(z_acc, dt) && !riding && !stationary)
        {
            // 底盘在过门槛。这种颠簸积分进去会留下假的速度，正好盖住紧接着的起步。门还开着，按静止重新开始
            restart_still(fused[kalman_5d::B], bias_var);
            forget();
            diff_var = noise_var;
            return RideEvent::NONE;
        }
        chassis_still = stationary;
        update_models(dt, z_acc, z_baro);
        if (stationary && mu[STILL] > 0.9)
        {
            const double error = z_acc - fused[kalman_5d::B];
            noise_var += dt / params.noise_adapt_time * (error * error - noise_var);
        }

        Sample sample;
        sample.time = time;
        sample.dt = dt;
        sample.z_acc = z_acc;
        sample.z_baro = z_baro;
        sample.acc_var = get_acc_var();
        sample.armed = armed;
        sample.stationary = stationary;
        sample.accelerating = mu[ACC] >= 0.5;
        sample.bias = fused[kalman_5d::B];
        sample.bias_var = bias_var;
        history.push_back(sample);
        push_acc += std::min(dt / 0.3, 1.0) * (z_acc - sample.bias - push_acc);
        while (history.front().time < time - KEEP_TIME)
        {
            history.pop_front();
            rest_before = false;
        }
        if (riding)
        {
            return update_ride(sample, baro_dt);
        }
        if (is_stopped_late())
        {
            return miss("inconsistent"); // 上一趟报停稳的时候其实还在爬行，算出来的高度作废
        }
        const RideEvent event = try_start(dt);
        return event == RideEvent::NONE ? watch_gap(dt) : event;
    }

    // 别的办法知道电梯停了至少 quiet 秒，按现有的数据给出结果
    void finish_now(double quiet)
    {
        if (riding)
        {
            quiet_since = pushed_time = std::min(quiet_since, time - quiet);
            finish(false);
        }
    }

    // 别的办法知道电梯停着，这里却以为在动：放弃这一趟。最近 1 s 要是静止的，直接用它校正重力，不用重新标定：
    // 标定的 2 s 里检测器不工作，电梯正好在这时开走就没有人知道了
    void cancel()
    {
        if (!riding)
        {
            return;
        }
        double value = 0.0;
        const bool at_rest = get_recent_gravity(1.0, value);
        reject("cancelled", !at_rest);
        if (at_rest)
        {
            gravity = value;
            restart_still(0.0, 1e-4);
            history.clear();
            rest_before = true;
        }
    }

    // IMU 坏了：放弃这一趟，之前的数据也不要了
    void drop()
    {
        riding = false;
        samples.clear();
        forget();
    }

    // 另一个检测器刚给出了结果，照它的重力和零偏，从静止重新开始
    void follow(const ImmRideDetector& other)
    {
        riding = false;
        samples.clear();
        gravity = other.gravity;
        calibrated = other.calibrated;
        restart_still(other.fused[kalman_5d::B], other.bias_var);
        history.clear();
        rest_before = true;
        stop_time = time - (other.time - other.stop_time);
        just_ended = false;
    }

private:
    using Vec = kalman_5d::Vec;
    using Mat = kalman_5d::Mat;

    static constexpr double KEEP_TIME = 4.0; // 没在乘梯时保留最近多久的数据 s
    static constexpr double GAP = 0.2;       // IMU 两帧间隔超过它，就是断了 s
    static constexpr double PUSH = 0.05;     // 平滑后的加速度超过它，才值得去找加减速 m/s^2
    static constexpr double STILL_ACC = 0.04; // 平滑后的加速度超过它，不能算停稳。噪声大时放宽到 4 倍标准差 m/s^2
    static constexpr double MAX_STILL_ACC = 0.12;
    static constexpr double STEADY_SPEED = 0.12; // 平稳的时候，加速度计积分出来的速度变化不超过它 m/s
    static constexpr double SHAKE_HOLD = 0.15;     // 抖得很厉害以后，再过这么久才算过完坎 s
    static constexpr double MAX_PUSH_TIME = 20.0;  // 没有电梯能连续加减速这么久 s
    static constexpr double MAX_BLIND_TIME = 30.0; // 没有气压计，又断过，最多等多久 s
    static constexpr double MIN_PULSE = 0.1;       // 双速梯从爬行到停住，速度变化在这个范围 m/s
    static constexpr double MAX_PULSE = 0.3;
    // 前后相关的噪声，静止时最多折算成 0.3 m/s^2，运行时 0.6。再大就不像 IMU 自己的噪声，多半是标定时有人在搬机器人
    static constexpr double MAX_COLORED = 0.09;
    static constexpr double MAX_MOVING = 6.0;   // 底盘在动、电梯还没开时，噪声最多折算到几倍
    static constexpr double SCALE_TIME = 15.0;  // 见 build_model s
    static constexpr double SETTLE_SPEED = 0.5; // 快停稳了：速度低于它，而且估得比 SETTLE_STD 准 m/s
    static constexpr double SETTLE_STD = 0.25;  // m/s
    static constexpr double KNOWN_STD = 0.1;    // 标准差比它小，速度就算估得准 m/s
    static constexpr double JUMP_TIME = 0.15; // 快停稳时，气压平均这么久，差了 JUMP_SIZE 以上，就是跳了 s
    static constexpr double JUMP_SIZE = 0.5; // m
    static constexpr double REST_TIME = 0.3; // 减速以后平稳了这么久，才算停过一次，或者开始爬行 s

    struct Sample
    {
        double time = 0.0;
        double dt = 0.0;
        double z_acc = 0.0;
        double z_baro = std::numeric_limits<double>::quiet_NaN();
        double acc_var = 0.0;      // 这一帧加速度噪声的方差
        bool armed = false;        // 在轿厢里
        bool stationary = true;    // 底盘没有动
        bool accelerating = false; // 变加速模型的概率最大
        bool settling = false;     // 乘梯中：快停稳了，见 step
        double bias = 0.0;
        double bias_var = 1e-4;
    };

    struct Filter
    {
        Vec x{};
        Mat p{};
        double baro_dt = 0.0;     // 离上一个气压读数多久 s
        double baro_offset = 0.0; // 快停稳时，气压高度平均比估计的高多少 m
    };

    // 从什么时候开始动的
    struct Start
    {
        bool ok = false;
        double time = 0.0;
        double speed = 0.0; // 只用加速度计积分到现在的速度 m/s
    };

    // ---------- 传感器 ----------
    // 换算系数按最近 5 个读数的中位数算。有的气压计上电以后头几个读数是默认值 1013 hPa，在高原上系数会错两成到五成
    void follow_pressure(double pressure)
    {
        recent_pressures[pressure_count++ % recent_pressures.size()] = pressure;
        if (riding)
        {
            return;
        }
        auto values = recent_pressures;
        const size_t n = std::min(pressure_count, values.size());
        std::nth_element(values.begin(), values.begin() + n / 2, values.begin() + n);
        const double middle = values[n / 2];
        if (std::fabs(middle - reference_pressure) < 0.01 * reference_pressure)
        {
            return;
        }
        reference_pressure = middle;
        pa_per_meter = get_pa_per_meter(params.pa_per_meter, middle);
        realign_baro = true;
        for (auto& sample : history)
        {
            sample.z_baro = std::numeric_limits<double>::quiet_NaN(); // 按旧的基准算的，作废
        }
    }

    RideEvent calibrate(double vertical_acc, double dt, bool stationary, bool armed, double pressure)
    {
        const auto status = calibrator.update(vertical_acc, dt, stationary, pressure);
        if (status == GravityCalibrator::Status::DONE)
        {
            gravity = calibrator.get_gravity();
            noise_var = calibrator.get_noise() * calibrator.get_noise();
            init_filter();
            rest_before = true; // 标定合格，说明之前这 2 s 是静止的
            calibrated = true;
            if (!armed)
            {
                calibrator.trust(gravity);
                // 是 IMU 自己的特性，只在厅外量。轿厢里有人上下，晃动看上去也像前后相关的噪声
                color = calibrator.get_color();
                spread = calibrator.get_spread();
                calib_var = noise_var;
            }
            return RideEvent::NONE;
        }
        if (armed && status == GravityCalibrator::Status::REJECTED)
        {
            return miss("moved"); // 在轿厢里标定，加速度或者气压却在变，电梯开了
        }
        return armed && dt > GAP ? miss("imu_gap") : RideEvent::NONE; // 断的那一会儿，电梯可能正好开了
    }

    // 更新噪声的估计，返回是不是抖得很厉害。相邻两帧之差的方差约等于噪声方差的 2 倍，乘梯中也能跟踪
    bool is_shaken(double z_acc, double dt)
    {
        const double square = 0.5 * (z_acc - last_acc) * (z_acc - last_acc);
        diff_var += std::min(dt / params.noise_diff_time, 1.0) * (square - diff_var);
        shake_var += std::min(dt / 0.15, 1.0) * (square - shake_var);
        last_acc = z_acc;
        shaken_time = shake_var > params.shake_acc * params.shake_acc ? time : shaken_time;
        return time - shaken_time < SHAKE_HOLD;
    }

    // 加速度的方差取标称值和在线估计里较大的。噪声前后相关时，折算成积分以后一样大的白噪声
    double get_acc_var() const
    {
        // 后来在轿厢里变大的噪声不折算：多半是有人上下、轿厢在晃
        const double extra = std::min((color - 1.0) * std::min(noise_var, calib_var), MAX_COLORED);
        // 电梯在运行，或者底盘在动时，噪声变大了多少，只能从相邻两帧之差看出来。前后相关的噪声，差值会小好几倍，要换算回去
        // 最多按静止时的 4 倍算：好的 IMU 静止时噪声极小，量到的相关是它自己的低频噪声，和运行时的振动不是一回事
        // 还没开的时候估大了更糟，慢速梯的起步会被当成噪声
        const double limit = std::min(16.0 * color * calib_var, 4.0 * MAX_COLORED);
        const double times = riding ? color * spread : std::min(color * spread, MAX_MOVING);
        const double running = riding || !chassis_still ? std::min(times * diff_var, limit) : 0.0;
        return std::max({params.acc_noise * params.acc_noise, noise_var + extra, diff_var, running});
    }

    double get_baro_var() const
    {
        const double std = params.baro_noise / pa_per_meter;
        return std * std;
    }

    // 最近 duration 秒测到的重力。底盘在动、断过、前后两半对不上、不像重力，都不能用
    bool get_recent_gravity(double duration, double& value) const
    {
        double sums[2] = {0.0, 0.0};
        double times[2] = {0.0, 0.0};
        for (const auto& sample : history)
        {
            const double age = time - sample.time;
            if (age >= duration)
            {
                continue;
            }
            if (!sample.stationary || sample.dt > GAP)
            {
                return false;
            }
            const int half = age < 0.5 * duration ? 1 : 0;
            sums[half] += sample.z_acc * sample.dt;
            times[half] += sample.dt;
        }
        if (times[0] < 0.4 * duration)
        {
            return false;
        }
        value = gravity + (sums[0] + sums[1]) / (times[0] + times[1]);
        return std::fabs(sums[1] / times[1] - sums[0] / times[0]) < 0.15 && calibrator.is_plausible(value);
    }

    // ---------- 模型 ----------
    // 气压换算成高度有比例误差，走了 h 米就偏了 h 的百分之几，当成气压偏置在漂：到现在的方差是 (比例误差 * h)^2，
    // 每秒增加 2 * 比例误差^2 * h * v。h 最多按 15 s 的行程算，再大的话，走得久了气压就不起作用，停下来以后要等很久
    void build_model(int model, double dt, const Vec& state, Mat& f, Mat& q) const
    {
        using namespace kalman_5d;
        f = identity();
        q = Mat{};
        const double speed = std::fabs(state[V]);
        const double far = std::min(std::fabs(state[H]), SCALE_TIME * speed);
        const double scale_var = 2.0 * params.baro_scale_error * params.baro_scale_error * far * speed;
        q[B][B] = params.bias_walk * params.bias_walk * dt;
        q[D][D] = (params.baro_walk * params.baro_walk + scale_var) * dt;
        const double vibration_var = params.vibration * params.vibration;
        if (model == STILL)
        {
            f[V][V] = 0.0;
            f[A][A] = 0.0;
            q[H][H] = 1e-10;
            q[V][V] = params.still_noise * params.still_noise;
            q[A][A] = vibration_var;
        }
        else if (model == ACC)
        {
            const double s = params.jerk_noise * params.jerk_noise;
            const double dt2 = dt * dt;
            const double dt3 = dt2 * dt;
            f[H][V] = dt;
            f[H][A] = 0.5 * dt2;
            f[V][A] = dt;
            q[H][H] = s * dt3 * dt2 / 20.0;
            q[H][V] = q[V][H] = s * dt2 * dt2 / 8.0;
            q[H][A] = q[A][H] = s * dt3 / 6.0;
            q[V][V] = s * dt3 / 3.0;
            q[V][A] = q[A][V] = s * dt2 / 2.0;
            q[A][A] = s * dt;
        }
        else
        {
            const double s = params.cruise_noise * params.cruise_noise;
            f[H][V] = dt;
            f[A][A] = 0.0;
            q[H][H] = s * dt * dt * dt / 3.0;
            q[H][V] = q[V][H] = s * dt * dt / 2.0;
            q[V][V] = s * dt;
            q[A][A] = vibration_var;
        }
    }

    // 气压读数 = 高度 + 偏置。片内的低通让它慢 baro_lag 秒，匀速走的时候正好少走了 baro_lag * 速度
    Vec get_baro_row() const
    {
        Vec h = kalman_5d::row(kalman_5d::H, kalman_5d::D);
        h[kalman_5d::V] = -params.baro_lag;
        return h;
    }

    void init_filter()
    {
        using namespace kalman_5d;
        for (int j = 0; j < M; ++j)
        {
            x[j] = Vec{};
            p[j] = Mat{};
            p[j][H][H] = 1e-6;
            p[j][V][V] = 1e-4;
            p[j][A][A] = 1e-3;
            p[j][B][B] = 4e-4;
            p[j][D][D] = 1e4; // 偏置未知，由第一次气压定下来
        }
        mu = {0.98, 0.01, 0.01};
        fused = Vec{};
        bias_var = 4e-4;
        realign_baro = false;
    }

    // 不知道之前的数据里电梯在做什么了
    void forget()
    {
        history.clear();
        rest_before = false;
    }

    // 确定电梯停着，从静止重新开始，只保留零偏和它的方差。方差不能放大，不然缓慢的起步会被当成零偏变了
    void restart_still(double bias, double var)
    {
        init_filter();
        var = std::clamp(var, 1e-6, 4e-4);
        for (int j = 0; j < M; ++j)
        {
            x[j][kalman_5d::B] = bias;
            p[j][kalman_5d::B][kalman_5d::B] = var;
        }
        fused[kalman_5d::B] = bias;
        bias_var = var;
    }

    // IMM 的一步：混合、各模型滤波、更新模型概率
    void update_models(double dt, double z_acc, double z_baro)
    {
        using namespace kalman_5d;
        const double leave_still = 1.0 - std::exp(-dt / params.still_dwell);
        const double leave_acc = 1.0 - std::exp(-dt / params.acc_dwell);
        const double leave_cruise = 1.0 - std::exp(-dt / params.cruise_dwell);
        const double transition[M][M] = {
            {1.0 - leave_still, leave_still, 0.0},
            {leave_acc * params.acc_to_still, 1.0 - leave_acc, leave_acc * (1.0 - params.acc_to_still)},
            {0.0, leave_cruise, 1.0 - leave_cruise}};

        std::array<double, M> prior{};
        std::array<Vec, M> x0{};
        std::array<Mat, M> p0{};
        for (int j = 0; j < M; ++j)
        {
            for (int i = 0; i < M; ++i)
            {
                prior[j] += transition[i][j] * mu[i];
            }
            for (int i = 0; i < M; ++i)
            {
                const double w = transition[i][j] * mu[i] / prior[j];
                for (int k = 0; k < N; ++k)
                {
                    x0[j][k] += w * x[i][k];
                }
            }
            for (int i = 0; i < M; ++i)
            {
                const double w = transition[i][j] * mu[i] / prior[j];
                for (int r = 0; r < N && w > 0.0; ++r)
                {
                    for (int k = 0; k < N; ++k)
                    {
                        p0[j][r][k] += w * (p[i][r][k] + (x[i][r] - x0[j][r]) * (x[i][k] - x0[j][k]));
                    }
                }
            }
        }

        std::array<double, M> likelihood{};
        const double acc_var = get_acc_var();
        for (int j = 0; j < M; ++j)
        {
            Mat f;
            Mat q;
            build_model(j, dt, x0[j], f, q);
            predict(x0[j], p0[j], f, q);
            likelihood[j] = kalman_5d::update(x0[j], p0[j], row(A, B), z_acc, acc_var);
        }
        if (std::isfinite(z_baro))
        {
            for (int j = 0; j < M; ++j)
            {
                if (realign_baro)
                {
                    align_baro(x0[j], p0[j], z_baro);
                }
                likelihood[j] += kalman_5d::update(x0[j], p0[j], get_baro_row(), z_baro, get_baro_var());
            }
            realign_baro = false;
        }

        double max_log = -std::numeric_limits<double>::infinity();
        std::array<double, M> log_prob{};
        for (int j = 0; j < M; ++j)
        {
            log_prob[j] = std::log(prior[j]) + likelihood[j];
            max_log = std::max(max_log, log_prob[j]);
        }
        double sum = 0.0;
        for (int j = 0; j < M; ++j)
        {
            mu[j] = std::exp(log_prob[j] - max_log);
            sum += mu[j];
        }
        for (int j = 0; j < M; ++j)
        {
            mu[j] = std::max(mu[j] / sum, params.min_prob);
        }
        sum = mu[0] + mu[1] + mu[2];
        for (int j = 0; j < M; ++j)
        {
            mu[j] /= sum;
        }
        x = x0;
        p = p0;

        fused = Vec{};
        for (int j = 0; j < M; ++j)
        {
            for (int k = 0; k < N; ++k)
            {
                fused[k] += mu[j] * x[j][k];
            }
        }
        bias_var = 0.0;
        for (int j = 0; j < M; ++j)
        {
            const double d = x[j][B] - fused[B];
            bias_var += mu[j] * (p[j][B][B] + d * d);
        }
    }

    // 气压偏置重新对准到当前高度
    void align_baro(Vec& state, Mat& cov, double z_baro) const
    {
        using namespace kalman_5d;
        state[D] = z_baro - state[H];
        for (int k = 0; k < N; ++k)
        {
            cov[D][k] = cov[k][D] = 0.0;
        }
        cov[D][D] = get_baro_var();
    }

    // 假定在动的话，速度是多少
    double get_moving_speed() const
    {
        return (mu[ACC] * x[ACC][kalman_5d::V] + mu[CRUISE] * x[CRUISE][kalman_5d::V]) / (mu[ACC] + mu[CRUISE]);
    }

    // ---------- 起步 ----------
    // 从电梯停住的时候算起，不是从报停稳的时候。分不清停没停的时候会报得晚好几秒，电梯都可以再开了
    double get_start_speed() const
    {
        return time - stop_time < params.restart_time ? params.restart_speed : params.start_speed;
    }

    RideEvent try_start(double dt)
    {
        if (!history.back().armed)
        {
            sure_for = 0.0;
            return RideEvent::NONE;
        }
        Start start = start_by_filter();
        if (!start.ok)
        {
            if (sure_for <= 0.0 && std::fabs(push_acc) < PUSH && time - stop_time > params.restart_time + 0.5)
            {
                return RideEvent::NONE; // 没有在加速，不用找。刚停过的不能省，门限降下来的时候，加速可能已经结束了
            }
            // 底盘颠一下，是先加速、再减速。只从中间算起的话，看上去也有了速度，所以起点之前也要查
            start = search_start(get_start_speed(), params.start_rise_moving, 5.0, false, -1e9, true);
            sure_for = start.ok ? sure_for + dt : 0.0;
            if (sure_for < params.sure_time)
            {
                return RideEvent::NONE; // 先等滤波器判断，它找的起点更准
            }
        }
        begin(start);
        return RideEvent::STARTED;
    }

    // 办法一：滤波器认为在动，速度够大，加速度计也支持，防止气压跳变冒充起步
    Start start_by_filter() const
    {
        Start start;
        if (mu[STILL] >= params.start_still_prob)
        {
            return start;
        }
        // 最近一段加减速是从什么时候开始的，中间平稳不到 0.3 s 的算同一段
        // 不要求之前是静止的概率大：气压缓慢起伏时，滤波器会以为在以每秒几厘米的速度匀速移动
        double quiet = 0.0;
        bool found = false;
        for (auto it = history.rbegin(); it != history.rend() && !(found && quiet >= 0.3); ++it)
        {
            if (it->accelerating)
            {
                found = true;
                start.time = it->time;
                quiet = 0.0;
            }
            else
            {
                quiet += std::min(it->dt, 0.05); // 断了的那一段不知道电梯在做什么，不能算平稳
            }
        }
        if (!found)
        {
            return start; // 最近没有加速过，只是气压在变
        }
        double min_speed = get_start_speed();
        double min_rise = 0.0;
        Filter check;
        bool first = true;
        bool gap = false;
        for (const auto& sample : history)
        {
            if (sample.time >= start.time)
            {
                if (!sample.armed)
                {
                    return start; // 开始动的时候还不在轿厢里
                }
                gap = gap || sample.dt > GAP;
                if (!sample.stationary)
                {
                    min_speed = std::max(min_speed, params.start_speed_moving);
                    min_rise = params.start_rise_moving;
                }
            }
            if (sample.time >= start.time - params.pre_time)
            {
                step(check, sample, first, false, sample.time <= start.time - params.guard_time);
                first = false;
            }
        }
        const double speed = get_moving_speed();
        start.speed = check.x[kalman_5d::V];
        start.ok = std::fabs(speed) > min_speed && std::fabs(start.speed) > min_speed && start.speed * speed > 0.0 &&
                   std::fabs(check.x[kalman_5d::H]) >= min_rise;
        if (start.ok && gap)
        {
            start.ok = is_speed_changed(); // 断的那一段是按一帧的加速度推算的，轿厢正好在晃就会推出假的速度
        }
        return start;
    }

    /*
        办法二：只用加速度计，从现在往回累加，找最像电梯开了的起点：从那一刻积分到现在，速度是噪声的倍数最大
        ---min_speed、min_rise、min_ratio：速度、升降高度、速度是噪声的几倍，至少要这么多
        ---skip_gap：跳过断了的那一段，只看前后真正测到的。after：只看这个时刻以后的。check_before：见 is_held_before
    */
    Start search_start(double min_speed, double min_rise, double min_ratio, bool skip_gap = false, double after = -1e9,
                       bool check_before = false) const
    {
        Start start;
        double span = 0.0;
        double sum_v = 0.0;
        double sum_h = 0.0;
        double var = 0.0;
        double checked = 1e18;
        for (auto it = history.rbegin(); it != history.rend() && it->armed && it->time > after; ++it)
        {
            if (skip_gap && it->dt > GAP)
            {
                continue;
            }
            sum_v += it->z_acc * it->dt;
            sum_h += it->z_acc * it->dt * (span + 0.5 * it->dt);
            span += it->dt;
            var += (it->acc_var + (it->dt > GAP ? 0.16 : 0.0)) * it->dt * it->dt; // 断了的那一段，加速度按 ±0.4 估计
            // 乘梯中用这一趟滤波器的零偏：在线的万一没有认出在加速，会把加速度算进零偏里
            const double bias = riding ? ride.x[kalman_5d::B] : it->bias;
            const double speed = sum_v - bias * span;
            const double rise = sum_h - 0.5 * bias * span * span;
            const double ratio = std::fabs(speed) / std::sqrt(var + it->bias_var * span * span);
            if (!(ratio > min_ratio && std::fabs(speed) > min_speed && std::fabs(rise) > min_rise))
            {
                continue;
            }
            if (check_before)
            {
                if (checked - it->time < 0.008)
                {
                    continue; // 每次都要往前算 1 s。帧率很高时，隔 10 ms 查一次就够了
                }
                checked = it->time;
                if (!is_held_before(it, sum_v, span, bias, speed))
                {
                    continue;
                }
            }
            min_ratio = ratio;
            start.ok = true;
            start.time = it->time;
            start.speed = speed;
        }
        return start;
    }

    // 起点往前挪 0.3 到 1 s，积分到现在的速度，平均还有没有原来的六成：电梯开动之前是停着的，应该差不多。没有数据就算有
    template <class Iterator>
    bool is_held_before(Iterator it, double sum_v, double span, double bias, double speed) const
    {
        const double start = it->time;
        double sum = 0.0;
        int count = 0;
        for (++it; it != history.rend() && it->dt <= GAP && it->time > start - 1.0; ++it)
        {
            sum_v += it->z_acc * it->dt;
            span += it->dt;
            if (it->time < start - 0.3)
            {
                sum += sum_v - bias * span;
                ++count;
            }
        }
        return count == 0 || (sum / count) * speed > 0.6 * speed * speed;
    }

    // 认定起步了，用缓存的数据追到现在
    void begin(const Start& start)
    {
        sure_for = doubt_left = hint_speed = 0.0;
        start_time = start.time;
        direction = heading = start.speed > 0.0 ? 1 : -1;
        samples.assign(history.begin(), history.end());
        use_baro = baro_age < params.baro_timeout;
        // 气压的基准用起步前最近 1 s 的，再早门可能还没有关。刚标定完就开动时一个都没有，用途中的第一个
        std::vector<double> before;
        for (const auto& sample : samples)
        {
            if (sample.time >= start_time - params.pre_time && sample.time <= start_time - params.guard_time &&
                std::isfinite(sample.z_baro))
            {
                before.push_back(sample.z_baro);
            }
        }
        baro_start = get_median(before);
        // 起步之前没有一段静止的数据，可能只看到了起步的后半截，和途中断过一样，不能等速度回到 0 才算停稳
        vague = !rest_before && start_time - params.guard_time - samples.front().time < params.min_rest;
        gapped = vague;
        braked = false;
        speed_before = baro_offset = lost_for = 0.0;
        cruise_for = calm_for = rest_since = again_speed = push_for = slow_for = blind_for = 0.0;
        for (size_t i = 0; i < samples.size(); ++i)
        {
            step(ride, samples[i], i == 0, use_baro, samples[i].time <= start_time - params.guard_time);
        }
        ride_time = time - start_time;
        peak_speed = std::fabs(ride.x[kalman_5d::V]);
        quiet_for = quiet_speed = quiet_acc = 0.0;
        quiet_since = time;
        riding = true;
    }

    // 报完停稳以后几秒内又减了一次速，二三十厘米每秒，正是从爬行到停住：说明报的时候还没有停
    // 没有气压计时，速度偶尔会估差这么多，看上去像是已经停了
    bool is_stopped_late()
    {
        if (!just_ended || std::fabs(push_acc) > PUSH)
        {
            return false; // 还在变速，等它结束，也可能是新的一趟开始了
        }
        if (time - end_time > params.restart_time)
        {
            just_ended = false;
            return false;
        }
        // 只看最近 1.5 s：这一下很短。时间长了，零偏的误差、有人上下时的晃动会累积成假的速度
        const Start pulse = search_start(MIN_PULSE, 0.0, 5.0, false, time - 1.5);
        if (!pulse.ok || pulse.speed * direction > 0.0 ||
            std::fabs(search_start(MIN_PULSE, 0.0, 5.0).speed) > MAX_PULSE)
        {
            return false;
        }
        just_ended = false;
        return true;
    }

    // 没在乘梯时断了一小会儿：之后没有认出起步，速度却好像变了，可能正好漏了一部分起步，要说出来
    RideEvent watch_gap(double dt)
    {
        if (dt > GAP)
        {
            doubt_left = params.doubt_time;
            hint_speed = hint_for = hint_moving = 0.0;
        }
        if (doubt_left > 0.0)
        {
            doubt_left -= dt > GAP ? 0.0 : dt;
            if (doubt_left > 0.0)
            {
                return RideEvent::NONE;
            }
            if (is_speed_changed())
            {
                return miss("imu_gap");
            }
            hint_speed = is_speed_changed(1.5) ? get_gap_speed() : 0.0;
        }
        // 慢速梯起步的大半落在中断里，剩下的那点速度变化和噪声分不太开。有气压计的话，滤波器过一两秒就会认定它在走，
        // 两边的方向又一致，就不能当作没动。只有气压不算数，可能是阵风
        if (hint_speed != 0.0)
        {
            const double speed = get_moving_speed();
            hint_for += dt;
            hint_moving = std::fabs(speed) > params.start_speed && speed * hint_speed > 0.0 ? hint_moving + dt : 0.0;
            if (hint_moving > 1.0)
            {
                hint_speed = 0.0;
                return miss("imu_gap");
            }
            hint_speed = hint_for < 4.0 ? hint_speed : 0.0;
        }
        return RideEvent::NONE;
    }

    // 中断前后速度变了没有，变化是噪声的 times 倍以上才算
    bool is_speed_changed(double times = 4.0) const
    {
        double std = 0.0;
        const double speed = get_gap_speed(&std);
        return std::fabs(speed) > std::max(0.05, times * std);
    }

    // 只看中断前后真正测到的加速度，速度变了多少。有人上下时轿厢会晃，所以取最后 0.4 s 的平均，刚好是晃一个来回
    double get_gap_speed(double* std = nullptr) const
    {
        double from = time;
        for (const auto& sample : history)
        {
            if (sample.dt > GAP && sample.time > time - params.doubt_time - 0.5)
            {
                from = sample.time - sample.dt - 0.8; // 中断前 0.8 s
                break;
            }
        }
        double speed = 0.0;
        double span = 0.0;
        double var = 0.0;
        double bias = 0.0;
        double first_bias_var = 0.0;
        double mean_sum = 0.0;
        double mean_span = 0.0;
        for (const auto& sample : history)
        {
            if (sample.time < from || sample.dt > GAP || !sample.armed)
            {
                continue;
            }
            if (span == 0.0)
            {
                bias = sample.bias; // 用最早的零偏，之后万一在加速，会被算进零偏里
                first_bias_var = sample.bias_var;
            }
            speed += (sample.z_acc - bias) * sample.dt;
            span += sample.dt;
            var += sample.acc_var * sample.dt * sample.dt;
            if (time - sample.time < 0.4)
            {
                mean_sum += speed * sample.dt;
                mean_span += sample.dt;
            }
        }
        if (std != nullptr)
        {
            *std = std::sqrt(var + first_bias_var * span * span);
        }
        return mean_span > 0.0 ? mean_sum / mean_span : 0.0;
    }

    // ---------- 乘梯中 ----------
    RideEvent update_ride(Sample sample, double baro_dt)
    {
        using namespace kalman_5d;
        const double dt = sample.dt;
        const bool gap = dt > GAP;
        if (gap)
        {
            speed_before = std::fabs(ride.x[V]);
            gap_time = time;
        }
        sample.settling = ride.p[V][V] < SETTLE_STD * SETTLE_STD &&
                          (peak_speed < params.slow_speed ? braked : std::fabs(ride.x[V]) < SETTLE_SPEED);
        samples.push_back(sample);
        step(ride, sample, false, use_baro, false);
        ride_time = time - start_time;
        const double speed = ride.x[V];
        const double speed_std = std::sqrt(std::max(ride.p[V][V], 0.0));
        peak_speed = std::max(peak_speed, std::fabs(speed));
        if (gap)
        {
            gapped = true; // 断的时候加减速没有看到，之后的速度估计不可靠
            braked = false;
            calm_for = 0.0;
            vague = vague || (dt > params.max_blind_dt && !use_baro);
        }

        // 途中断过、没有气压计时，速度估不准；慢速梯只有二三十厘米每秒，气压被风一吹就能偏这么多
        // 这几种情况都不能只凭速度说停了，要看加速度计有没有减速：它不受风的影响，时间又短，零偏也来不及累积
        const bool with_baro = use_baro && baro_age < params.baro_timeout;
        const bool doubtful = gapped || !with_baro || peak_speed < params.slow_speed;
        if (doubtful && !braked && (push_acc * direction < -PUSH || gap))
        {
            const double min_speed = std::min(params.brake_speed, std::max(0.4 * peak_speed, 0.12));
            const Start brake = search_start(min_speed, params.start_rise, 6.0, true);
            braked = brake.ok && brake.speed * direction < 0.0;
        }
        const std::string mixed = find_mixed(dt);
        if (!mixed.empty())
        {
            return reject(mixed, push_for > MAX_PUSH_TIME);
        }

        // 速度估得准的时候，离 0 差这么多就是还在动，不能按误差处理
        const bool slow = std::fabs(speed) <
                          std::max(params.stop_speed, std::min(params.stop_speed_ratio * peak_speed, 4.0 * speed_std));
        update_quiet(sample, slow || (braked && (!with_baro || speed_std > KNOWN_STD)));

        // 起步十来秒了，高度没有变多少：不是在乘梯，平稳下来就收尾
        const double height = ride.x[H];
        const bool unmoved = ride_time > 10.0 && std::fabs(height) < 1.0;
        // 看到了减速，速度估计里剩下的是累积误差。没有断过的话，误差不应该这么大，多等一会儿
        const bool odd = !gapped && std::fabs(speed) > 0.5 * peak_speed;
        // 没有看到减速，又断过：是断的时候停的，还是仍在匀速走，加速度计分不出来，只能看气压。还在走的话该走这么远了，
        // 速度估计还是 0，就是停了。一直分不清就说高度不可信
        const bool stopped = speed_before * (time - gap_time) > params.unsure_travel;
        if (!unmoved && doubtful && (!braked || odd) && !stopped)
        {
            if (quiet_for < params.unsure_time)
            {
                return check_ride(sample, baro_dt);
            }
            vague = gapped || !with_baro;
        }
        // 高度还没有变多少的话，可能是晃动引起的假起步，还没了结电梯就真的开了，而且往反方向开，看上去正好像是减速。
        // 这时不管速度朝哪边，只要不能排除在动，都多等一会儿。没来得及收尾就掉头了的话，要看现在往哪边走
        if (std::fabs(speed) > std::max(params.start_speed, 3.0 * speed_std))
        {
            heading = speed > 0.0 ? 1 : -1;
        }
        const double along = std::fabs(height) < params.min_height ? std::fabs(speed) : speed * heading;
        const bool creeping =
            along > params.min_creep_speed || along + params.creep_sigma * speed_std > params.creep_speed;
        // 停得很缓的，或者停了好几秒、正要收尾又缓缓开了的，滤波器都看不出来，要看最近零点几秒的平均加速度
        // 当成已经停了的话，这点加速度会被算成零偏变了，反过来改掉整趟的高度，能差一米多
        const double max_acc = std::clamp(4.0 * std::sqrt(sample.acc_var * dt / 0.6), STILL_ACC, MAX_STILL_ACC);
        pushed_time = std::fabs(quiet_acc) > max_acc ? time : pushed_time;
        if (pushed_time < time && quiet_for >= (creeping || !slow ? params.creep_stop_time : params.quiet_time))
        {
            return finish(creeping);
        }
        return check_ride(sample, baro_dt);
    }

    // 是不是把两趟混成了一趟：停得太短，没来得及收尾就又开了，高度算不清了。返回原因，没有就是空的
    std::string find_mixed(double dt)
    {
        if (mu[ACC] < 0.5)
        {
            cruise_for += std::min(dt, GAP);
            again_speed = push_for = 0.0;
            calm_for += dt;
            if (braked && calm_for > REST_TIME)
            {
                rest_since = time;
            }
        }
        else
        {
            calm_for = 0.0;
            push_for += dt;
            if (push_for > MAX_PUSH_TIME)
            {
                return "inconsistent"; // 重力标定错了
            }
            // 匀速了一阵以后，又沿原来的方向加速
            again_speed += ride.x[kalman_5d::A] * direction * dt;
            if (cruise_for > 1.5 && again_speed > std::max(0.4, 0.5 * peak_speed))
            {
                return "inconsistent";
            }
        }
        // 减速、平稳以后又变速。从爬行到停住也会再减一次，但是只差二三十厘米每秒
        if (rest_since > 0.0 && std::fabs(push_acc) > PUSH)
        {
            const Start next = search_start(0.25, params.start_rise, 5.0, true, rest_since);
            if (next.speed * direction > 0.0 || next.speed * direction < -MAX_PULSE)
            {
                return "inconsistent";
            }
        }
        // 停下来以后还没有收尾，又断了：电梯可能正好又开了
        if (rest_since > 0.0 && (dt > GAP || doubt_left > 0.0))
        {
            doubt_left = dt > GAP ? params.doubt_time : doubt_left - dt;
            if (is_speed_changed())
            {
                return "imu_gap";
            }
        }
        return "";
    }

    // 平稳了多久。已经平稳了一会儿以后，噪声让概率跳一下不算；真的又加减速的话，速度变化很快就会超限
    void update_quiet(const Sample& sample, bool near_stop)
    {
        const double acc = sample.z_acc - ride.x[kalman_5d::B];
        const double dt = std::min(sample.dt, GAP); // 断了的时间不能算作平稳
        quiet_speed += acc * dt;
        // 时间长了，零偏的误差也会累积
        const bool steady = std::fabs(quiet_speed) < std::max(STEADY_SPEED, PUSH * quiet_for);
        if (mu[ACC] < 0.5 && near_stop && steady)
        {
            quiet_for += dt;
            quiet_acc += std::min(sample.dt / 0.3, 1.0) * (acc - quiet_acc);
        }
        else
        {
            quiet_for = quiet_speed = quiet_acc = 0.0;
            quiet_since = time + sample.dt;
        }
    }

    // 有没有跟丢
    RideEvent check_ride(const Sample& sample, double baro_dt)
    {
        const double dt = sample.dt;
        const double height = ride.x[kalman_5d::H];
        const double speed = ride.x[kalman_5d::V];
        if (std::isfinite(sample.z_baro))
        {
            // 和气压差得比收尾时允许的还多一半，比如在运行的电梯里标定，把刹车当成了起步。不用等到停稳
            baro_start = std::isfinite(baro_start) ? baro_start : sample.z_baro - height;
            baro_offset += baro_dt / (0.5 + baro_dt) *
                           (sample.z_baro + params.baro_lag * speed - baro_start - height - baro_offset);
            const bool lost = std::fabs(baro_offset) > 1.5 * std::max(params.disagree_height, 0.2 * std::fabs(height));
            lost_for = lost ? lost_for + baro_dt : 0.0;
            if (lost_for > 1.0)
            {
                return reject("baro_disagree", true);
            }
        }
        // 断过，又没有气压计：一直看不到减速的话，也分不清是在匀速走，还是早就停了
        blind_for = gapped && !use_baro && !braked ? blind_for + dt : 0.0;
        if (blind_for > MAX_BLIND_TIME)
        {
            return reject("imu_gap", true);
        }
        slow_for = !use_baro && std::fabs(speed) < params.slow_speed ? slow_for + dt : 0.0;
        if (slow_for > params.slow_time)
        {
            return reject("too_slow", true); // 很可能其实停着，只是速度估计有残差
        }
        if (ride_time > params.max_ride_time)
        {
            return reject("timeout", true);
        }
        if (params.max_travel > 0.0 && std::fabs(height) > params.max_travel)
        {
            return reject("out_of_range", true);
        }
        return RideEvent::NONE;
    }

    // 乘梯段只用变加速模型。first 表示第一个样本，still 表示这时候肯定是静止的
    void step(Filter& filter, const Sample& sample, bool first, bool with_baro, bool still) const
    {
        using namespace kalman_5d;
        if (first)
        {
            filter = Filter();
            filter.x[B] = sample.bias;
            filter.p[V][V] = 1e-4;
            filter.p[A][A] = 1e-3;
            filter.p[B][B] = std::max(sample.bias_var, 1e-8);
            filter.p[D][D] = 1e4;
        }
        else
        {
            Mat f;
            Mat q;
            build_model(ACC, sample.dt, filter.x, f, q);
            predict(filter.x, filter.p, f, q);
            filter.baro_dt += sample.dt;
        }
        kalman_5d::update(filter.x, filter.p, row(A, B), sample.z_acc, sample.acc_var);
        if (with_baro && std::isfinite(sample.z_baro))
        {
            add_baro(filter, sample);
        }
        if (still)
        {
            kalman_5d::update(filter.x, filter.p, row(V), 0.0, 1e-6);
            kalman_5d::update(filter.x, filter.p, row(A), 0.0, 1e-4);
        }
    }

    // 快停稳的时候门随时会开，气压一下子跳十来帕，相当于 1 m。当成电梯在动的话，速度差零点几米每秒，高度跟着差几米。
    // 判断停没停还要靠气压，不能不看，只把每个读数的影响封顶；平均差了半米以上，就是气压自己跳了，偏置重新对准
    void add_baro(Filter& filter, const Sample& sample) const
    {
        using namespace kalman_5d;
        double z = sample.z_baro;
        bool jumped = false;
        if (sample.settling)
        {
            double y = 0.0;
            double s = 0.0;
            innovation(filter.x, filter.p, get_baro_row(), z, get_baro_var(), y, s);
            const double std = std::sqrt(get_baro_var());
            const double w = 1.0 - std::exp(-filter.baro_dt / JUMP_TIME);
            filter.baro_offset += w * (y - filter.baro_offset);
            jumped = std::fabs(filter.baro_offset) > std::max(JUMP_SIZE, 4.5 * std * std::sqrt(w / (2.0 - w)));
            if (jumped)
            {
                filter.x[D] += filter.baro_offset;
                for (int i = 0; i < N; ++i)
                {
                    filter.p[D][i] = filter.p[i][D] = -filter.p[H][i];
                }
                filter.p[D][D] = filter.p[H][H] + get_baro_var();
                filter.baro_offset = 0.0;
            }
            z -= y - std::clamp(y, -1.3 * std, 1.3 * std);
        }
        else
        {
            filter.baro_offset = 0.0;
        }
        filter.baro_dt = 0.0;
        if (!jumped)
        {
            kalman_5d::update(filter.x, filter.p, get_baro_row(), z, get_baro_var());
        }
    }

    // ---------- 收尾 ----------
    // 起步前、停稳后速度为 0，把整段重新滤一遍，终点的高度就是高度变化
    Filter refilter(bool with_baro) const
    {
        // 停稳的那一段从最后一次看到加减速以后算起。一直有人走动、轿厢在晃的话，至少用最后 0.5 s
        const double rest = std::max(quiet_since, std::min(pushed_time, time - 0.5)) + params.guard_time;
        Filter filter;
        for (size_t i = 0; i < samples.size(); ++i)
        {
            const double t = samples[i].time;
            step(filter, samples[i], i == 0, with_baro, t <= start_time - params.guard_time || t >= rest);
        }
        return filter;
    }

    // 没有数据时返回 NaN
    static double get_median(std::vector<double> values)
    {
        if (values.empty())
        {
            return std::numeric_limits<double>::quiet_NaN();
        }
        std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
        return values[values.size() / 2];
    }

    // creeping 表示收尾的时候，速度估计仍然明显不为 0
    RideEvent finish(bool creeping)
    {
        using namespace kalman_5d;
        result = RideResult();
        result.duration = ride_time;
        result.peak_speed = peak_speed;
        const Filter imu = refilter(false);
        result.height = result.height_imu = imu.x[H];
        result.height_std = std::sqrt(std::max(imu.p[H][H], 0.0));

        std::vector<double> after; // 停稳以后的气压高度
        for (const auto& sample : samples)
        {
            if (sample.time >= quiet_since + params.guard_time && std::isfinite(sample.z_baro))
            {
                after.push_back(sample.z_baro);
            }
        }
        const double height_baro = get_median(after) - baro_start;
        const bool with_baro = use_baro && std::isfinite(height_baro);
        if (with_baro)
        {
            // 途中的阵风、开门的跳变会被当成速度变了，放大成高度。合在一起算的跑到两者之外的话，多出来的那部分不可信
            const Filter both = refilter(true);
            result.height_baro = height_baro;
            result.height = std::clamp(both.x[H], std::min(result.height_imu, height_baro),
                                       std::max(result.height_imu, height_baro));
            result.height_std = std::hypot(std::sqrt(std::max(both.p[H][H], 0.0)), both.x[H] - result.height);
        }
        result.height_std = std::hypot(result.height_std, params.acc_scale_error * result.height_imu);
        result.direction = result.height >= 0.0 ? 1 : -1;

        riding = false;
        samples.clear();
        end_time = time;
        stop_time = quiet_since;
        just_ended = true;
        // 从静止重新开始。途中断过的话，在线滤波器的速度可能一直是错的，留着会被当成又开动了；之前的数据也清掉，
        // 里面最后那一段减速，看上去像是反方向的起步。零偏用重新滤波的，它在途中变了也看得出来
        restart_still(imu.x[B], imu.p[B][B]);
        history.clear();
        rest_before = true;

        // 只有 too_short 表示没有换楼层，其余的都是可能换了，但是算不准
        if (std::fabs(result.height_imu - result.height_baro) >
            std::max(params.disagree_height, 0.2 * std::fabs(result.height_imu)))
        {
            result.note = "baro_disagree";
        }
        else if (vague)
        {
            result.note = gapped ? "imu_gap" : "too_slow";
        }
        else if (std::fabs(result.height) < params.min_height)
        {
            // 停在两层之间是不可能的：算出来动了大半米以上，多半是还在慢慢走，被误当成停稳了
            // 没有气压计时更要小心，噪声引起的假起步刚好和真的起步连在一起，看上去像是走了几十厘米就停了
            const double moved = std::max(std::fabs(result.height_imu), std::fabs(result.height));
            result.note = creeping || moved > (with_baro ? 0.7 : 0.2) ? "too_slow" : "too_short";
        }
        return result.note.empty() ? RideEvent::FINISHED : RideEvent::REJECTED;
    }

    // recalibrate：一直停不下来，可能是重力标定错了，比如在运行的电梯里上电，重新标定
    RideEvent reject(const std::string& note, bool recalibrate = false)
    {
        result = RideResult();
        result.direction = direction;
        result.duration = ride_time;
        result.peak_speed = peak_speed;
        result.note = note;
        riding = false;
        samples.clear();
        if (recalibrate)
        {
            calibrated = false;
            calibrator.restart();
            forget();
            diff_var = 0.0;
        }
        return RideEvent::REJECTED;
    }

    RideEvent miss(const std::string& note)
    {
        result = RideResult();
        result.note = note;
        return RideEvent::MISSED;
    }

    Params params;
    double time = 0.0;
    RideResult result;

    // 重力和噪声
    GravityCalibrator calibrator;
    bool calibrated = false;
    double gravity = 9.80665;
    double noise_var = 0.0; // 静止时估计的
    double color = 1.0;     // 噪声前后相关的程度，见 gravity_calibrator.hpp
    double spread = 1.0;
    double calib_var = 0.0; // 量上面两个数时，噪声的方差
    double diff_var = 0.0;  // 用相邻两帧之差估计的
    double shake_var = 0.0; // 同样的办法，反应更快，用来发现过门槛的颠簸
    double shaken_time = -1e9;
    double last_acc = 0.0;
    bool chassis_still = true;

    // 气压
    std::array<double, 5> recent_pressures{};
    size_t pressure_count = 0;
    double reference_pressure = 0.0;
    double pa_per_meter = 12.0;
    double baro_age = 1e9;
    bool realign_baro = false;

    // IMM
    std::array<Vec, M> x{};
    std::array<Mat, M> p{};
    std::array<double, M> mu{};
    Vec fused{};
    double bias_var = 4e-4;

    // 没在乘梯时
    std::deque<Sample> history;
    bool rest_before = false; // history 的第一帧之前确定是静止的
    double push_acc = 0.0;    // 去掉零偏、平滑过的加速度 m/s^2
    double sure_for = 0.0;    // 只看加速度计就能肯定在动，已经多久了 s
    double end_time = -1e9;   // 上一趟什么时候报的停稳
    double stop_time = -1e9;  // 实际什么时候停住的
    bool just_ended = false;  // 刚报完停稳，留意有没有报早了
    double doubt_left = 0.0;  // 刚断过，还要留意多久 s
    double hint_speed = 0.0;  // 中断前后速度好像变了，但是不能肯定，变了多少 m/s
    double hint_for = 0.0;    // 从那以后过了多久 s
    double hint_moving = 0.0; // 滤波器也认为在往那个方向走，连续多久了 s

    // 这一趟
    bool riding = false;
    std::vector<Sample> samples;
    Filter ride;
    int direction = 0;
    int heading = 0; // 最近一次速度明显不为 0 时，往哪边走
    double start_time = 0.0;
    double ride_time = 0.0;
    double peak_speed = 0.0;
    bool use_baro = false;
    double baro_start = 0.0;   // 起步前的气压高度 m
    double baro_offset = 0.0;  // 气压高度平均比估计的高多少 m
    double lost_for = 0.0;     // 两者差得太多，持续多久了 s
    bool gapped = false;       // 断过，速度估计不可靠
    bool vague = false;        // 高度不能算数
    bool braked = false;       // 看到过减速
    double speed_before = 0.0; // 断之前的速度 m/s
    double gap_time = 0.0;
    double cruise_for = 0.0;  // 起步以后，没有加减速的时间加起来多久 s
    double calm_for = 0.0;    // 连续多久没有加减速 s
    double rest_since = 0.0;  // 减速以后什么时候平稳下来的，0 表示还没有
    double again_speed = 0.0; // 匀速以后又沿原来的方向加速了多少 m/s
    double push_for = 0.0;    // 连续加减速了多久 s
    double slow_for = 0.0;    // 没有气压计，又走得很慢，持续多久了 s
    double blind_for = 0.0;   // 没有气压计，又断过，一直没有看到减速，持续多久了 s
    double quiet_for = 0.0;   // 平稳了多久 s
    double quiet_since = 0.0;
    double quiet_speed = 0.0; // 平稳期间，加速度计积分出来的速度变化 m/s
    double quiet_acc = 0.0;   // 平稳期间，最近零点几秒的平均加速度 m/s^2
    double pushed_time = 0.0; // 最后一次看到它不是 0 是什么时候
};
} // namespace xju_elevator
