#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <limits>
#include <string>
#include <vector>

#include "xju_elevator/kalman_5d.hpp"

namespace xju_elevator
{
// 一趟乘梯的结果
struct RideResult
{
    int direction = 0;          // 1 上行，-1 下行
    double duration = 0.0;      // s
    double peak_speed = 0.0;    // m/s
    double height = 0.0;        // 高度变化 m
    double height_std = std::numeric_limits<double>::infinity();
    double height_imu = std::numeric_limits<double>::quiet_NaN();     // 只用 IMU 算的
    double height_baro = std::numeric_limits<double>::quiet_NaN();    // 只用气压计算的
    std::string note;           // 不可信时的原因，空的表示可信
};

enum class RideEvent
{
    NONE,
    STARTED,
    FINISHED,
    REJECTED
};

/*
    用 IMU 判断电梯的升降，交互多模型（IMM），气压计有数据时一起用
    ---三个运动模型一直并行滤波，每帧给出各自的概率：静止、变加速、匀速
       匀速不能直接变成静止，所以有人在轿厢里跳、开门时气压突变，都不容易被当成停梯
    ---起步：静止概率很低，而且速度够大。停稳：不再加减速，而且速度回到接近 0，持续 quiet_time
    ---停稳以后把整段数据重新滤一遍，起步前和停稳后的速度为 0 当作量测，得到高度变化和它的标准差
    ---算法来自 elevator_floor_switch v0.2 的 ImmElevatorDetector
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
        double calib_time = 2.0;           // 上电以后静止多久用来标定重力 s
        double min_speed = 0.25;           // 最高速度比它小，是误触发 m/s
        double min_height = 1.5;           // 高度变化比它小，是误触发 m
        double max_ride_time = 180.0;      // s
        double max_dt = 0.2;               // IMU 两帧间隔超过它，算丢数据 s
        double pa_per_meter = 12.0;        // 每升高 1 m 气压下降多少 Pa
        double baro_timeout = 1.0;         // s

        // 传感器噪声
        double acc_noise = 0.08;           // 单帧加速度的标准差 m/s^2
        double baro_noise = 3.0;           // 单次气压的标准差 Pa
        double bias_walk = 0.0005;         // 加速度零偏随机游走 m/s^2/sqrt(s)
        double baro_walk = 0.01;           // 气压高度偏置随机游走 m/sqrt(s)
        double noise_adapt_time = 20.0;    // 静止时在线估计实际噪声的时间常数 s
        double noise_diff_time = 1.0;      // 用相邻两帧之差估计噪声的时间常数 s

        // 运动模型
        double jerk_noise = 2.0;           // 变加速模型的加加速度强度
        double cruise_noise = 0.03;        // 匀速模型的速度扰动强度
        double still_noise = 0.003;        // 静止模型每帧的速度扰动 m/s
        double vibration = 0.03;           // 静止、匀速时残余的振动 m/s^2

        // 各阶段平均停留多久，用来算模型之间的转移概率 s
        double still_dwell = 30.0;
        double acc_dwell = 1.5;
        double cruise_dwell = 4.0;
        double acc_to_still = 0.5;         // 变加速结束后直接停下的比例，其余进入匀速
        double min_prob = 1e-6;            // 模型概率的下限，防止锁死

        // 判定
        double start_still_prob = 0.1;     // 静止概率低于它，而且
        double start_speed = 0.15;         // 速度超过它，是起步 m/s
        double quiet_acc_prob = 0.1;       // 变加速概率低于它，是没有在加减速
        double stop_speed = 0.15;          // 停稳的速度门限 m/s
        double stop_speed_ratio = 0.25;    // 或者低于最高速度的这个比例
        double quiet_time = 0.5;           // 停稳的条件要持续多久 s
        double guard_time = 0.15;          // 零速区间离运动段留多少间隔 s
        double pre_time = 1.0;             // 重新滤波时保留起步前多久的数据 s
        double baro_gate = 3.0;            // 气压新息的门限，几倍标准差
        double baro_reject_ratio = 0.3;    // 平时气压被拒的比例超过它就重新对准
        double disagree_height = 2.0;      // IMU 和气压计的高度差超过它（或 20%），是对不上 m
    };

    ImmRideDetector()
    {
        init_filter();
    }

    explicit ImmRideDetector(const Params& params): params(params)
    {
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

    double get_acceleration() const
    {
        return fused[kalman_5d::A];
    }

    const std::array<double, M>& get_probabilities() const
    {
        return mu;
    }

    const RideResult& get_result() const
    {
        return result;
    }

    /*
        每来一帧 IMU 调用一次
        ---vertical_acc：竖直方向的加速度，包含重力，静止时约 9.8
        ---stationary：底盘没有动。armed：允许触发，一般是在轿厢里而且底盘没有动
        ---pressure：这一帧新到的气压，没有就给 NaN。同一个读数不要重复给，否则会被当成好几次独立的测量
    */
    RideEvent update(double vertical_acc, double dt, bool stationary, bool armed,
                     double pressure = std::numeric_limits<double>::quiet_NaN())
    {
        if (!(dt > 0.0))
        {
            return RideEvent::NONE;
        }
        if (dt > params.max_dt)
        {
            history.clear();
            has_last_acc = false;
            return riding ? reject("imu_gap") : RideEvent::NONE;
        }
        time += dt;

        const double z_baro = get_baro_height(pressure, dt);
        if (!calibrated)
        {
            calibrate(vertical_acc, dt, stationary);
            return RideEvent::NONE;
        }

        // 相邻两帧之差的方差约等于噪声方差的 2 倍，乘梯中也能跟踪
        const double z_acc = vertical_acc - gravity;
        if (has_last_acc)
        {
            const double diff = z_acc - last_acc;
            diff_var += std::min(dt / params.noise_diff_time, 1.0) * (0.5 * diff * diff - diff_var);
        }
        last_acc = z_acc;
        has_last_acc = true;

        update_models(dt, z_acc, z_baro);
        if (stationary && !riding && mu[STILL] > 0.9)
        {
            const double error = z_acc - fused[kalman_5d::B];
            noise_var += dt / params.noise_adapt_time * (error * error - noise_var);
        }

        Sample sample{time, dt, z_acc, z_baro, armed, mu[STILL], fused[kalman_5d::B], bias_var};
        history.push_back(sample);
        while (history.front().time < time - std::max(3.0, params.pre_time + 2.0))
        {
            history.pop_front();
        }
        return riding ? update_ride(sample) : try_start();
    }

    // 别的办法知道电梯已经停了 quiet 秒，按现有的数据给出结果
    void finish_now(double quiet)
    {
        if (riding)
        {
            stop_time = time - quiet;
            finish();
        }
    }

    // 放弃当前这一趟，比如气压计已经给出了结果
    void cancel()
    {
        riding = false;
        samples.clear();
        history.clear();
    }

private:
    using Vec = kalman_5d::Vec;
    using Mat = kalman_5d::Mat;

    struct Sample
    {
        double time;
        double dt;
        double z_acc;
        double z_baro;
        bool armed;
        double still_prob;
        double bias;
        double bias_var;
    };

    struct Filter
    {
        Vec x{};
        Mat p{};
    };

    // 气压换算成相对高度，没有新读数时返回 NaN
    double get_baro_height(double pressure, double dt)
    {
        if (!std::isfinite(pressure))
        {
            baro_age += dt;
            return std::numeric_limits<double>::quiet_NaN();
        }
        if (!has_baro)
        {
            baro_start = pressure;
            has_baro = true;
        }
        // 断了一阵又恢复，重新对准偏置
        realign_baro = realign_baro || baro_age > params.baro_timeout;
        baro_age = 0.0;
        return (baro_start - pressure) / params.pa_per_meter;
    }

    void calibrate(double vertical_acc, double dt, bool stationary)
    {
        if (!stationary)
        {
            calib_time = calib_sum = calib_square_sum = 0.0;
            return;
        }
        calib_time += dt;
        calib_sum += vertical_acc * dt;
        calib_square_sum += vertical_acc * vertical_acc * dt;
        if (calib_time >= params.calib_time)
        {
            gravity = calib_sum / calib_time;
            noise_var = std::max(calib_square_sum / calib_time - gravity * gravity, 0.0);
            init_filter();
            calibrated = true;
        }
    }

    // ---------- 模型 ----------
    void build_model(int model, double dt, Mat& f, Mat& q) const
    {
        using namespace kalman_5d;
        f = identity();
        q = Mat{};
        q[B][B] = params.bias_walk * params.bias_walk * dt;
        q[D][D] = params.baro_walk * params.baro_walk * dt;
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

    // 加速度的方差取标称值和在线估计里较大的
    double get_acc_var() const
    {
        return std::max({params.acc_noise * params.acc_noise, noise_var, diff_var});
    }

    double get_baro_var() const
    {
        const double std = params.baro_noise / params.pa_per_meter;
        return std * std;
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
            p[j][D][D] = 1e4;    // 偏置未知，由第一次气压定下来
        }
        mu = {0.98, 0.01, 0.01};
        fused = Vec{};
        bias_var = 4e-4;
        baro_reject = 0.0;
        realign_baro = false;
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
        for (int j = 0; j < M; ++j)
        {
            Mat f;
            Mat q;
            build_model(j, dt, f, q);
            predict(x0[j], p0[j], f, q);
            likelihood[j] = kalman_5d::update(x0[j], p0[j], row(A, B), z_acc, get_acc_var());
        }

        // 气压：用先验概率最大的模型检验，通过了所有模型都用
        if (std::isfinite(z_baro))
        {
            if (realign_baro)
            {
                for (int j = 0; j < M; ++j)
                {
                    align_baro(x0[j], p0[j], z_baro);
                }
                realign_baro = false;
            }
            const int best = static_cast<int>(std::max_element(prior.begin(), prior.end()) - prior.begin());
            double y = 0.0;
            double s = 1.0;
            innovation(x0[best], p0[best], row(H, D), z_baro, get_baro_var(), y, s);
            const bool pass = y * y <= params.baro_gate * params.baro_gate * s;
            baro_reject += 0.1 * ((pass ? 0.0 : 1.0) - baro_reject);
            if (!riding && baro_reject > params.baro_reject_ratio)
            {
                // 平时气压整体跳变（开门、空调），不是电梯在动
                for (int j = 0; j < M; ++j)
                {
                    align_baro(x0[j], p0[j], z_baro);
                }
                baro_reject = 0.0;
            }
            else if (pass)
            {
                for (int j = 0; j < M; ++j)
                {
                    likelihood[j] += kalman_5d::update(x0[j], p0[j], row(H, D), z_baro, get_baro_var());
                }
            }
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
            mu[j] = std::max(std::exp(log_prob[j] - max_log), params.min_prob);
            sum += mu[j];
        }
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

    // ---------- 起步 ----------
    RideEvent try_start()
    {
        const double moving = mu[ACC] + mu[CRUISE];
        const double speed = (mu[ACC] * x[ACC][kalman_5d::V] + mu[CRUISE] * x[CRUISE][kalman_5d::V]) / moving;
        if (!history.back().armed || mu[STILL] >= params.start_still_prob || std::fabs(speed) <= params.start_speed)
        {
            return RideEvent::NONE;
        }
        // 往回找最后一个还像是静止的时刻，作为起步时刻
        double onset = history.front().time;
        for (auto it = history.rbegin(); it != history.rend(); ++it)
        {
            if (it->still_prob >= 0.5)
            {
                onset = it->time;
                break;
            }
        }
        samples.clear();
        for (const auto& sample : history)
        {
            if (sample.time >= onset && !sample.armed)
            {
                return RideEvent::NONE;    // 起步时机器人还没有停好
            }
            if (sample.time >= onset - params.pre_time)
            {
                samples.push_back(sample);
            }
        }
        // 只用加速度再算一遍，防止气压跳变冒充起步
        start_time = onset;
        Filter check;
        for (size_t i = 0; i < samples.size(); ++i)
        {
            step(check, samples[i], i == 0, false, samples[i].time <= onset - params.guard_time);
        }
        if (std::fabs(check.x[kalman_5d::V]) <= params.start_speed || check.x[kalman_5d::V] * speed < 0.0)
        {
            return RideEvent::NONE;
        }

        direction = speed > 0.0 ? 1 : -1;
        use_baro = std::any_of(samples.begin(), samples.end(), [&](const Sample& s)
                               { return s.time <= onset - params.guard_time && std::isfinite(s.z_baro); });
        for (size_t i = 0; i < samples.size(); ++i)
        {
            step(ride, samples[i], i == 0, use_baro, samples[i].time <= onset - params.guard_time);
        }
        peak_speed = std::fabs(ride.x[kalman_5d::V]);
        quiet_time = 0.0;
        riding = true;
        return RideEvent::STARTED;
    }

    // ---------- 乘梯中 ----------
    RideEvent update_ride(const Sample& sample)
    {
        samples.push_back(sample);
        step(ride, sample, false, use_baro, false);
        const double speed = std::fabs(ride.x[kalman_5d::V]);
        peak_speed = std::max(peak_speed, speed);
        if (mu[ACC] < params.quiet_acc_prob &&
            speed < std::max(params.stop_speed, params.stop_speed_ratio * peak_speed))
        {
            if (quiet_time == 0.0)
            {
                stop_time = time;
            }
            quiet_time += sample.dt;
        }
        else
        {
            quiet_time = 0.0;
        }
        if (quiet_time >= params.quiet_time)
        {
            return finish();
        }
        return time - start_time > params.max_ride_time ? reject("timeout") : RideEvent::NONE;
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
            build_model(ACC, sample.dt, f, q);
            predict(filter.x, filter.p, f, q);
        }
        kalman_5d::update(filter.x, filter.p, row(A, B), sample.z_acc, get_acc_var());
        if (with_baro && std::isfinite(sample.z_baro))
        {
            double y = 0.0;
            double s = 1.0;
            innovation(filter.x, filter.p, row(H, D), sample.z_baro, get_baro_var(), y, s);
            if (y * y <= params.baro_gate * params.baro_gate * s)
            {
                kalman_5d::update(filter.x, filter.p, row(H, D), sample.z_baro, get_baro_var());
            }
        }
        if (still)
        {
            kalman_5d::update(filter.x, filter.p, row(V), 0.0, 1e-6);
            kalman_5d::update(filter.x, filter.p, row(A), 0.0, 1e-4);
        }
    }

    // 起步前、停稳后速度为 0，把整段重新滤一遍，终点的高度就是高度变化
    void refilter(bool with_baro, double& height, double& std) const
    {
        Filter filter;
        for (size_t i = 0; i < samples.size(); ++i)
        {
            const double t = samples[i].time;
            step(filter, samples[i], i == 0, with_baro,
                 t <= start_time - params.guard_time || t >= stop_time + params.guard_time);
        }
        height = filter.x[kalman_5d::H];
        std = std::sqrt(std::max(filter.p[kalman_5d::H][kalman_5d::H], 0.0));
    }

    static double get_median(std::vector<double> values)
    {
        std::nth_element(values.begin(), values.begin() + values.size() / 2, values.end());
        return values[values.size() / 2];
    }

    RideEvent finish()
    {
        result = RideResult();
        result.duration = time - start_time;
        result.peak_speed = peak_speed;
        refilter(false, result.height_imu, result.height_std);
        result.height = result.height_imu;

        std::vector<double> before;
        std::vector<double> after;
        for (const auto& sample : samples)
        {
            if (std::isfinite(sample.z_baro) && sample.time <= start_time - params.guard_time)
            {
                before.push_back(sample.z_baro);
            }
            if (std::isfinite(sample.z_baro) && sample.time >= stop_time + params.guard_time)
            {
                after.push_back(sample.z_baro);
            }
        }
        const bool with_baro = use_baro && !before.empty() && !after.empty() && baro_age < params.baro_timeout;
        if (with_baro)
        {
            result.height_baro = get_median(after) - get_median(before);
            refilter(true, result.height, result.height_std);
        }
        result.direction = result.height >= 0.0 ? 1 : -1;
        riding = false;
        samples.clear();

        if (peak_speed < params.min_speed)
        {
            result.note = "too_slow";
        }
        else if (with_baro && std::fabs(result.height_imu - result.height_baro) >
                                  std::max(params.disagree_height, 0.2 * std::fabs(result.height_imu)))
        {
            result.note = "baro_disagree";
        }
        else if (std::fabs(result.height) < params.min_height)
        {
            result.note = "too_short";
        }
        return result.note.empty() ? RideEvent::FINISHED : RideEvent::REJECTED;
    }

    RideEvent reject(const std::string& note)
    {
        result = RideResult();
        result.direction = direction;
        result.duration = time - start_time;
        result.peak_speed = peak_speed;
        result.note = note;
        riding = false;
        samples.clear();
        return RideEvent::REJECTED;
    }

    Params params;
    double time = 0.0;
    RideResult result;

    // 标定
    bool calibrated = false;
    double gravity = 9.80665;
    double calib_time = 0.0;
    double calib_sum = 0.0;
    double calib_square_sum = 0.0;
    double noise_var = 0.0;
    double diff_var = 0.0;
    double last_acc = 0.0;
    bool has_last_acc = false;

    // 气压
    bool has_baro = false;
    double baro_start = 0.0;
    double baro_age = 1e9;
    double baro_reject = 0.0;
    bool realign_baro = false;

    // IMM
    std::array<Vec, M> x{};
    std::array<Mat, M> p{};
    std::array<double, M> mu{};
    Vec fused{};
    double bias_var = 4e-4;

    // 这一趟
    bool riding = false;
    int direction = 0;
    std::deque<Sample> history;
    std::vector<Sample> samples;
    Filter ride;
    bool use_baro = false;
    double start_time = 0.0;
    double stop_time = 0.0;
    double peak_speed = 0.0;
    double quiet_time = 0.0;
};
} // namespace xju_elevator
