#include <gtest/gtest.h>

#include <functional>
#include <limits>
#include <random>

#include "xju_elevator/air_pressure.hpp"
#include "xju_elevator/frame_timer.hpp"
#include "xju_elevator/gravity_calibrator.hpp"

using namespace xju_elevator;

namespace
{
const double NONE = std::numeric_limits<double>::quiet_NaN();

// 给标定器 3 s 的数据，返回第一次有结论时的结果。acc(t) 是竖直加速度，pressure(t) 是气压
GravityCalibrator::Status calibrate(
    GravityCalibrator& calibrator, const std::function<double(double)>& acc,
    const std::function<double(double)>& pressure = [](double) { return NONE; })
{
    std::mt19937 random(3);
    std::normal_distribution<double> noise(0.0, 0.04);
    for (double t = 0.0; t < 3.0; t += 0.01)
    {
        const auto status = calibrator.update(acc(t) + noise(random), 0.01, true, pressure(t));
        if (status != GravityCalibrator::Status::RUNNING)
        {
            return status;
        }
    }
    return GravityCalibrator::Status::RUNNING;
}
} // namespace

// 每米差多少 Pa 跟着当地的气压变，给了固定值就用固定值
TEST(AirPressure, PaPerMeter)
{
    EXPECT_NEAR(get_pa_per_meter(0.0, 101325.0), 12.0, 0.05);
    EXPECT_NEAR(get_pa_per_meter(0.0, 81000.0), 9.6, 0.05); // 昆明
    EXPECT_NEAR(get_pa_per_meter(0.0, 65200.0), 7.7, 0.05); // 拉萨
    EXPECT_DOUBLE_EQ(get_pa_per_meter(11.8, 81000.0), 11.8);
    EXPECT_NEAR(get_pa_per_meter(0.0, 1013.25), 12.0, 0.05); // 单位错了，不能算出离谱的系数
}

// 按时间戳算，收到得早一点晚一点没有关系
TEST(FrameTimer, UseStamp)
{
    FrameTimer timer;
    EXPECT_DOUBLE_EQ(timer.get_dt(100.0, 100.01, 5.01, false), 0.0); // 第一帧
    EXPECT_NEAR(timer.get_dt(100.02, 100.07, 5.07, false), 0.02, 1e-9);
    EXPECT_NEAR(timer.get_dt(100.04, 100.071, 5.071, false), 0.02, 1e-9);
    EXPECT_NEAR(timer.get_dt(101.04, 101.05, 6.05, false), 1.0, 1e-9); // 断了 1 s
    EXPECT_LE(timer.get_dt(101.03, 101.07, 6.07, false), 0.0);         // 次序乱了
}

// 电脑对时，系统时间往前、往回跳：两帧之间实际隔了多久就是多久
TEST(FrameTimer, ClockJumps)
{
    for (const double jump : {-3600.0, -1.0, 2.0, 3600.0})
    {
        for (const double gap : {0.02, 1.0})
        {
            FrameTimer timer;
            timer.get_dt(100.0, 100.0, 5.0, false);
            EXPECT_NEAR(timer.get_dt(100.0 + gap + jump, 100.0 + gap + jump, 5.0 + gap, false), gap, 1e-9);
            const double time = 100.0 + gap + jump;
            EXPECT_NEAR(timer.get_dt(time + 0.02, time + 0.02, 5.02 + gap, false), 0.02, 1e-9);
        }
    }
    // 时间戳是跳之前打的，跳之后才收到
    FrameTimer timer;
    timer.get_dt(100.0, 100.0, 5.0, false);
    EXPECT_NEAR(timer.get_dt(100.02, 160.03, 5.03, false), 0.02, 1e-9);
}

// 仿真时间和真实时间快慢不同，不能拿来比。仿真重新开始时当作断了一阵
TEST(FrameTimer, Simulation)
{
    FrameTimer timer;
    timer.get_dt(100.0, 100.0, 5.0, true);
    EXPECT_NEAR(timer.get_dt(100.02, 100.02, 5.08, true), 0.02, 1e-9);
    EXPECT_NEAR(timer.get_dt(101.0, 101.0, 5.1, true), 0.98, 1e-9);
    EXPECT_NEAR(timer.get_dt(0.02, 0.02, 7.1, true), 2.0, 1e-9);
    EXPECT_NEAR(timer.get_dt(0.04, 0.04, 7.12, true), 0.02, 1e-9);
}

TEST(GravityCalibrator, AtRest)
{
    GravityCalibrator calibrator;
    const auto status = calibrate(calibrator, [](double) { return 9.79; }, [](double) { return 101325.0; });
    EXPECT_EQ(status, GravityCalibrator::Status::DONE);
    EXPECT_NEAR(calibrator.get_gravity(), 9.79, 0.02);
    EXPECT_NEAR(calibrator.get_noise(), 0.04, 0.02);
}

// 单位是 g、重力被去掉了、z 轴朝下，都不能当成重力
TEST(GravityCalibrator, NotGravity)
{
    for (const double value : {1.0, 0.0, -9.8})
    {
        GravityCalibrator calibrator;
        const auto status = calibrate(calibrator, [value](double) { return value; });
        EXPECT_EQ(status, GravityCalibrator::Status::REJECTED) << value;
    }
}

// 在开着的电梯里标定，都要作废
TEST(GravityCalibrator, LiftMoves)
{
    // 正在起步，加速度前后不一样
    GravityCalibrator starting;
    auto status = calibrate(starting, [](double t) { return t > 1.2 ? 10.5 : 9.8; });
    EXPECT_EQ(status, GravityCalibrator::Status::REJECTED);
    // 匀速的时候加速度看不出来，气压知道
    GravityCalibrator cruising;
    status = calibrate(cruising, [](double) { return 9.8; }, [](double t) { return 101325.0 - 12.0 * t; });
    EXPECT_EQ(status, GravityCalibrator::Status::REJECTED);
    // 整个窗口都在平稳加速，只有和以前的重力比才知道
    GravityCalibrator accelerating;
    accelerating.trust(9.8);
    status = calibrate(accelerating, [](double) { return 10.2; });
    EXPECT_EQ(status, GravityCalibrator::Status::REJECTED);
}
