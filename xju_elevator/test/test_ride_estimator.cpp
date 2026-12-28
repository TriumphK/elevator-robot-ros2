#include <gtest/gtest.h>
#include "ride_simulator.hpp"

using namespace xju_elevator;

namespace
{
const int RIDING = static_cast<int>(RideEstimator::State::RIDING);

void expect_ride(const RideSimulator& s, unsigned int count, double height, double tolerance)
{
    EXPECT_EQ(s.estimator.get_ride_count(), count);
    EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
    EXPECT_EQ(s.estimator.get_result().note, "");
    EXPECT_NEAR(s.estimator.get_result().height, height, tolerance);
}
} // namespace

// 两个传感器都正常，连续坐三趟
TEST(RideEstimator, BothSensors)
{
    RideSimulator s;
    s.wait(12.0);
    EXPECT_EQ(s.estimator.get_source(), "imu+barometer");
    s.ride(8.1);
    s.wait(10.0);
    expect_ride(s, 1, 8.1, 0.3);
    s.ride(-3.6);
    s.wait(10.0);
    expect_ride(s, 2, -3.6, 0.3);
    s.ride(-4.5);
    s.wait(10.0);
    expect_ride(s, 3, -4.5, 0.3);
}

// 停稳后 1.5 s 以内就要知道停了
TEST(RideEstimator, Latency)
{
    RideSimulator s;
    s.wait(12.0);
    s.ride(4.5);
    s.wait(1.5);
    expect_ride(s, 1, 4.5, 0.3);
}

TEST(RideEstimator, OnlyImu)
{
    RideSimulator s;
    s.fail_baro();
    s.wait(12.0);
    EXPECT_EQ(s.estimator.get_source(), "imu");
    s.ride(8.1);
    s.wait(10.0);
    expect_ride(s, 1, 8.1, 0.6);
}

TEST(RideEstimator, OnlyBarometer)
{
    RideSimulator s;
    s.fail_imu();
    s.wait(12.0);
    EXPECT_EQ(s.estimator.get_source(), "barometer");
    s.ride(3.6);
    s.wait(4.0);
    expect_ride(s, 1, 3.6, 0.5);
    s.wait(6.0);
    s.ride(-8.1);
    s.wait(10.0);
    expect_ride(s, 2, -8.1, 0.5);
}

// 只有气压计时，开门让气压又变了 8 Pa，要等好几秒才稳定。看到门开了就不用等
TEST(RideEstimator, DoorOpensAfterStop)
{
    for (const bool see_door : {false, true})
    {
        RideSimulator s;
        s.fail_imu();
        s.wait(12.0);
        s.ride(-7.2);
        const double stop = s.time;
        double known = 0.0;
        s.on_step = [&](double time)
        {
            s.drift = -8.0 * std::clamp((time - stop - 0.5) / 4.0, 0.0, 1.0);
            s.set_door(see_door && time - stop > 2.0, false);
            known = known == 0.0 && s.estimator.get_ride_count() == 1 ? time - stop : known;
        };
        s.wait(12.0);
        expect_ride(s, 1, -7.2, 0.9);
        EXPECT_GT(known, see_door ? 1.9 : 4.0);
        EXPECT_LT(known, see_door ? 2.3 : 8.0);
    }
}

// 走到一半，玻璃门被看成开着：不能说停了
TEST(RideEstimator, DoorLooksOpenDuringRide)
{
    RideSimulator s;
    s.fail_imu();
    s.wait(12.0);
    double start = s.time;
    s.set_door(false, true);
    s.on_step = [&](double time)
    {
        s.set_door(time - start > 4.0 && time - start < 11.0, false);
        EXPECT_TRUE(time - start < 4.0 || time - start > 11.0 ||
                    s.estimator.get_state() == RideEstimator::State::RIDING);
    };
    s.ride(12.0);
    s.wait(10.0);
    expect_ride(s, 1, 12.0, 0.6);
}

// 坐到一半 IMU 坏了，不管坏在加速、匀速还是减速段，气压计都要接上
TEST(RideEstimator, ImuFailsDuringRide)
{
    for (double when = 0.3; when < 9.0; when += 0.7)
    {
        RideSimulator s;
        s.wait(12.0);
        const double start = s.time;
        s.on_step = [&s, start, when](double t)
        {
            if (s.imu_alive && t > start + when)
            {
                s.fail_imu();
            }
        };
        s.ride(8.1);
        s.wait(10.0);
        SCOPED_TRACE(when);
        expect_ride(s, 1, 8.1, 0.6);
    }
}

TEST(RideEstimator, BarometerFailsDuringRide)
{
    for (double when = 0.3; when < 9.0; when += 0.7)
    {
        RideSimulator s;
        s.wait(12.0);
        const double start = s.time;
        s.on_step = [&s, start, when](double t)
        {
            if (s.baro_alive && t > start + when)
            {
                s.fail_baro();
            }
        };
        s.ride(-8.1);
        s.wait(10.0);
        SCOPED_TRACE(when);
        expect_ride(s, 1, -8.1, 0.6);
    }
}

// 都坏了：判断不了；坐到一半坏的，要报告这一趟不可信
TEST(RideEstimator, BothFail)
{
    RideSimulator s;
    s.wait(12.0);
    const double start = s.time;
    s.on_step = [&s, start](double t)
    {
        if (s.imu_alive && t > start + 3.0)
        {
            s.fail_imu();
            s.fail_baro();
        }
    };
    s.ride(8.1);
    s.wait(5.0);
    EXPECT_EQ(s.estimator.get_state(), RideEstimator::State::UNKNOWN);
    EXPECT_EQ(s.estimator.get_source(), "none");
    EXPECT_EQ(s.estimator.get_ride_count(), 1U);
    EXPECT_NE(s.estimator.get_result().note, "");
}

// 车还在轿厢里转身，电梯就走了：IMU 不算数，由气压计补上
// IMU 先坏，过一会儿气压计也坏了，不管什么时候坏，这一趟都不能漏掉
TEST(RideEstimator, FailOneAfterAnother)
{
    for (double when = 1.0; when < 6.0; when += 0.5)
    {
        for (const double gap : {0.0, 0.3, 1.0})
        {
            RideSimulator s;
            s.wait(12.0);
            const double start = s.time;
            s.on_step = [&s, start, when, gap](double t)
            {
                if (s.imu_alive && t > start + when)
                {
                    s.fail_imu();
                }
                if (s.baro_alive && t > start + when + gap)
                {
                    s.fail_baro();
                }
            };
            s.ride(-8.1);
            s.wait(10.0);
            SCOPED_TRACE(when);
            EXPECT_EQ(s.estimator.get_ride_count(), 1U) << gap;
            EXPECT_NE(s.estimator.get_result().note, "") << gap;
            EXPECT_EQ(s.estimator.get_state(), RideEstimator::State::UNKNOWN);
        }
    }
}

// 只是晃了一下 IMU 就坏了，气压没有变，过几秒就知道没有动
TEST(RideEstimator, FalseStartThenImuFails)
{
    RideSimulator s;
    s.wait(12.0);
    const double start = s.time;
    s.on_step = [&s, start](double t)
    {
        if (s.imu_alive && t > start + 1.2)
        {
            s.fail_imu();
        }
    };
    s.wait(8.0);
    EXPECT_EQ(s.estimator.get_state(), RideEstimator::State::STILL);
    EXPECT_EQ(s.estimator.get_ride_count(), 0U);
}

TEST(RideEstimator, RobotMoving)
{
    RideSimulator s;
    s.wait(12.0);
    s.stationary = false;
    s.ride(4.5);
    s.wait(5.0);
    s.stationary = true;
    s.wait(5.0);
    expect_ride(s, 1, 4.5, 0.5);
}

/*
    刚转过去对着按钮，电梯就走了：起步时小车还在动，IMU 没有算起，会把停下来时的减速当成反方向的起步
    ---门转过去 3 s 以后就看不到了，停稳以后转回来又看到它开着
    ---气压计正常时要算得对；气压计坏了，也不能一直以为在动，要么说这一趟不可信，要么根本没有说动过
*/
TEST(RideEstimator, MissTheStart)
{
    for (const bool has_baro : {true, false})
    {
        for (const double distance : {-8.1, 3.6})
        {
            for (double still = 0.0; still < 5.0; still += 0.5)
            {
                RideSimulator s;
                if (!has_baro)
                {
                    s.fail_baro();
                }
                s.wait(12.0);
                s.set_door(false, true);
                const double start = s.time + 4.0;
                double stop = 1e9;
                s.on_step = [&](double time)
                {
                    s.stationary = time < start - 3.5 || time > start + still + 0.5;
                    s.set_door(time < start - 0.5 || time > stop + 5.0, false);
                };
                s.wait(4.0);
                s.ride(distance);
                stop = s.time;
                s.wait(8.0);
                SCOPED_TRACE(still);
                if (has_baro)
                {
                    expect_ride(s, 1, distance, 0.6);
                    continue;
                }
                EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
                EXPECT_LE(s.estimator.get_ride_count(), 1U);
                EXPECT_TRUE(s.estimator.get_ride_count() == 0U || s.estimator.get_result().note == "door_open" ||
                            std::fabs(s.estimator.get_result().height - distance) < 0.6);
            }
        }
    }
}

// 电梯没有动，IMU 自己以为加速了一下又没有减速：气压一直没有变，过几秒就知道是假的
TEST(RideEstimator, ImuGlitch)
{
    for (const double acc : {-1.0, -0.5, 0.5, 1.0})
    {
        for (const double duration : {0.5, 1.4, 2.0})
        {
            RideSimulator s;
            s.wait(12.0);
            const double start = s.time;
            s.on_step = [&](double time) { s.imu_bias = 0.05 + (time - start < duration ? acc : 0.0); };
            s.wait(10.0);
            SCOPED_TRACE(acc * duration);
            EXPECT_EQ(s.estimator.get_state(), RideEstimator::State::STILL);
            EXPECT_EQ(s.estimator.get_ride_count(), 0U);
        }
    }
}

// 减速时被人推了一下，IMU 算出来的速度回不到 0：气压不变了，过几秒就知道停了
TEST(RideEstimator, MissTheStop)
{
    for (const double push : {-0.7, -0.4, 0.4, 0.7})
    {
        RideSimulator s;
        s.wait(12.0);
        const double start = s.time;
        s.on_step = [&](double time) { s.imu_bias = 0.05 + (time - start > 8.5 && time - start < 9.9 ? push : 0.0); };
        s.ride(8.1);
        s.wait(8.0);
        SCOPED_TRACE(push);
        EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
        EXPECT_EQ(s.estimator.get_ride_count(), 1U);
        const RideResult& r = s.estimator.get_result();
        EXPECT_NEAR(r.note.empty() ? r.height : r.height_baro, 8.1, 0.6);
    }
}

// 开关门、空调让气压跳了 20 Pa，相当于 1.7 m，电梯没有动
TEST(RideEstimator, PressureJump)
{
    RideSimulator s;
    s.wait(12.0);
    s.drift = -20.0;
    s.wait(10.0);
    s.drift = 0.0;
    s.wait(10.0);
    EXPECT_EQ(s.estimator.get_ride_count(), 0U);
    EXPECT_LT(s.max_state, RIDING);
}

// 天气变化：半小时变 200 Pa
TEST(RideEstimator, SlowDrift)
{
    RideSimulator s;
    s.drift_rate = 0.11;
    s.wait(300.0);
    EXPECT_LT(s.max_state, RIDING);
    s.ride(4.5);
    s.wait(10.0);
    expect_ride(s, 1, 4.5, 0.5);
}

// 乘梯时气压计漂移得很厉害，和 IMU 对不上：两个高度都给出来，标记为不可信
TEST(RideEstimator, Disagree)
{
    RideSimulator s;
    s.wait(12.0);
    s.drift_rate = 5.0;
    s.ride(8.1);
    s.drift_rate = 0.0;
    s.wait(10.0);
    EXPECT_EQ(s.estimator.get_ride_count(), 1U);
    EXPECT_EQ(s.estimator.get_result().note, "baro_disagree");
    EXPECT_NEAR(s.estimator.get_result().height_imu, 8.1, 0.6);
    EXPECT_LT(s.estimator.get_result().height_baro, 5.5);
}

// 电梯停了以后气压计还在漂：不能以为电梯一直在走，也不能在车出门时以为又开动了
TEST(RideEstimator, KeepDrifting)
{
    for (const double rate : {-8.0, -5.0, -2.5, 2.5, 5.0, 8.0})
    {
        RideSimulator s;
        s.wait(12.0);
        s.drift_rate = rate;
        s.ride(-8.1);
        s.wait(4.0);
        SCOPED_TRACE(rate);
        EXPECT_EQ(s.estimator.get_ride_count(), 1U);
        EXPECT_NEAR(s.estimator.get_result().height_imu, -8.1, 0.6);
        s.wait(20.0);
        s.stationary = false; // 车开出去
        s.wait(20.0);
        EXPECT_EQ(s.estimator.get_ride_count(), 1U);
        EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
        EXPECT_EQ(s.estimator.get_source(), "imu");
        // 不漂了，过一会儿重新启用
        s.stationary = true;
        s.drift_rate = 0.0;
        s.wait(20.0);
        EXPECT_EQ(s.estimator.get_source(), "imu+barometer");
        s.ride(4.5);
        s.wait(10.0);
        EXPECT_EQ(s.estimator.get_ride_count(), 2U);
        EXPECT_NEAR(s.estimator.get_result().height, 4.5, 0.4);
    }
}

// 有人在轿厢里跳：加速度很大，但是上下抵消
TEST(RideEstimator, Jump)
{
    RideSimulator s;
    s.wait(12.0);
    for (int i = 0; i < 5; ++i)
    {
        s.run(0.4, [](double t) { return t < 0.1 ? 3.0 : t < 0.3 ? 0.0 : -3.0; });
        s.run(0.4, [](double t) { return t < 0.1 ? -3.0 : t < 0.3 ? 0.0 : 3.0; });
        s.velocity = 0.0;
        s.height = 0.0;
        s.wait(1.0);
    }
    s.wait(5.0);
    EXPECT_EQ(s.estimator.get_ride_count(), 0U);
}

// 没有在轿厢里就不算乘梯，比如坐在货车上过坎
TEST(RideEstimator, OutsideCabin)
{
    RideSimulator s;
    s.in_cabin = false;
    s.wait(12.0);
    s.ride(4.5);
    s.wait(10.0);
    EXPECT_EQ(s.estimator.get_ride_count(), 0U);
}

// 双速梯停层前以 0.1 到 0.2 m/s 爬行一会儿，还没有停稳，不能报停了；真的停了也要很快知道
TEST(RideEstimator, CreepBeforeStop)
{
    for (const bool has_baro : {true, false})
    {
        for (const double creep : {0.12, 0.2, 0.3})
        {
            for (const double duration : {0.5, 1.0, 2.0})
            {
                RideSimulator s;
                if (!has_baro)
                {
                    s.fail_baro();
                }
                s.wait(12.0);
                s.ride(-8.1, 1.0, 0.7, creep, duration, 0.5);
                SCOPED_TRACE(creep);
                SCOPED_TRACE(duration);
                EXPECT_NEAR(s.height, -8.1, 0.12);
                EXPECT_EQ(s.estimator.get_ride_count(), 0U);
                EXPECT_EQ(s.estimator.get_state(), RideEstimator::State::RIDING);
                s.wait(3.5);
                expect_ride(s, 1, -8.1, 0.4);
                s.wait(10.0); // 停稳以后不能又以为在动
                expect_ride(s, 1, -8.1, 0.4);
            }
        }
    }
}

// 停得很缓：最后一段只有 0.1 m/s2
TEST(RideEstimator, GentleStop)
{
    for (const bool has_baro : {true, false})
    {
        for (const double speed : {0.3, 0.4, 0.5})
        {
            RideSimulator s;
            if (!has_baro)
            {
                s.fail_baro();
            }
            s.wait(12.0);
            s.ride(7.2, 1.0, 0.7, speed, 0.0, 0.1);
            SCOPED_TRACE(speed);
            s.wait(4.0);
            expect_ride(s, 1, 7.2, 0.4);
            s.wait(10.0);
            expect_ride(s, 1, 7.2, 0.4);
        }
    }
}

// 0.3 m/s 的慢速梯，起步也很缓
TEST(RideEstimator, SlowLift)
{
    for (const double distance : {3.6, -8.1})
    {
        RideSimulator s;
        s.wait(12.0);
        s.ride(distance, 0.3, 0.2);
        s.wait(5.0);
        SCOPED_TRACE(distance);
        expect_ride(s, 1, distance, 0.6);
    }
}

// 昆明、拉萨的气压低，每米差的帕数也少；冬天、夏天井道里的气温又不一样。不用改参数，高度也要对
TEST(RideEstimator, AltitudeAndTemperature)
{
    const double places[][2] = {
        {101325.0, 20.0}, {81000.0, 18.0}, {65200.0, 10.0}, {101325.0, -10.0}, {101325.0, 40.0}};
    for (const auto& place : places)
    {
        for (const bool has_imu : {true, false})
        {
            RideSimulator s;
            s.air_pressure = place[0];
            s.air_temperature = place[1];
            if (!has_imu)
            {
                s.fail_imu();
            }
            s.wait(12.0);
            s.ride(15.3, 1.5);
            s.wait(5.0);
            SCOPED_TRACE(place[0]);
            SCOPED_TRACE(place[1]);
            // 只有气压计时，气温差 25 度，高度就差 8%，但是标准差要把它算进去
            expect_ride(s, 1, 15.3, has_imu ? 0.4 : 1.6);
            EXPECT_LT(std::fabs(s.estimator.get_result().height - 15.3), 2.0 * s.estimator.get_result().height_std);
        }
    }
}

// 有的气压计上电以后头几个读数是默认值，在高原上不能按它算
TEST(RideEstimator, WrongFirstPressure)
{
    RideSimulator s;
    s.air_pressure = 81000.0;
    s.bad_pressures = 5;
    s.wait(12.0);
    EXPECT_EQ(s.estimator.get_ride_count(), 0U);
    s.ride(8.1);
    s.wait(5.0);
    expect_ride(s, 1, 8.1, 0.4);
    EXPECT_NEAR(s.estimator.get_result().height_baro, 8.1, 0.6);
}

// 途中 IMU 断一小会儿：这一趟还算数，断的时候也不能说停了
TEST(RideEstimator, ImuGapDuringRide)
{
    for (const bool has_baro : {true, false})
    {
        for (const double duration : {0.25, 0.4, 1.0, 2.0})
        {
            if (!has_baro && duration > 0.5)
            {
                continue;
            }
            for (double when = 2.0; when < 7.0; when += 0.5)
            {
                RideSimulator s;
                if (!has_baro)
                {
                    s.fail_baro();
                }
                s.wait(12.0);
                s.lose_imu(when, duration);
                bool stopped = false;
                const double start = s.time;
                s.on_step = [&](double time) {
                    stopped =
                        stopped || (time > start + 1.0 && s.estimator.get_state() != RideEstimator::State::RIDING);
                };
                s.ride(8.1);
                s.on_step = nullptr;
                SCOPED_TRACE(duration);
                SCOPED_TRACE(when);
                EXPECT_FALSE(stopped);
                s.wait(8.0);
                expect_ride(s, 1, 8.1, 0.7);
            }
        }
    }
}

// 正好在起步的时候断了，没有看到加速：气压计要补上
TEST(RideEstimator, ImuGapAtStart)
{
    for (const double when : {-0.5, -0.2, 0.0, 0.3})
    {
        RideSimulator s;
        s.wait(12.0);
        s.lose_imu(1.0 + when, 0.6);
        s.wait(1.0);
        s.ride(-8.1);
        s.wait(8.0);
        SCOPED_TRACE(when);
        expect_ride(s, 1, -8.1, 0.7);
    }
}

// 起步的时候小车还在转身。没有气压计，也要从加速度里认出来
TEST(RideEstimator, TurningAtStart)
{
    for (const bool has_baro : {true, false})
    {
        for (const double duration : {0.5, 1.5, 3.0})
        {
            RideSimulator s;
            if (!has_baro)
            {
                s.fail_baro();
            }
            s.wait(12.0);
            s.set_door(false, true);
            const double start = s.time + 2.0;
            s.on_step = [&](double time) { s.stationary = time < start - 1.0 || time > start + duration; };
            s.wait(2.0);
            s.ride(-8.1);
            s.wait(8.0);
            SCOPED_TRACE(duration);
            expect_ride(s, 1, -8.1, 0.5);
        }
    }
}

// 小车刚停下，一阵风让气压计以为电梯在动，紧接着电梯真的开了：由 IMU 接着算，不能跟着气压计一起作废
TEST(RideEstimator, GustBeforeStart)
{
    for (const double distance : {8.1, -8.1})
    {
        for (double delay = 2.0; delay < 6.0; delay += 0.25)
        {
            RideSimulator s;
            s.wait(12.0);
            s.stationary = false;
            s.wait(1.0);
            s.stationary = true;
            const double start = s.time;
            s.on_step = [&](double time) { s.drift = 16.0 * std::clamp((time - start) / 2.5, 0.0, 1.0); };
            s.wait(delay);
            s.ride(distance, 1.0, 0.5);
            s.wait(8.0);
            SCOPED_TRACE(delay);
            EXPECT_EQ(s.estimator.get_ride_count(), 1U);
            EXPECT_EQ(s.estimator.get_result().note, "");
            EXPECT_NEAR(s.estimator.get_result().height_imu, distance, 0.5);
        }
    }
}

// 停稳以后气压计马上还能用：电梯刚才走得快，不能算成气压计在漂
TEST(RideEstimator, TrustBarometerAfterRide)
{
    RideSimulator s;
    s.wait(12.0);
    for (const double distance : {15.3, -10.8})
    {
        s.ride(distance, 2.0, 1.0);
        s.on_step = [&s](double) { EXPECT_EQ(s.estimator.get_source(), "imu+barometer"); };
        s.wait(12.0);
        s.on_step = nullptr;
    }
    expect_ride(s, 2, -10.8, 0.4);
}

// 停了 1.5 s 没有开门，又往回走：两段合在一起算，要么算得对，要么说不知道
TEST(RideEstimator, TurnBackWithoutOpening)
{
    for (const double pause : {0.3, 0.8, 1.5, 3.0})
    {
        RideSimulator s;
        s.wait(12.0);
        s.set_door(false, true);
        s.ride(-4.5);
        s.wait(pause);
        s.ride(8.1, 1.5);
        s.wait(8.0);
        SCOPED_TRACE(pause);
        EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
        ASSERT_GE(s.estimator.get_ride_count(), 1U);
        const RideResult& r = s.estimator.get_result();
        const double expected = s.estimator.get_ride_count() == 1U ? 3.6 : 8.1;
        EXPECT_TRUE(!r.note.empty() || std::fabs(r.height - expected) < 1.0) << r.height;
    }
}

// 没有动，却以为在动，气压又被风吹得忽高忽低：看到门开了就知道停着
TEST(RideEstimator, OpenDoorMeansStopped)
{
    for (const bool has_baro : {true, false})
    {
        RideSimulator s;
        if (!has_baro)
        {
            s.fail_baro();
        }
        s.wait(12.0);
        s.set_door(false, true);
        const double start = s.time;
        s.on_step = [&](double time)
        {
            s.imu_bias = 0.05 + (time > start && time < start + 1.0 ? 0.6 : 0.0);
            s.drift = 6.0 * std::sin(1.5 * (time - start));
            s.set_door(time > start + 2.0, time < start + 1.0);
        };
        s.wait(6.0);
        EXPECT_NE(s.estimator.get_state(), RideEstimator::State::RIDING);
        EXPECT_EQ(s.estimator.get_ride_count(), 0U);
    }
}

// 不同的速度、加速度、层数、噪声，各种传感器组合，统计能不能判断出正确的楼层
TEST(RideEstimator, RandomRides)
{
    const double heights[] = {0.0, 4.5, 8.1, 11.7, 15.3};
    int wrong[3] = {0, 0, 0};
    std::mt19937 random(7);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    for (int i = 0; i < 300; ++i)
    {
        RideSimulator s(100 + i);
        s.imu_bias = 0.2 * (uniform(random) - 0.5);
        const int mode = i % 3;
        if (mode == 1)
        {
            s.fail_baro();
        }
        if (mode == 2)
        {
            s.fail_imu();
        }
        const int from = static_cast<int>(uniform(random) * 5.0);
        const int to = (from + 1 + static_cast<int>(uniform(random) * 4.0)) % 5;
        s.wait(12.0 + 5.0 * uniform(random));
        const double speed = 0.6 + 1.9 * uniform(random);
        s.ride(heights[to] - heights[from], speed, 0.4 + 0.8 * uniform(random));
        s.wait(10.0);
        const bool good = s.estimator.get_ride_count() == 1 && s.estimator.get_result().note.empty() &&
                          std::fabs(s.estimator.get_result().height - (heights[to] - heights[from])) < 1.2;
        wrong[mode] += good ? 0 : 1;
    }
    EXPECT_EQ(wrong[0], 0) << "imu + barometer";
    EXPECT_LE(wrong[1], 1) << "imu";
    EXPECT_LE(wrong[2], 1) << "barometer";
}
