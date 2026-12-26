#include <gtest/gtest.h>
#include "xju_elevator/sensor_monitor.hpp"

using namespace xju_elevator;

namespace
{
SensorMonitor make_monitor()
{
    SensorMonitor::Params params;
    params.timeout = 0.5;
    params.frozen_time = 1.0;
    params.invalid_time = 0.5;
    params.recover_time = 2.0;
    return SensorMonitor(params);
}
} // namespace

TEST(SensorMonitor, StartAndTimeout)
{
    SensorMonitor monitor = make_monitor();
    EXPECT_EQ(monitor.update(0.0), SensorState::LOST);
    double t = 0.0;
    uint64_t n = 0;
    for (; t < 2.0; t += 0.1)
    {
        monitor.add(t, ++n);
        EXPECT_EQ(monitor.update(t), SensorState::OK);    // 第一次收到就可以用
    }
    EXPECT_EQ(monitor.update(t + 0.3), SensorState::OK);
    EXPECT_EQ(monitor.update(t + 0.6), SensorState::LOST);
}

// 恢复以后连续正常 2 s 才算好
TEST(SensorMonitor, Recover)
{
    SensorMonitor monitor = make_monitor();
    uint64_t n = 0;
    monitor.add(0.0, ++n);
    monitor.update(0.0);
    EXPECT_EQ(monitor.update(1.0), SensorState::LOST);
    for (double t = 5.0; t < 6.9; t += 0.1)
    {
        monitor.add(t, ++n);
        EXPECT_EQ(monitor.update(t), SensorState::LOST);
    }
    for (double t = 6.9; t < 7.5; t += 0.1)
    {
        monitor.add(t, ++n);
        monitor.update(t);
    }
    EXPECT_TRUE(monitor.is_ok());
}

TEST(SensorMonitor, Frozen)
{
    SensorMonitor monitor = make_monitor();
    monitor.add(0.0, 1);
    monitor.update(0.0);
    double t = 0.1;
    for (; t < 0.95; t += 0.1)
    {
        monitor.add(t, 2);
        EXPECT_EQ(monitor.update(t), SensorState::OK);
    }
    for (; t < 1.5; t += 0.1)
    {
        monitor.add(t, 2);
        monitor.update(t);
    }
    EXPECT_EQ(monitor.get_state(), SensorState::FROZEN);
}

TEST(SensorMonitor, Invalid)
{
    SensorMonitor monitor = make_monitor();
    uint64_t n = 0;
    double t = 0.0;
    for (; t < 1.0; t += 0.1)
    {
        monitor.add(t, ++n);
        monitor.update(t);
    }
    // 偶尔一帧不对没有关系
    monitor.add(t, ++n, false, "bad");
    EXPECT_EQ(monitor.update(t), SensorState::OK);
    for (; t < 2.0; t += 0.1)
    {
        monitor.add(t, ++n, false, "bad");
        monitor.update(t);
    }
    EXPECT_EQ(monitor.get_state(), SensorState::INVALID);
    EXPECT_EQ(monitor.get_detail(), "bad");
}

// 重新订阅以后，收到第一帧就能用，不用再等 2 s
TEST(SensorMonitor, Reset)
{
    SensorMonitor monitor = make_monitor();
    monitor.add(0.0, 1);
    EXPECT_EQ(monitor.update(0.0), SensorState::OK);
    EXPECT_EQ(monitor.update(5.0), SensorState::LOST);
    monitor.reset();
    EXPECT_EQ(monitor.update(5.1), SensorState::LOST);
    monitor.add(5.2, 2);
    EXPECT_EQ(monitor.update(5.2), SensorState::OK);
}

TEST(SensorMonitor, Digest)
{
    float a[4] = {1.0F, 2.0F, 3.0F, 4.0F};
    const uint64_t digest = get_digest(a, sizeof(a));
    EXPECT_EQ(digest, get_digest(a, sizeof(a)));
    a[2] = 3.0001F;
    EXPECT_NE(digest, get_digest(a, sizeof(a)));
}
