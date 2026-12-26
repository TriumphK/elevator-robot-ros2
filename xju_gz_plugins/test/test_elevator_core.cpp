#include <gtest/gtest.h>
#include "xju_gz_plugins/elevator_core.hpp"

using namespace xju_gz_plugins;

// 曲线从 0 走到指定距离，速度、加速度、加加速度都不超过上限
TEST(MotionProfile, Limits)
{
    for (const double distance : {0.3, -0.8, 3.6, -4.5, 8.1})
    {
        const MotionProfile profile(distance, 1.0, 0.7, 1.0);
        const double dt = 0.001;
        double last_position = profile.get_position(0.0);
        double last_velocity = 0.0;
        double last_acc = 0.0;
        EXPECT_NEAR(last_position, 0.0, 1e-9);
        for (double t = dt; t < profile.get_duration() + 0.1; t += dt)
        {
            const double position = profile.get_position(t);
            const double velocity = profile.get_velocity(t);
            const double acc = (velocity - last_velocity) / dt;
            EXPECT_NEAR((position - last_position) / dt, 0.5 * (velocity + last_velocity), 1e-3);
            EXPECT_LE(std::fabs(velocity), 1.0 + 1e-6);
            EXPECT_LE(std::fabs(acc), 0.7 + 1e-3);
            EXPECT_LE(std::fabs(acc - last_acc) / dt, 1.0 + 0.02);
            last_position = position;
            last_velocity = velocity;
            last_acc = acc;
        }
        EXPECT_NEAR(last_position, distance, 1e-6);
        EXPECT_NEAR(last_velocity, 0.0, 1e-6);
    }
}

// 4.5 m 的楼层，1 m/s 的电梯：4.5/1 + 1/0.7 + 0.7/1 = 6.63 s
TEST(MotionProfile, Duration)
{
    EXPECT_NEAR(MotionProfile(4.5, 1.0, 0.7, 1.0).get_duration(), 6.63, 0.01);
}

namespace
{
// 一直运行到进入某个状态，返回用了多久，超时返回 -1
double run_until(ElevatorCore& elevator, ElevatorState state, double timeout = 60.0, bool blocked = false)
{
    for (double t = 0.0; t < timeout; t += 0.01)
    {
        if (elevator.get_state() == state)
        {
            return t;
        }
        elevator.update(0.01, blocked);
    }
    return -1.0;
}
} // namespace

// 按 3 楼：起步、停到 8.1 m、开门、关门
TEST(ElevatorCore, OneTrip)
{
    ElevatorCore elevator;
    elevator.press_floor(2);
    EXPECT_GE(run_until(elevator, ElevatorState::MOVING), 0.0);
    EXPECT_GE(run_until(elevator, ElevatorState::OPEN), 0.0);
    EXPECT_EQ(elevator.get_floor(), 2);
    EXPECT_NEAR(elevator.get_height(), 8.1, 1e-9);
    EXPECT_NEAR(elevator.get_door(), 1.0, 1e-9);
    EXPECT_NEAR(run_until(elevator, ElevatorState::CLOSING), 5.0, 0.05);
    EXPECT_GE(run_until(elevator, ElevatorState::IDLE), 0.0);
    EXPECT_NEAR(elevator.get_door(), 0.0, 1e-9);
}

// 顺路的楼层先停，再去更高的楼层，最后才掉头
TEST(ElevatorCore, Order)
{
    ElevatorCore elevator(ElevatorParams(), 1);
    elevator.press_floor(0);
    elevator.press_floor(2);
    run_until(elevator, ElevatorState::OPEN);
    EXPECT_EQ(elevator.get_floor(), 2);
    run_until(elevator, ElevatorState::MOVING);
    run_until(elevator, ElevatorState::OPEN);
    EXPECT_EQ(elevator.get_floor(), 0);
    elevator.press_floor(2);
    elevator.press_floor(1);
    run_until(elevator, ElevatorState::MOVING);
    run_until(elevator, ElevatorState::OPEN);
    EXPECT_EQ(elevator.get_floor(), 1);
}

// 门口有东西时不关门，正在关的会重新打开
TEST(ElevatorCore, LightCurtain)
{
    ElevatorCore elevator;
    elevator.press_floor(0);
    run_until(elevator, ElevatorState::OPEN);
    EXPECT_LT(run_until(elevator, ElevatorState::CLOSING, 30.0, true), 0.0);
    EXPECT_GE(run_until(elevator, ElevatorState::CLOSING), 0.0);
    elevator.update(0.5, false);
    EXPECT_LT(elevator.get_door(), 1.0);
    elevator.update(0.01, true);
    EXPECT_EQ(elevator.get_state(), ElevatorState::OPENING);
}

// 开门键：门开着时重新计时，关门时重新打开，运行中不起作用
TEST(ElevatorCore, OpenButton)
{
    ElevatorCore elevator;
    elevator.press_floor(1);
    elevator.press_open();
    run_until(elevator, ElevatorState::OPEN);
    elevator.update(4.0, false);
    elevator.press_open();
    EXPECT_NEAR(run_until(elevator, ElevatorState::CLOSING), 5.0, 0.05);
    elevator.press_open();
    EXPECT_EQ(elevator.get_state(), ElevatorState::OPENING);
    run_until(elevator, ElevatorState::MOVING);
    elevator.press_open();
    EXPECT_EQ(elevator.get_state(), ElevatorState::MOVING);
    run_until(elevator, ElevatorState::OPEN);
    EXPECT_EQ(elevator.get_floor(), 1);
}
