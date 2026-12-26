#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <vector>

#include "xju_elevator/ride_coordinator.hpp"

using namespace xju_elevator;
using State = RideCoordinator::State;
using Prompt = RideCoordinator::Prompt;
using Move = RideCoordinator::Move;
using MoveResult = RideCoordinator::MoveResult;

namespace
{
/*
    流程的测试环境：一部听话的电梯，一个会走路的机器人
*/
class CoordinatorTest: public ::testing::Test
{
protected:
    CoordinatorTest(): coordinator(RideCoordinator::Params())
    {
        in.enter_clear = true;
        in.exit_clear = true;
        in.door = DoorState::CLOSED;
    }

    void step()
    {
        // 导航 3 s 走到
        in.move_result = MoveResult::NONE;
        if (move != Move::NONE && (move_time += 0.1) > 3.0)
        {
            in.move_result = navigation_ok ? MoveResult::SUCCEEDED : MoveResult::FAILED;
            if (navigation_ok)
            {
                in.in_cabin = move == Move::TO_CABIN || (in.in_cabin && move != Move::TO_EXIT);
                in.out_of_door = move == Move::TO_EXIT;
                in.facing_door = in.facing_door || move == Move::TO_CABIN;
            }
            move = Move::NONE;
        }
        const auto out = coordinator.update(in);
        if (out.move != Move::NONE)
        {
            moves.push_back(out.move);
            move = out.move == Move::CANCEL ? Move::NONE : out.move;
            move_time = 0.0;
        }
        if (out.prompt != Prompt::NONE)
        {
            prompts.push_back(out.prompt);
        }
        time += 0.1;
    }

    void run(double duration)
    {
        for (double t = 0.0; t < duration; t += 0.1)
        {
            step();
        }
    }

    // 一直走到某个状态，超时算失败
    void run_until(State state, double timeout = 60.0)
    {
        for (double t = 0.0; t < timeout && coordinator.get_state() != state; t += 0.1)
        {
            step();
        }
        ASSERT_STREQ(RideCoordinator::get_state_name(coordinator.get_state()), RideCoordinator::get_state_name(state));
    }

    bool said(Prompt prompt) const
    {
        return std::count(prompts.begin(), prompts.end(), prompt) > 0;
    }

    // 从候梯到进入轿厢
    void enter_cabin()
    {
        coordinator.start(2, false);
        run_until(State::WAIT_CALL);
        run(1.0);
        in.door = DoorState::OPEN;
        run_until(State::WAIT_FLOOR);
        run(1.0);
        EXPECT_TRUE(in.in_cabin);
    }

    // 电梯走 8 s，停在 floor 层，过 2 s 开门
    void ride_to(int floor)
    {
        in.door = DoorState::CLOSED;
        run(2.0);
        in.riding = true;
        run(8.0);
        in.riding = false;
        in.floor = floor;
        run(2.0);
        in.door = DoorState::OPEN;
    }

    RideCoordinator coordinator;
    RideCoordinator::Input in;
    std::vector<Move> moves;
    std::vector<Prompt> prompts;
    Move move = Move::NONE;
    double move_time = 0.0;
    double time = 0.0;
    bool navigation_ok = true;
};
} // namespace

TEST_F(CoordinatorTest, WholeTrip)
{
    enter_cabin();
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_CABIN, Move::TO_EXIT}));
    EXPECT_TRUE(said(Prompt::CALL));
    EXPECT_TRUE(said(Prompt::SELECT_FLOOR));
    EXPECT_TRUE(said(Prompt::THANKS));
}

// 在轿厢里接到任务，车头没有朝着门：先掉头，再看门
TEST_F(CoordinatorTest, FaceDoor)
{
    in.in_cabin = true;
    in.facing_door = false;
    coordinator.start(2, true);
    run(5.0);
    EXPECT_EQ(std::count(moves.begin(), moves.end(), Move::TO_CABIN), 1);
    EXPECT_TRUE(in.facing_door);
    EXPECT_TRUE(said(Prompt::SELECT_FLOOR));
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(std::count(moves.begin(), moves.end(), Move::TO_CABIN), 1);
}

// 门口有人在走，一直让；站着不动的多等 4 s
TEST_F(CoordinatorTest, Yield)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    in.people_present = in.people_moving = true;
    run(10.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_TRUE(said(Prompt::GO_FIRST));
    in.people_moving = false;
    run(3.5);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 路不通就不进，门关了重新叫
TEST_F(CoordinatorTest, CabinFull)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    in.people_present = true;
    in.enter_clear = false;
    run(8.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_TRUE(said(Prompt::CABIN_FULL));
    in.door = DoorState::CLOSED;
    run(1.5);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
}

// 中途停靠，留在原地
TEST_F(CoordinatorTest, StopOnTheWay)
{
    enter_cabin();
    ride_to(1);
    in.people_present = in.people_moving = true;
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_TRUE(said(Prompt::NOT_MY_FLOOR));
    in.people_present = in.people_moving = false;
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(moves.size(), 3U);
}

// 一直进不去，退回来重试 3 次以后放弃，不会没完没了
TEST_F(CoordinatorTest, CannotEnter)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    for (int i = 0; i < 400 && coordinator.is_active(); ++i)
    {
        navigation_ok = move != Move::TO_CABIN;
        step();
    }
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
    EXPECT_EQ(coordinator.get_reason(), "cannot enter the cabin");
    EXPECT_EQ(std::count(moves.begin(), moves.end(), Move::TO_CABIN), 4);
}

// 停得偏了一点，导航报失败，但是整个车已经在轿厢里，算进去了
TEST_F(CoordinatorTest, EnoughInside)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    navigation_ok = false;
    in.in_cabin = true;
    run_until(State::WAIT_FLOOR);
}

// 到站以后没来得及出去，门关了，电梯又走了，回来再出去
TEST_F(CoordinatorTest, CarriedAway)
{
    enter_cabin();
    ride_to(2);
    in.people_present = in.people_moving = true;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    ride_to(0);
    in.people_present = in.people_moving = false;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    ride_to(2);
    run_until(State::DONE);
}

// 门一直不开，请人按开门
TEST_F(CoordinatorTest, AskOpenDoor)
{
    enter_cabin();
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(8.0);
    in.riding = false;
    in.floor = 2;
    run(12.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_DOOR);
    EXPECT_TRUE(said(Prompt::OPEN_DOOR));
}

// IMU 和气压计都坏了：靠门判断，门开以后等楼层管理认出楼层
TEST_F(CoordinatorTest, Blind)
{
    enter_cabin();
    in.can_feel = false;
    in.door = DoorState::CLOSED;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::RIDING);
    run(8.0);
    in.door = DoorState::OPEN;
    in.floor_known = false;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::IDENTIFY);
    // 认出来是二楼，不是要去的
    in.floor_known = true;
    in.floor = 1;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.door = DoorState::CLOSED;
    run(8.0);
    EXPECT_EQ(coordinator.get_state(), State::RIDING);
    in.door = DoorState::OPEN;
    in.floor_known = false;
    run(1.0);
    in.floor_known = true;
    in.floor = 2;
    run_until(State::DONE);
}

// 坐到一半两个都坏了，也改成看门
TEST_F(CoordinatorTest, BlindDuringRide)
{
    enter_cabin();
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(3.0);
    in.riding = false;
    in.can_feel = false;
    in.floor_known = false;
    run(10.0);
    EXPECT_EQ(coordinator.get_state(), State::RIDING);
    in.door = DoorState::OPEN;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::IDENTIFY);
}

// 自己认不出楼层，问人
TEST_F(CoordinatorTest, AskFloor)
{
    enter_cabin();
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(8.0);
    in.riding = false;
    in.floor_known = false;
    in.door = DoorState::OPEN;
    run(5.0);
    EXPECT_FALSE(said(Prompt::TELL_FLOOR));
    in.floor_ask = true;
    run(3.0);
    EXPECT_TRUE(said(Prompt::TELL_FLOOR));
    in.floor_ask = false;
    in.floor_known = true;
    in.floor = 2;
    run_until(State::DONE);
}

// 测距传感器全坏：立刻取消导航，求助；恢复以后接着走
TEST_F(CoordinatorTest, PauseAndResume)
{
    coordinator.start(2, false);
    run(1.0);
    in.can_move = false;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::PAUSED);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    EXPECT_TRUE(said(Prompt::HELP));
    run(20.0);
    in.can_move = true;
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    // 在轿厢里坏了又好，接着等电梯
    in.can_move = false;
    run(5.0);
    in.can_move = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    ride_to(2);
    run_until(State::EXITING);
    // 出门时坏了
    in.can_move = false;
    in.in_cabin = false;
    run(5.0);
    in.can_move = true;
    run_until(State::DONE);
}

// 一直不恢复，过 10 分钟放弃
TEST_F(CoordinatorTest, NeverRecover)
{
    coordinator.start(2, false);
    run(1.0);
    in.can_move = false;
    run(605.0);
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
}

TEST_F(CoordinatorTest, NobodyCalls)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    const size_t count = prompts.size();
    run(80.0);
    // 8 s 提醒一次
    EXPECT_NEAR(static_cast<double>(prompts.size() - count), 10.0, 1.0);
    run(830.0);
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
}

TEST_F(CoordinatorTest, Cancel)
{
    coordinator.start(2, false);
    run(1.0);
    coordinator.cancel();
    run(0.2);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    EXPECT_FALSE(coordinator.is_active());
}
