#include <gtest/gtest.h>

#include <algorithm>
#include <functional>
#include <utility>
#include <vector>

#include "xju_elevator/ride_coordinator.hpp"

using namespace xju_elevator;
using Control = RideCoordinator::Control;
using Move = RideCoordinator::Move;
using MoveResult = RideCoordinator::MoveResult;
using Press = RideCoordinator::Press;
using Prompt = RideCoordinator::Prompt;
using State = RideCoordinator::State;

namespace
{
/*
    流程的测试环境：一部听话的电梯，一个会走路、会按按钮的机器人
*/
class CoordinatorTest: public ::testing::Test
{
protected:
    CoordinatorTest(): coordinator(RideCoordinator::Params())
    {
        in.exit_clear = true;
        in.out_of_door = true;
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
                arrive();
            }
            move = Move::NONE;
        }
        // 按按钮 2 s 按完
        in.press_result = MoveResult::NONE;
        if (press != Press::NONE && (press_time += 0.1) > 2.0)
        {
            in.press_result = arm_ok ? MoveResult::SUCCEEDED : MoveResult::FAILED;
            press = Press::NONE;
        }

        const auto out = coordinator.update(in);
        if (out.move != Move::NONE)
        {
            moves.push_back(out.move);
            options.push_back(out.option);
            backward.push_back(out.backward);
            move = out.move == Move::CANCEL ? Move::NONE : out.move;
            move_time = 0.0;
        }
        in.near_goal = move != Move::NONE && move_time > 1.5; // 走到了，剩下的时间在转身
        if (out.press != Press::NONE)
        {
            presses.push_back(out.press);
            press = out.press;
            press_time = 0.0;
        }
        if (out.prompt != Prompt::NONE)
        {
            prompts.push_back(out.prompt);
        }
        command = out.command;
    }

    void arrive()
    {
        const bool to_cabin = move == Move::TO_CABIN || move == Move::TO_CABIN_PANEL;
        const bool to_hall =
            move == Move::TO_EXIT || move == Move::TO_WAITING || move == Move::TO_LOOK || move == Move::TO_BESIDE;
        in.in_cabin = to_cabin || (in.in_cabin && !to_hall);
        in.out_of_door = to_hall;
        in.in_front = move == Move::TO_LOOK || move == Move::TO_BESIDE || move == Move::TO_HALL_PANEL;
        in.beside_door = move == Move::TO_BESIDE || move == Move::TO_HALL_PANEL;
        in.facing_door = move != Move::TO_CABIN_PANEL;
        in.back_to_door = to_hall && backward.back();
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

    int count(Move value) const
    {
        return static_cast<int>(std::count(moves.begin(), moves.end(), value));
    }

    int count(Prompt value) const
    {
        return static_cast<int>(std::count(prompts.begin(), prompts.end(), value));
    }

    // 电梯来了，进到轿厢里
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

    // 连着来几趟都满了，都没有坐上，正等着下一趟
    void pass_full_elevators(int times)
    {
        coordinator.start(2, false);
        run_until(State::WAIT_CALL);
        for (int i = 0; i < times; ++i)
        {
            in.people_present = true;
            in.spot = in.possible_spot = -1;
            in.door = DoorState::OPEN;
            run_until(State::LET_GO);
            in.door = DoorState::CLOSED;
            in.car_away = true;
            run_until(State::WAIT_CALL);
            in.car_away = in.people_present = false;
            in.spot = in.possible_spot = 0;
        }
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

    // 现在要电梯：去目标楼层，还是来这一层；按不按住门
    void expect_command(bool to_target, bool hold_door) const
    {
        EXPECT_TRUE(command.active);
        EXPECT_EQ(command.to_target, to_target);
        EXPECT_EQ(command.hold_door, hold_door);
    }

    RideCoordinator coordinator;
    RideCoordinator::Input in;
    RideCoordinator::Command command;
    std::vector<Move> moves;
    std::vector<int> options;
    std::vector<bool> backward;
    std::vector<Press> presses;
    std::vector<Prompt> prompts;
    Move move = Move::NONE;
    Press press = Press::NONE;
    double move_time = 0.0;
    double press_time = 0.0;
    bool navigation_ok = true;
    bool arm_ok = true;
};

/*
    倒着进：等电梯时转过身
*/
class BackwardTest: public CoordinatorTest
{
protected:
    BackwardTest()
    {
        RideCoordinator::Params params;
        params.enter_backward = true;
        coordinator = RideCoordinator(params);
        in.can_see_back = true;
    }
};
} // namespace

// ---------- 和电梯通信 ----------
TEST_F(CoordinatorTest, WholeTripByLink)
{
    coordinator.start(2, false);
    run(1.0);
    EXPECT_FALSE(command.active); // 还在路上，不用让电梯先等着
    run_until(State::WAIT_CALL);
    run(1.0);
    expect_command(false, true);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    expect_command(false, true);
    run_until(State::WAIT_FLOOR);
    run(0.2);
    expect_command(true, false); // 进来了就放开门
    ride_to(2);
    run(0.2);
    expect_command(true, true);
    run_until(State::EXITING);
    expect_command(true, true);
    in.out_of_door = true;
    run(0.2);
    EXPECT_EQ(coordinator.get_state(), State::EXITING);
    EXPECT_FALSE(command.active); // 车身都出去了，不用等走到位
    run_until(State::DONE);
    step();
    EXPECT_FALSE(command.active);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_CABIN, Move::TO_EXIT}));
    EXPECT_TRUE(presses.empty());
    // 从头到尾不请人帮忙
    for (const Prompt prompt : {Prompt::CALL, Prompt::SELECT_FLOOR, Prompt::OPEN_DOOR, Prompt::TELL_FLOOR})
    {
        EXPECT_FALSE(said(prompt));
    }
}

// 等电梯时通信断了：门开了也不进去，免得进去以后没法选楼层；恢复以后接着来
TEST_F(CoordinatorTest, LinkLostBeforeEntering)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.control = Control::NONE;
    in.door = DoorState::OPEN;
    run(20.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    in.control = Control::LINK;
    run_until(State::WAIT_FLOOR);
}

// 刚进去通信就断了，还没有选楼层：趁门开着出来等
TEST_F(CoordinatorTest, LinkLostInCabin)
{
    enter_cabin();
    in.control = Control::NONE;
    run_until(State::STEP_OUT);
    EXPECT_TRUE(said(Prompt::GET_OFF));
    run_until(State::YIELD_ENTER);
    EXPECT_FALSE(in.in_cabin);
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    in.control = Control::LINK;
    run_until(State::WAIT_FLOOR);
}

// 车身一进来就选楼层、放开门，不等停好。被人挤回门口了，就再按住
TEST_F(CoordinatorTest, SelectBeforeParked)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.out_of_door = false;
    in.in_cabin = true;
    step();
    expect_command(false, true); // 车头还在门口
    in.clear_of_door = true;
    step();
    expect_command(true, false);
    in.clear_of_door = false;
    step();
    expect_command(false, true);
    in.clear_of_door = true;
    run_until(State::WAIT_FLOOR);
    expect_command(true, false);
    ride_to(2);
    run_until(State::DONE);
}

// 还没有停好电梯就走了：接着停好。到站了还没有停好，就停下来准备出去
TEST_F(CoordinatorTest, LeaveBeforeParked)
{
    for (const bool parked : {true, false})
    {
        in = RideCoordinator::Input();
        in.exit_clear = in.out_of_door = true;
        in.door = DoorState::CLOSED;
        moves.clear();
        coordinator.start(2, false);
        run_until(State::WAIT_CALL);
        in.door = DoorState::OPEN;
        run_until(State::ENTERING);
        in.out_of_door = false;
        in.in_cabin = in.clear_of_door = in.accepted = in.riding = true;
        run(0.3);
        EXPECT_EQ(coordinator.get_state(), State::ENTERING); // 门还开着，不会走
        in.door = DoorState::CLOSED;
        run_until(State::RIDING);
        EXPECT_EQ(moves.back(), Move::TO_CABIN); // 没有停下来
        expect_command(true, false);
        run(parked ? 8.0 : 0.5);
        in.riding = false;
        in.floor = 2;
        run(0.3);
        EXPECT_EQ(moves.back(), parked ? Move::TO_CABIN : Move::CANCEL);
        run(2.0);
        in.door = DoorState::OPEN;
        run_until(State::DONE);
        EXPECT_TRUE(said(Prompt::EXITING));
    }
}

// 还没有停好，电梯就接受了楼层，这时通信断了：不用出去等，坐过去就是
TEST_F(CoordinatorTest, LinkLostBeforeParked)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.out_of_door = false;
    in.in_cabin = in.clear_of_door = in.accepted = true;
    run(0.5);
    in.accepted = false;
    in.control = Control::NONE;
    run_until(State::WAIT_FLOOR);
    run(10.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_FALSE(said(Prompt::GET_OFF));
    ride_to(2);
    run_until(State::DONE);
}

// 上一趟选过的不算：出来让过人，再进去时通信断了，还是要出来等
TEST_F(CoordinatorTest, SelectAgain)
{
    enter_cabin();
    in.accepted = true;
    run(0.5);
    in.others_inside = in.in_the_way = true;
    in.stuck_time = 1.0;
    run_until(State::STEP_OUT);
    in.accepted = in.others_inside = in.in_the_way = false;
    in.stuck_time = 0.0;
    run_until(State::ENTERING);
    run_until(State::WAIT_FLOOR);
    in.control = Control::NONE;
    run_until(State::STEP_OUT);
    EXPECT_TRUE(said(Prompt::GET_OFF));
}

// 电梯已经接受了楼层，通信再断也没有关系
TEST_F(CoordinatorTest, LinkLostAfterSelecting)
{
    enter_cabin();
    in.accepted = true;
    run(0.5);
    in.accepted = false;
    in.control = Control::NONE;
    run(10.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    ride_to(2);
    run_until(State::DONE);
}

// 判断不出楼层：先按住门看外面，也不能一直占着，过一会儿放电梯走，到下一站再看
TEST_F(CoordinatorTest, IdentifyAlone)
{
    enter_cabin();
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(8.0);
    in.riding = false;
    in.floor_known = false;
    in.floor_lost = true;
    in.door = DoorState::OPEN;
    run_until(State::IDENTIFY);
    run(1.0);
    expect_command(false, true);
    run(20.0);
    expect_command(true, false);
    EXPECT_FALSE(said(Prompt::TELL_FLOOR));
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::RIDING);
    in.riding = false;
    in.floor_known = true;
    in.floor = 2;
    in.door = DoorState::OPEN;
    run_until(State::DONE);
}

// 请人代按时，中途停了先看清楚是不是已经到了，门开了再说自己还没到
TEST_F(CoordinatorTest, PersonStopsHalfway)
{
    in.control = Control::PERSON;
    in.in_cabin = true;
    coordinator.start(2, true);
    ride_to(1);
    in.door = DoorState::CLOSED;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_FALSE(said(Prompt::GOING));
    in.door = DoorState::OPEN;
    run(3.0);
    EXPECT_TRUE(said(Prompt::GOING));
}

// ---------- 用机械臂按按钮 ----------
TEST_F(CoordinatorTest, WholeTripByArm)
{
    in.control = Control::ARM;
    coordinator.start(2, false);
    run(10.0); // 电梯在别的楼层
    EXPECT_EQ(presses, std::vector<Press>{Press::CALL});
    run_until(State::WAIT_CALL);
    run(3.0);
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    in.door = DoorState::CLOSED;
    run(6.0);
    EXPECT_EQ(presses, (std::vector<Press>{Press::CALL, Press::TARGET}));
    ride_to(2);
    run_until(State::DONE);
    // 在面板前面按完，到门边等，进去以后再去按楼层；到站以后先转过来朝着门再出去
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_BESIDE, Move::TO_CABIN, Move::TO_CABIN_PANEL,
                                        Move::TO_CABIN, Move::TO_EXIT}));
    EXPECT_EQ(options[4], -1);
}

// 电梯就在这一层，按完门马上开，从面板前面直接进去
TEST_F(CoordinatorTest, CarIsHere)
{
    in.control = Control::ARM;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_CABIN}));
    // 没赶上，门关了，回去再按一次
    navigation_ok = false;
    in.door = DoorState::CLOSED;
    run_until(State::GO_PANEL);
    navigation_ok = true;
    run_until(State::WAIT_CALL);
    EXPECT_EQ(presses.size(), 2U);
}

// 按空了，隔 2 s 重新对准再按一次；还是按不到就退开，重新走过来
TEST_F(CoordinatorTest, ArmMisses)
{
    in.control = Control::ARM;
    arm_ok = false;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run_until(State::GO_PANEL);
    run_until(State::PRESS);
    run_until(State::GO_WAITING);
    EXPECT_EQ(presses.size(), 2U);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_HALL_PANEL, Move::TO_BESIDE}));
    EXPECT_EQ(options, (std::vector<int>{0, 1, 0})); // 停偏了、够不着，在原地再按多少次也没有用，第二次要走准一些
    arm_ok = true;
    run_until(State::PRESS);
    run_until(State::WAIT_CALL);
    EXPECT_EQ(count(Move::TO_HALL_PANEL), 3);
}

// 走到了，但是车还在滑：停住了再伸手
TEST_F(CoordinatorTest, StopBeforePressing)
{
    in.control = Control::ARM;
    in.rolling = true;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run(1.0);
    EXPECT_TRUE(presses.empty());
    in.rolling = false;
    run(0.2);
    EXPECT_EQ(presses, std::vector<Press>{Press::CALL});
}

// 轿厢里也一样，还是在原来那个位置对准。连着两次按不到，等一会儿再来
TEST_F(CoordinatorTest, ArmMissesInCabin)
{
    in.control = Control::ARM;
    in.panel_free = true;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::PRESS);
    arm_ok = false;
    presses.clear();
    moves.clear();
    run(4.0); // 按了 2 s 没有按到，再等 2 s
    EXPECT_EQ(coordinator.get_state(), State::PRESS);
    EXPECT_TRUE(moves.empty());
    run(0.4);
    EXPECT_EQ(coordinator.get_state(), State::GO_PANEL);
    EXPECT_EQ(moves, std::vector<Move>{Move::TO_CABIN_PANEL});
    EXPECT_EQ(presses.size(), 1U);
    run_until(State::PRESS);
    run(0.2);
    EXPECT_EQ(presses.size(), 2U); // 对准了马上就按
    run_until(State::WAIT_FLOOR);
    arm_ok = true;
    run(15.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    run_until(State::GO_PANEL);
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(presses.size(), 3U);
}

// 有人在用面板：退到旁边等，他走了再过去。先让他用，一直不走才请他让一下，再不行就请他帮着按
TEST_F(CoordinatorTest, PanelBusy)
{
    in.control = Control::ARM;
    in.panel_taken = true;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    EXPECT_TRUE(said(Prompt::GO_FIRST));
    run(4.0);
    EXPECT_FALSE(said(Prompt::ASK_PANEL));
    run(5.0);
    EXPECT_TRUE(said(Prompt::ASK_PANEL));
    EXPECT_FALSE(said(Prompt::CALL));
    run(15.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    EXPECT_TRUE(said(Prompt::CALL));
    EXPECT_TRUE(presses.empty());
    in.panel_taken = false;
    run_until(State::PRESS);
}

// 轿厢里也一样
TEST_F(CoordinatorTest, CabinPanelBusy)
{
    in.control = Control::ARM;
    in.in_cabin = true;
    in.panel_taken = true;
    coordinator.start(2, true);
    run(10.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_TRUE(said(Prompt::GO_FIRST));
    EXPECT_TRUE(said(Prompt::ASK_PANEL));
    EXPECT_FALSE(said(Prompt::SELECT_FLOOR));
    run(4.0);
    EXPECT_TRUE(said(Prompt::SELECT_FLOOR));
    EXPECT_FALSE(coordinator.is_panel_tight());
    run(4.0);
    EXPECT_TRUE(coordinator.is_panel_tight()); // 请了 10 s 还没有让开，只留一半的余量也站得下的话，就去按
    EXPECT_TRUE(presses.empty());
    in.panel_taken = false;
    run_until(State::PRESS);
    EXPECT_TRUE(coordinator.is_panel_tight());
    run_until(State::WAIT_FLOOR);
    EXPECT_FALSE(coordinator.is_panel_tight());
}

// 不跟着人进的时候：没有人按住门，让人的时间短一些；站在门前面时有人要出来，马上退开
TEST_F(CoordinatorTest, YieldInFrontOfDoor)
{
    RideCoordinator::Params params;
    params.follow_people = false;
    coordinator = RideCoordinator(params);
    in.control = Control::ARM;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.people_present = in.people_moving = true;
    in.door = DoorState::OPEN;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
    // 他走了，门还开着
    in.people_present = in.people_moving = false;
    run_until(State::ENTERING);
}

// ---------- 用机械臂时，跟着前面的人进出 ----------
class FollowTest: public CoordinatorTest
{
protected:
    FollowTest()
    {
        in.control = Control::ARM;
    }

    // 按完按钮，在门边等着，门开了
    void open_door()
    {
        coordinator.start(2, false);
        run_until(State::WAIT_CALL);
        run_until(State::GO_WAITING);
        run_until(State::WAIT_CALL);
        run(3.0);
        in.door = DoorState::OPEN;
        run_until(State::YIELD_ENTER);
        moves.clear();
    }
};

// 里面的人出来、外面的人进去，都让他们先走，自己一步也不退；最后一个人还在门中间往里走，就跟上去，不等他站好
TEST_F(FollowTest, GoInBehind)
{
    open_door();
    in.traffic.leaving = in.people_moving = in.cabin_moving = true;
    run(2.0);
    in.traffic.leaving = false;
    in.traffic.went_out = in.doorway_busy = true;
    run(1.0);
    in.traffic.went_out = in.doorway_busy = false;
    in.traffic.going_in = true;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_TRUE(moves.empty());
    EXPECT_TRUE(said(Prompt::GO_FIRST));
    in.traffic.going_in = false;
    in.traffic.passing_in = in.doorway_busy = true;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 轿厢里站着人：门刚开，等一下看他下不下。门早就开着，就不用再等
TEST_F(FollowTest, SomeoneInside)
{
    in.cabin_occupied = true;
    open_door();
    run(0.4);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    run(0.4);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 有人站在门中间不动，不往他身上走
TEST_F(FollowTest, StandingInDoorway)
{
    open_door();
    in.doorway_busy = true;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.doorway_busy = false;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 连着两趟都没有坐上：第三趟里面的人出来了就跟着一起进，不等外面的人都进去
TEST_F(FollowTest, TakeTurn)
{
    in.traffic.going_in = true;
    open_door();
    for (int i = 0; i < 2; ++i)
    {
        run(3.0);
        EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
        in.door = DoorState::CLOSED;
        run_until(State::PRESS); // 门关了，重新叫
        in.door = DoorState::OPEN;
        run_until(State::YIELD_ENTER);
    }
    in.traffic.leaving = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.traffic.leaving = false;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 正往里走，还没有到门口，里面又有人要出来：停下让他，他走了接着进。已经到门口了就不停
TEST_F(FollowTest, SomeoneComesOut)
{
    open_door();
    run_until(State::ENTERING);
    in.traffic.leaving = true;
    run(0.2);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING); // 只看到一下，不算
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    in.traffic.leaving = false;
    run_until(State::ENTERING);
    EXPECT_EQ(count(Prompt::ENTERING), 1); // 刚说过，不重复
    in.out_of_door = false;
    in.in_doorway = true;
    in.traffic.leaving = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 要去的位置没有了，门还开着，自己也没有到门口：就在门边等着看，不回去按按钮
TEST_F(FollowTest, SpotLost)
{
    open_door();
    run_until(State::ENTERING);
    in.spot_taken = true;
    in.spot = in.possible_spot = -1;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_EQ(count(Move::TO_HALL_PANEL), 0);
}

// 停下来的时候已经在门口了：别人想进也进不去，不再让他们，有位置就接着进，没有就出去，不停在门口
TEST_F(FollowTest, AlreadyInDoorway)
{
    in.traffic.going_in = in.doorway_busy = true;
    open_door();
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.out_of_door = false;
    in.in_doorway = true;
    in.traffic.leaving = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.traffic.leaving = false;
    in.spot = in.possible_spot = -1;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.spot = 0;
    run(0.2);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
    in.spot_taken = true;
    in.spot = in.possible_spot = -1;
    run_until(State::STEP_OUT);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
}

// 出来的人被自己挡住了：退到候梯点，再去叫
TEST_F(FollowTest, HeldUp)
{
    open_door();
    in.traffic.held_up = true;
    run(1.5);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
    in.traffic.held_up = false;
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
}

// 被人挡着看不清门，过几秒就当作关了，重新叫
TEST_F(FollowTest, LoseDoor)
{
    in.traffic.leaving = true;
    open_door();
    in.door = DoorState::UNKNOWN;
    run(2.5);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    run_until(State::PRESS);
}

// 门开的时候还没有在门边站好：一边让人一边去站好，车尾离得近就用车尾对着门
TEST_F(FollowTest, LineUpWhileYielding)
{
    RideCoordinator::Params params;
    params.enter_backward = true;
    coordinator = RideCoordinator(params);
    in.can_see_back = true;
    for (const bool back : {false, true})
    {
        in.traffic.leaving = false;
        open_door();
        in.traffic.leaving = true;
        in.beside_door = false;
        in.back_to_door = back;
        backward.clear();
        run(2.0);
        EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
        EXPECT_EQ(moves, std::vector<Move>{Move::TO_BESIDE}); // 只说一次
        EXPECT_EQ(backward.back(), back);
        in.door = DoorState::CLOSED;
        in.in_front = in.out_of_door = true;
    }
}

// 两个位置都站着人，就去候梯点；第一个有人就去第二个
TEST_F(FollowTest, BesideTaken)
{
    in.beside_taken = {true, false};
    coordinator.start(2, false);
    run(10.0);
    EXPECT_EQ(moves.back(), Move::TO_BESIDE);
    EXPECT_EQ(options.back(), 1);
    in.beside_taken = {true, true};
    in.panel_taken = true;
    coordinator.start(2, false);
    run(5.0);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
}

// 停在门的正前面等电梯，会挡着人：先让开
TEST_F(FollowTest, LeaveDoorFree)
{
    in.panel_taken = true;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.at_door = true;
    moves.clear();
    run(2.5);
    EXPECT_EQ(moves, std::vector<Move>{Move::TO_BESIDE});
}

// 里面没有位置：就在门边等下一趟，不用退开；电梯走了再叫，不越等越久
TEST_F(FollowTest, Full)
{
    in.spot = in.possible_spot = -1;
    open_door();
    for (int i = 0; i < 3; ++i)
    {
        run_until(State::LET_GO);
        EXPECT_EQ(count(Move::TO_WAITING), 0);
        in.door = DoorState::CLOSED;
        run(8.0);
        EXPECT_NE(coordinator.get_state(), State::LET_GO);
        run_until(State::PRESS);
        run_until(State::WAIT_CALL);
        in.door = DoorState::OPEN;
    }
}

// 被人挡住，走不到、按不到都不算故障；没有人还走不到才算
TEST_F(FollowTest, BlockedIsNotFailure)
{
    navigation_ok = false;
    in.traffic.near = true;
    coordinator.start(2, false);
    run(100.0);
    EXPECT_TRUE(coordinator.is_active());
    in.traffic.near = false;
    run(100.0);
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
}

// 到站了：正往外走的先走，抢着进来的等他过去，然后马上出去，不等大家都站好
TEST_F(FollowTest, GoOutBehind)
{
    enter_cabin();
    in.people_present = in.people_moving = true;
    in.traffic.leaving = true;
    ride_to(2);
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    in.traffic.leaving = false;
    in.traffic.passing_in = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    in.traffic.passing_in = false;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::EXITING);
}

// 到站了，门外站着人，一下子出不去：先走到门中间，门就关不上了。用通信时电梯会等着，还是等他让开再走
TEST_F(FollowTest, StepIntoDoorway)
{
    for (const Control control : {Control::ARM, Control::LINK})
    {
        in = RideCoordinator::Input();
        in.control = control;
        coordinator = RideCoordinator();
        enter_cabin();
        in.exit_clear = in.exit_tight = false;
        in.door_clear = in.people_present = true;
        ride_to(2);
        run(3.0);
        EXPECT_EQ(coordinator.get_state(), control == Control::ARM ? State::EXITING : State::YIELD_EXIT);
    }
}

// 中途出去让人：只退到门边，他一出来就倒回去
TEST_F(FollowTest, StepOut)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.others_inside = true;
    ride_to(1);
    in.stuck_time = 3.0;
    moves.clear();
    run_until(State::STEP_OUT);
    EXPECT_EQ(moves.back(), Move::TO_BESIDE);
    in.in_cabin = false;
    in.stuck_time = 0.0;
    in.traffic.leaving = true;
    run_until(State::YIELD_ENTER);
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.traffic.leaving = false;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
}

// 刚要出去，他已经从旁边走出去了：不用出去了，退回里面停好
TEST_F(FollowTest, LetPast)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.others_inside = true;
    ride_to(1);
    in.stuck_time = 3.0;
    run_until(State::STEP_OUT);
    in.stuck_time = 0.0;
    in.traffic.leaving = in.traffic.went_out = true;
    run(0.5);
    EXPECT_EQ(coordinator.get_state(), State::STEP_OUT); // 后面还有人要出去
    in.traffic.leaving = false;
    in.traffic.wants_out = true;
    run(0.5);
    EXPECT_EQ(coordinator.get_state(), State::STEP_OUT); // 他走到一半过不来
    in.traffic.wants_out = false;
    run(0.5);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_EQ(moves.back(), Move::BACK_IN);
}

// 用机械臂时请不了电梯等着：门正在关，就不出去了；走到一半门关了，倒回刚才停的地方，不停在门口
TEST_F(FollowTest, DoorClosesFirst)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.spot_in_the_way = in.others_inside = true;
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    run(1.0);
    in.door = DoorState::CLOSED;
    in.stuck_time = 3.0;
    run(0.6);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.door = DoorState::OPEN;
    run_until(State::STEP_OUT, 1.0);
    in.stuck_time = 0.0;
    in.door = DoorState::CLOSED;
    run(1.2);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_EQ(moves.back(), Move::BACK_IN);
    EXPECT_TRUE(backward.back());
}

// 中途停靠时自己正停在门的正前方，后面上来的人进不来：旁边有空的地方就先挪过去，只挪一次。别的地方也在门的正前方就不挪
TEST_F(FollowTest, MakeRoom)
{
    enter_cabin();
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    moves.clear();
    in.in_the_way = in.near_door = true;
    in.spot = 1;
    in.traffic.going_in = true; // 自己刚进来，后面还有人要进来
    run(0.3);
    EXPECT_EQ(moves, std::vector<Move>{Move::TO_CABIN});
    EXPECT_EQ(options.back(), 1);
    EXPECT_TRUE(backward.back());
    run(5.0);
    in.in_the_way = in.traffic.going_in = false;
    // 中途停靠，门一开就挪，不等看到人
    for (const bool side : {true, false})
    {
        in.spot_in_the_way = !side;
        ride_to(1);
        in.in_the_way = true;
        moves.clear();
        run(1.0);
        EXPECT_EQ(count(Move::TO_CABIN), side ? 1 : 0);
        in.in_the_way = false;
        run(4.0);
        in.door = DoorState::CLOSED;
    }
}

// 里面有人正往外走，自己不往旁边挪，会和他撞到一起；他过不来就出去让。门口堵着出不去，才往里挪
TEST_F(FollowTest, StepOutBeforeMakingRoom)
{
    enter_cabin();
    ride_to(1);
    in.near_door = in.in_the_way = in.others_inside = true;
    in.spot = 1;
    in.traffic.leaving = in.traffic.wants_out = true;
    moves.clear();
    run(1.0);
    EXPECT_TRUE(moves.empty());
    in.traffic.leaving = false;
    in.stuck_time = 1.0;
    run_until(State::STEP_OUT, 0.5);
    navigation_ok = false;
    in.exit_clear = false;
    run_until(State::WAIT_FLOOR);
    moves.clear();
    run(1.0);
    EXPECT_EQ(moves, std::vector<Move>{Move::TO_CABIN});
}

// 正往旁边挪，刚上来的人先站到那里去了：停下，不往他那里挤。还有别的空地方就换过去
TEST_F(FollowTest, StopMakingRoom)
{
    enter_cabin();
    ride_to(1);
    navigation_ok = false;
    in.in_the_way = in.near_door = true;
    in.spot = 3;
    run(1.0);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    EXPECT_EQ(coordinator.get_spot(), 3);
    in.spot_taken = true;
    in.spot = -1;
    run(0.2);
    EXPECT_EQ(moves.back(), Move::TO_CABIN); // 看到一下的不算
    run(0.4);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    in.spot_taken = false;
    in.spot = 0;
    run(0.3);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    EXPECT_EQ(options.back(), 0);
}

// 电梯走着的时候，自己停在门的正前方，轿厢里还有别人：趁大家都站着，挪到旁边去。没有别人就不挪，到站好出去
TEST_F(FollowTest, MakeRoomDuringRide)
{
    for (const bool others : {true, false})
    {
        in.door = DoorState::UNKNOWN;
        in.in_the_way = in.near_door = in.others_inside = false;
        enter_cabin();
        in.door = DoorState::CLOSED;
        run(2.0);
        in.in_the_way = in.near_door = true;
        in.others_inside = others;
        in.riding = true;
        in.facing_door = in.turn_clear = false; // 他紧挨着，转不开身，先不挪
        moves.clear();
        run(6.0);
        EXPECT_EQ(count(Move::TO_CABIN), 0);
        in.facing_door = in.turn_clear = true;
        run(6.0);
        EXPECT_EQ(count(Move::TO_CABIN), others ? 1 : 0);
        in.riding = false;
    }
}

// 用通信时请电梯等着，还是等大家都站好了再进，和原来一样
TEST_F(CoordinatorTest, LinkDoesNotFollow)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.people_present = true;
    in.door = DoorState::OPEN;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    run_until(State::ENTERING);
    EXPECT_EQ(count(Move::TO_BESIDE), 0);
}

// ---------- 换来换去 ----------
// 通信断了，换成机械臂；进了轿厢通信又好了，换回来
TEST_F(CoordinatorTest, ArmTakesOver)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.control = Control::ARM;
    run_until(State::PRESS);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.control = Control::LINK;
    run_until(State::WAIT_FLOOR);
    run(3.0);
    expect_command(true, false);
    EXPECT_EQ(presses, std::vector<Press>{Press::CALL});
}

// 到站以后门没有开，用机械臂再按一次这一层，按完马上转过来朝着门
TEST_F(CoordinatorTest, ArmOpensDoor)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.riding = true;
    run(8.0);
    in.riding = false;
    in.floor = 2;
    run_until(State::PRESS);
    run_until(State::WAIT_DOOR);
    EXPECT_EQ(presses, (std::vector<Press>{Press::CALL, Press::TARGET, Press::TARGET}));
    EXPECT_EQ(moves.back(), Move::TO_CABIN_PANEL);
    run(0.5);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    EXPECT_EQ(options.back(), -1);
    in.door = DoorState::OPEN;
    run_until(State::DONE);
}

// 按完按钮电梯马上走了：走稳以后转过来朝着门。还没有转完电梯就停了，先停下，换好地图再转
TEST_F(CoordinatorTest, TurnDuringRide)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.riding = true;
    run(2.5);
    EXPECT_EQ(moves.back(), Move::TO_CABIN_PANEL);
    run(1.5);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    EXPECT_EQ(options.back(), -1);
    in.riding = false;
    in.floor = 2;
    run(0.2);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    run_until(State::WAIT_DOOR);
    run(0.5);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    in.door = DoorState::OPEN;
    run_until(State::DONE);
}

// 按完楼层，旁边站着人，转过来会碰到他：先不转，他一挪开就转
TEST_F(CoordinatorTest, TurnWhenHeMoves)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.riding = true;
    in.turn_clear = in.turn_tight = false;
    const int turns = count(Move::TO_CABIN);
    run(20.0);
    EXPECT_EQ(count(Move::TO_CABIN), turns);
    in.turn_clear = in.turn_tight = true;
    run(0.5);
    EXPECT_EQ(count(Move::TO_CABIN), turns + 1);
    EXPECT_EQ(options.back(), -1);
    run(5.0);
    EXPECT_TRUE(in.facing_door);
}

// 到站了还没有转过来，他还站在旁边：请他让。他只挪开一点，再等一会儿，还是只有这么宽就转出去
TEST_F(CoordinatorTest, AskBeforeTurning)
{
    enter_cabin();
    in.facing_door = in.turn_clear = in.turn_tight = false;
    ride_to(2);
    run_until(State::YIELD_EXIT);
    run(4.0);
    EXPECT_STREQ(RideCoordinator::get_state_name(coordinator.get_state()), "YIELD_EXIT"); // 路是空的，但是转不过去
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    in.turn_tight = true;
    run(1.0);
    EXPECT_EQ(count(Move::TO_EXIT), 0);
    run_until(State::EXITING, 3.0);
    run_until(State::DONE);
}

// 用机械臂时没有人请电梯等着，门几秒就关：他挪开一点就马上转出去
TEST_F(CoordinatorTest, TurnBeforeDoorCloses)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.turn_clear = in.turn_tight = false;
    ride_to(2);
    run_until(State::YIELD_EXIT);
    run(2.0);
    EXPECT_EQ(count(Move::TO_EXIT), 0);
    in.turn_tight = true;
    run(0.3);
    EXPECT_EQ(count(Move::TO_EXIT), 1);
    run_until(State::DONE);
}

// 到站了，紧挨着的人自己也想出去，机器人不走他就走不了：不能互相等下去，请了 10 s 还这样，就让导航慢慢转出去
TEST_F(CoordinatorTest, TurnAfterAsking)
{
    enter_cabin();
    in.facing_door = in.turn_clear = in.turn_tight = false;
    ride_to(2);
    run_until(State::YIELD_EXIT);
    in.others_inside = in.near_door = true;
    in.stuck_time = 5.0;
    run(8.0);
    EXPECT_EQ(count(Move::TO_EXIT), 0);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    run_until(State::EXITING, 6.0);
    run_until(State::DONE);
}

// 到站了，还没有转过来，门被旁边的人挡住了看不到：请他们让，转过去看，不能一直在原地按这一层
TEST_F(CoordinatorTest, LookForHiddenDoor)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.facing_panel = true;
    in.facing_door = in.turn_clear = in.turn_tight = false;
    const int turns = count(Move::TO_CABIN);
    ride_to(2);
    in.door = DoorState::UNKNOWN;
    run_until(State::WAIT_DOOR);
    run(5.0);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    EXPECT_EQ(count(Move::TO_CABIN), turns);
    run(20.0);
    EXPECT_EQ(count(Move::TO_CABIN), turns + 1);
    EXPECT_EQ(options.back(), -1);
    EXPECT_TRUE(in.facing_door);
    in.door = DoorState::OPEN;
    run_until(State::EXITING, 3.0);
    run_until(State::DONE);
}

// 旁边站着人，一直没有转过来，到站时没有出去：还对着面板，不用再挪，马上再按一次。按不到才重新对准
TEST_F(CoordinatorTest, PressWithoutMoving)
{
    in.control = Control::ARM;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    in.facing_panel = true;
    in.turn_clear = in.turn_tight = false;
    ride_to(2);
    for (const bool reachable : {true, false})
    {
        run_until(State::YIELD_EXIT);
        run(1.0);
        in.door = DoorState::CLOSED;
        run_until(State::WAIT_DOOR);
        const int moved = count(Move::TO_CABIN_PANEL);
        const size_t pressed = presses.size();
        arm_ok = reachable;
        run_until(State::PRESS, 2.0);
        run(2.5);
        EXPECT_EQ(presses.size(), pressed + 1);
        EXPECT_EQ(count(Move::TO_CABIN_PANEL), moved);
        run(3.0);
        EXPECT_EQ(count(Move::TO_CABIN_PANEL), reachable ? moved : moved + 1);
        in.door = DoorState::OPEN;
    }
}

// 轿厢里的面板前面空着：进去直接停到那里，马上按，不先停好再过去
TEST_F(CoordinatorTest, EnterToPanel)
{
    in.control = Control::ARM;
    in.panel_free = true;
    coordinator.start(2, false);
    run(10.0);
    run_until(State::WAIT_CALL);
    run(3.0);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    EXPECT_TRUE(coordinator.is_to_panel());
    run_until(State::PRESS);
    EXPECT_TRUE(in.in_cabin);
    in.door = DoorState::CLOSED;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(presses, (std::vector<Press>{Press::CALL, Press::TARGET}));
    EXPECT_EQ(options.back(), 0);
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_BESIDE, Move::TO_CABIN_PANEL, Move::TO_CABIN,
                                        Move::TO_EXIT}));
}

// 面板旁边站着人，直接停到另一个按得到的地方。那里在门的正前方的话，停车位也只剩那里才去，不然先停到旁边，不挡着后面的人
TEST_F(CoordinatorTest, EnterToAnotherPanelSpot)
{
    for (const bool panel_front : {false, true})
    {
        for (const bool spot_front : {false, true})
        {
            in = RideCoordinator::Input();
            in.exit_clear = in.out_of_door = in.panel_free = in.people_present = true;
            in.door = DoorState::CLOSED;
            in.control = Control::ARM;
            in.panel_spot = 2;
            in.panel_in_the_way = panel_front;
            in.spot_in_the_way = spot_front;
            coordinator.start(2, false);
            run_until(State::WAIT_CALL);
            in.door = DoorState::OPEN;
            run_until(State::ENTERING);
            const bool direct = !panel_front || spot_front;
            EXPECT_EQ(coordinator.is_to_panel(), direct);
            EXPECT_EQ(moves.back(), direct ? Move::TO_CABIN_PANEL : Move::TO_CABIN);
            EXPECT_EQ(coordinator.get_panel_spot(), direct ? 2 : -1);
        }
    }
}

// 去按楼层的路上，要去的地方有人站过来了：换一个还按得到的，不停下来等他。都没有了才请他让
TEST_F(CoordinatorTest, ChangePanelSpot)
{
    in.control = Control::ARM;
    in.in_cabin = true;
    navigation_ok = false;
    coordinator.start(2, true);
    run_until(State::GO_PANEL);
    EXPECT_EQ(options.back(), 0);
    in.panel_spot = 1;
    run(0.5);
    EXPECT_EQ(options.back(), 0); // 走过去的不算
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::GO_PANEL);
    EXPECT_EQ(moves.back(), Move::TO_CABIN_PANEL);
    EXPECT_EQ(options.back(), 1);
    EXPECT_FALSE(said(Prompt::GO_FIRST));
    in.panel_taken = true;
    run_until(State::WAIT_FLOOR);
    EXPECT_TRUE(said(Prompt::GO_FIRST));
}

// 要停到门的正前方才按得到，门开着又有人在进出：等他们走完
TEST_F(CoordinatorTest, WaitBeforePressingInTheWay)
{
    in.control = Control::ARM;
    in.in_cabin = in.panel_in_the_way = in.people_moving = true;
    in.panel_spot = 2;
    in.door = DoorState::OPEN;
    coordinator.start(2, true);
    run(6.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.people_moving = false;
    run_until(State::GO_PANEL);
    EXPECT_EQ(options.back(), 2);
}

// 能通信的不用去面板前面；进去的路上通信好了，进去以后也不用按了
TEST_F(CoordinatorTest, NoNeedToPress)
{
    in.panel_free = true;
    enter_cabin();
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    in.control = Control::ARM;
    in.in_cabin = false;
    in.out_of_door = true;
    in.door = DoorState::CLOSED;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    EXPECT_TRUE(coordinator.is_to_panel());
    in.control = Control::LINK;
    run_until(State::WAIT_FLOOR);
    run(3.0);
    expect_command(true, false);
    EXPECT_EQ(presses, std::vector<Press>{Press::CALL});
}

// 快走到面板前面时，有人先站过去了：停到别的地方，等他走开再去按。没有别的地方就停在原地等
TEST_F(CoordinatorTest, PanelTakenWhileEntering)
{
    for (const int spot : {2, -1})
    {
        in = RideCoordinator::Input();
        in.exit_clear = in.out_of_door = in.panel_free = true;
        in.door = DoorState::CLOSED;
        in.control = Control::ARM;
        coordinator.start(2, false);
        run_until(State::WAIT_CALL);
        in.door = DoorState::OPEN;
        run_until(State::ENTERING);
        in.in_cabin = in.panel_taken = true;
        in.out_of_door = false;
        in.spot = spot;
        run(1.0);
        EXPECT_EQ(moves.back(), Move::TO_CABIN_PANEL); // 从前面走过去的不算
        run(0.8);
        EXPECT_FALSE(coordinator.is_to_panel() && coordinator.get_state() == State::ENTERING);
        EXPECT_EQ(moves.back(), spot >= 0 ? Move::TO_CABIN : Move::CANCEL);
        run_until(State::WAIT_FLOOR);
        run(5.0);
        EXPECT_EQ(presses.back(), Press::CALL);
        in.panel_taken = false;
        run_until(State::PRESS);
        run_until(State::WAIT_FLOOR);
        EXPECT_EQ(presses.back(), Press::TARGET);
    }
}

// 还在门外时，面板前面就没有位置了：换成去停车位
TEST_F(CoordinatorTest, PanelLostOutside)
{
    in.control = Control::ARM;
    in.panel_free = true;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.spot_taken = true;
    in.spot = 3;
    run(1.8);
    EXPECT_EQ(moves.back(), Move::TO_CABIN);
    EXPECT_EQ(options.back(), 3);
    EXPECT_FALSE(coordinator.is_to_panel());
}

// 去面板前面没有走到位，但是人都进去了：和以前一样，再走过去按。正在转身时电梯被别人叫走了，到下一站再按
TEST_F(CoordinatorTest, PanelNotReached)
{
    in.control = Control::ARM;
    in.panel_free = true;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    navigation_ok = false;
    in.in_cabin = true;
    in.out_of_door = false;
    run_until(State::WAIT_FLOOR);
    navigation_ok = true;
    run_until(State::GO_PANEL);
    run_until(State::PRESS);

    in = RideCoordinator::Input();
    in.exit_clear = in.out_of_door = in.panel_free = true;
    in.door = DoorState::CLOSED;
    in.control = Control::ARM;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    presses.clear();
    in.in_cabin = in.riding = true;
    in.out_of_door = false;
    run(0.3);
    EXPECT_EQ(coordinator.get_state(), State::ENTERING); // 门还开着，不会走
    in.door = DoorState::CLOSED;
    run_until(State::RIDING);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    EXPECT_TRUE(presses.empty());
    in.riding = false;
    in.floor = 1;
    run_until(State::PRESS);
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(presses, std::vector<Press>{Press::TARGET});
}

// 通信断了，没有人按住门：电梯走稳以后往门口挪一点，门一开就能出去。里面有人就不挪，能按住门也不用挪
TEST_F(CoordinatorTest, MoveUpToDoor)
{
    enter_cabin();
    in.front_spot = 3;
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(8.0);
    EXPECT_EQ(options.back(), 0); // 还能按住门
    in.control = Control::NONE;
    in.people_present = true;
    run(2.0);
    EXPECT_EQ(options.back(), 0);
    in.people_present = false;
    run(1.0);
    EXPECT_EQ(moves.back(), Move::TO_DOOR_SIDE);
    EXPECT_EQ(options.back(), 3);
    in.front_spot = -1;
    run(4.0);
    in.riding = false;
    in.floor = 2;
    in.door = DoorState::OPEN;
    run_until(State::DONE);
    EXPECT_EQ(count(Move::CANCEL), 0);
}

// 没有办法操作电梯，又没赶上出去，被关在里面：30 s 以后求助，门再开时照样出去
TEST_F(CoordinatorTest, Stranded)
{
    enter_cabin();
    in.accepted = true;
    run(1.0);
    in.accepted = false;
    in.control = Control::NONE;
    ride_to(2);
    run_until(State::EXITING);
    in.door = DoorState::CLOSED;
    run_until(State::WAIT_DOOR);
    run(25.0);
    EXPECT_FALSE(said(Prompt::HELP));
    run(10.0);
    EXPECT_TRUE(said(Prompt::HELP));
    in.door = DoorState::OPEN;
    run_until(State::DONE);
    EXPECT_FALSE(said(Prompt::RECOVERED)); // 直接说要出来了，不用多说一句
}

// 叫过人以后，电梯又能走了：说一声，不用再来人
TEST_F(CoordinatorTest, StrandedThenMoves)
{
    enter_cabin();
    in.control = Control::NONE;
    in.door = DoorState::CLOSED;
    run(35.0);
    EXPECT_TRUE(said(Prompt::HELP));
    in.control = Control::LINK;
    in.riding = true;
    run(2.0);
    EXPECT_EQ(count(Prompt::RECOVERED), 1);
}

// 到站以后让别人先走，自己没来得及出去门就关了：马上再按，然后等门开，不会没等就又去按
TEST_F(CoordinatorTest, ArmMissesDoor)
{
    in.control = Control::ARM;
    enter_cabin();
    ride_to(2);
    in.traffic.leaving = true;
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    in.traffic.leaving = false;
    in.door = DoorState::CLOSED;
    run(2.5);
    EXPECT_EQ(coordinator.get_state(), State::GO_PANEL);
    run_until(State::WAIT_DOOR);
    const size_t count = presses.size();
    run(4.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_DOOR);
    in.door = DoorState::OPEN;
    run_until(State::DONE);
    EXPECT_EQ(presses.size(), count);
}

// ---------- 轿厢里有人 ----------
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

// 外面的人都要进，一直让就一直坐不上：连着让过两趟，下一趟里面的人出来以后就进，不再等他们都进去
TEST_F(CoordinatorTest, TakeTurn)
{
    pass_full_elevators(2);
    in.people_present = in.people_moving = true; // 外面的人还在往里走
    in.cabin_moving = true;                      // 里面的人正出来
    in.door = DoorState::OPEN;
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.cabin_moving = false;
    run_until(State::ENTERING, 2.0);
    // 坐上以后重新算
    run_until(State::WAIT_FLOOR);
}

// 门边还站着等电梯的人，只是没有迈步，先让他们进
TEST_F(CoordinatorTest, OthersWaiting)
{
    in.waiting_taken = {true, true, false, false}; // 前面两个候梯点都有人，自己排在后面
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::YIELD_ENTER);
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.people_present = in.people_moving = true; // 他们往里走
    in.waiting_taken = {false, false, false, false};
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    in.people_moving = false;
    run_until(State::ENTERING);
}

// 可以设成一直让
TEST_F(CoordinatorTest, AlwaysYield)
{
    RideCoordinator::Params params;
    params.max_yields = 0;
    coordinator = RideCoordinator(params);
    pass_full_elevators(4);
    in.people_present = in.people_moving = true;
    in.door = DoorState::OPEN;
    run(20.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
}

// 更好的位置从候梯点看不到，到门前面看一眼再决定
TEST_F(CoordinatorTest, LookBeforeEntering)
{
    in.spot = 2;
    in.possible_spot = 0;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::LOOK);
    run_until(State::YIELD_ENTER);
    in.spot = in.possible_spot = 1; // 那里有人
    run_until(State::ENTERING);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_LOOK, Move::TO_CABIN}));
    EXPECT_EQ(options.back(), 1);
}

// 让过一趟以后，看到的位置能用就直接进。去看一眼要好几秒，又会被别人占掉
TEST_F(CoordinatorTest, GoodEnough)
{
    pass_full_elevators(1);
    moves.clear();
    in.people_present = false;
    in.spot = 2;
    in.possible_spot = 0;
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_CABIN}));
    EXPECT_EQ(options.back(), 2);
}

// 看到的只有门正前方那个，停在那里会挡路，让过一趟也还是先去看一眼
TEST_F(CoordinatorTest, SpotInTheWay)
{
    pass_full_elevators(1);
    in.people_present = false;
    in.spot = 4;
    in.spot_in_the_way = true;
    in.possible_spot = 0;
    in.door = DoorState::OPEN;
    run_until(State::LOOK);
}

// 到门前面还是看不清位置空不空，但是路是通的：看 3 s 就进去，边走边看，不能当成满了
TEST_F(CoordinatorTest, SpotHardToSee)
{
    in.spot = -1;
    in.possible_spot = 1;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::LOOK);
    run_until(State::YIELD_ENTER);
    run_until(State::ENTERING);
    EXPECT_EQ(options.back(), 1);
    EXPECT_FALSE(said(Prompt::WAIT_NEXT));
}

// 满了就放电梯走，等下一趟，不占着门
TEST_F(CoordinatorTest, CabinFull)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    in.people_present = true;
    in.spot = in.possible_spot = -1;
    run_until(State::LET_GO);
    EXPECT_TRUE(said(Prompt::WAIT_NEXT));
    run(1.0);
    EXPECT_FALSE(command.active);
    in.door = DoorState::CLOSED;
    run(3.0);
    in.car_away = true;
    run_until(State::WAIT_CALL);
    // 下一趟有位置
    in.car_away = in.people_present = false;
    in.spot = in.possible_spot = 0;
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
}

// 走到一半位置被人占了：有别的就换一个，没有就退回来
TEST_F(CoordinatorTest, SpotTaken)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.spot_taken = true;
    in.spot = 3;
    run(1.0);
    EXPECT_EQ(options.back(), 0); // 从前面走过去，挡住一下不算
    run(0.8);
    in.spot_taken = false;
    EXPECT_EQ(coordinator.get_state(), State::ENTERING);
    EXPECT_EQ(options.back(), 3);
    in.spot_taken = true;
    in.spot = in.possible_spot = -1;
    run(1.8);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
}

// 已经走到门中间了，位置才被人占了：按住门退出去，不然门会把自己关在里面
TEST_F(CoordinatorTest, BackOutOfDoorway)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.out_of_door = false;
    in.people_present = in.spot_taken = true;
    in.spot = in.possible_spot = -1;
    run(1.8);
    EXPECT_EQ(coordinator.get_state(), State::STEP_OUT);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
    EXPECT_FALSE(said(Prompt::STEP_OUT)); // 没有挡着谁，不用说
    expect_command(false, true);
    in.people_present = in.spot_taken = false;
    in.spot = in.possible_spot = 0;
    run_until(State::YIELD_ENTER);
    run_until(State::WAIT_FLOOR);
}

// 退出来的路上门还是关了，电梯走了：跟着坐，不会一直想往外走
TEST_F(CoordinatorTest, CarriedAwayWhileWaiting)
{
    coordinator.start(2, false);
    run(1.0);
    in.in_cabin = true;
    in.out_of_door = false;
    in.riding = true;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::RIDING);
    in.riding = false;
    in.floor = 2;
    run(3.0);
    in.door = DoorState::OPEN;
    run_until(State::DONE);
}

// 人多，往里走时一再被挡住：不算故障。退出来重来也接着计时，一趟电梯最多耽误 30 s 多一点，然后等下一趟
TEST_F(CoordinatorTest, TooCrowdedToEnter)
{
    in.people_present = true;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    for (int lift = 0; lift < 3; ++lift)
    {
        int steps = 0;
        for (; steps < 1000 && coordinator.get_state() != State::LET_GO; ++steps)
        {
            navigation_ok = move != Move::TO_CABIN;
            step();
        }
        EXPECT_EQ(coordinator.get_state(), State::LET_GO);
        EXPECT_GE(count(Move::TO_CABIN), 2 * (lift + 1));
        EXPECT_LT(steps, 450);
        in.door = DoorState::CLOSED;
        in.car_away = true;
        run_until(State::WAIT_CALL);
        in.car_away = false;
        in.door = DoorState::OPEN;
    }
    navigation_ok = true;
    run_until(State::WAIT_FLOOR);
}

// 每次走到门口门就关了，也不算故障，接着叫
TEST_F(CoordinatorTest, DoorClosesBeforeEntering)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    for (int i = 0; i < 6; ++i)
    {
        in.door = DoorState::OPEN;
        run_until(State::ENTERING);
        in.door = DoorState::CLOSED;
        run_until(State::WAIT_CALL);
    }
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
}

// 候梯点站着人就换一个，都有人就停在原地等，不往人堆里挤
TEST_F(CoordinatorTest, WaitingTaken)
{
    in.waiting_taken = {true, false};
    coordinator.start(2, false);
    run(1.0);
    EXPECT_EQ(options.back(), 1);
    in.waiting_taken = {true, true};
    run(1.5);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    EXPECT_EQ(moves.back(), Move::CANCEL);
}

// 自己还在门中间的话，就算都有人也要先走开
TEST_F(CoordinatorTest, NeverStopInDoorway)
{
    in.out_of_door = false;
    in.waiting_taken = {true, true};
    coordinator.start(2, false);
    run(2.5);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
    EXPECT_EQ(count(Move::CANCEL), 0);
    in.out_of_door = true;
    run(1.5);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
}

// 中途停靠时，里面的人要下，自己正好挡着：先出来，等他走了再进去
TEST_F(CoordinatorTest, StepOut)
{
    enter_cabin();
    in.near_door = in.in_the_way = true;
    in.spot_in_the_way = true; // 两边都站着人，没有别的地方可以挪
    in.exit_clear = false;     // 他就站在旁边，路不算空，但是自己往外走就行
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    in.people_present = in.people_moving = in.doorway_busy = true;
    run(1.5);
    in.stuck_time = 0.2; // 还在走，说不定绕得过去
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.stuck_time = 0.5; // 停住了。自己在门的正前方，不等 2 s，也不等门中间没有人
    run_until(State::STEP_OUT, 0.5);
    EXPECT_TRUE(said(Prompt::STEP_OUT));
    EXPECT_FALSE(said(Prompt::GOING)); // 马上要让路，不说自己还没到
    expect_command(false, true);       // 按住门，出来的时候和让人的时候都不会关
    run_until(State::YIELD_ENTER);
    in.people_present = in.people_moving = false;
    in.stuck_time = 0.0;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(count(Move::TO_CABIN), 2);
}

// 想出去让人，门口又站着别人，走不出去：不能一直按住门，十几秒以后就算了，跟着电梯走
TEST_F(CoordinatorTest, StepOutBlocked)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.spot_in_the_way = true;
    in.exit_clear = false;
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    in.people_present = true;
    in.stuck_time = 0.5;
    run_until(State::STEP_OUT);
    move_time = -1000.0;
    run(11.0);
    EXPECT_EQ(coordinator.get_state(), State::STEP_OUT);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    run(1.5);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    run(9.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 1); // 路还堵着，不再试，也不按住门
    expect_command(true, false);
    run(20.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 1); // 里面没有别人，再等也一样
    in.others_inside = true;
    run_until(State::STEP_OUT, 1.0); // 电梯一直不走，是他按着开门键
    run_until(State::WAIT_FLOOR, 13.0);
    in.stuck_time = 0.0; // 自己动过以后重新看人，他站着不动，看不出来了
    in.exit_clear = true;
    run(9.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 2);
    run_until(State::STEP_OUT, 2.0);
    run_until(State::WAIT_FLOOR, 13.0);
    in.others_inside = false;
    in.stuck_time = 0.5;
    run_until(State::STEP_OUT, 1.0); // 路空了，他还过不来
    run_until(State::YIELD_ENTER);
    in.people_present = false;
    in.stuck_time = 0.0;
    run_until(State::WAIT_FLOOR);
    // 到了下一层重新算
    in.exit_clear = false;
    ride_to(3);
    run_until(State::WAIT_FLOOR);
    in.people_present = true;
    in.stuck_time = 0.5;
    run_until(State::STEP_OUT, 5.0);
}

// 出来让人，候梯点旁边站着人，停不到位：已经不挡着门口了，就停在那里，不能一直按住门等导航放弃
TEST_F(CoordinatorTest, StepOutParkNearby)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.spot_in_the_way = true;
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    in.people_present = true;
    in.stuck_time = 0.5;
    run_until(State::STEP_OUT);
    move_time = -1000.0;
    run(6.0);
    in.in_cabin = false;
    in.out_of_door = in.in_front = true; // 出了门，还在门的正前方
    run(20.0);
    EXPECT_EQ(coordinator.get_state(), State::STEP_OUT);
    in.in_front = false;
    run(0.2);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_ENTER);
    EXPECT_EQ(moves.back(), Move::CANCEL);
}

// 停在旁边也可能挡着，比如他推着轮椅。自己出得去才出去
TEST_F(CoordinatorTest, StepOutForWheelchair)
{
    enter_cabin();
    in.near_door = true;
    in.exit_clear = false;
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    in.people_present = true;
    in.stuck_time = 5.0;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.exit_clear = in.doorway_busy = true;
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR); // 别人正从门里过，先等他们过去
    in.doorway_busy = false;
    run_until(State::STEP_OUT, 1.0);
}

// 没有看到人想出去，但是门开了又关、关了又开，电梯一直不走：多半是有人在按开门键，出去看看。一次停靠只出去一次
TEST_F(CoordinatorTest, DoorKeepsOpening)
{
    enter_cabin();
    in.near_door = in.others_inside = true;
    ride_to(1);
    run_until(State::WAIT_FLOOR);
    for (int i = 0; i < 8 && coordinator.get_state() == State::WAIT_FLOOR; ++i)
    {
        in.door = DoorState::OPEN;
        run(6.0);
        in.door = DoorState::CLOSED;
        run(2.0);
    }
    EXPECT_EQ(count(Prompt::STEP_OUT), 1);
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    run(60.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 1);
    // 到了下一层重新算
    ride_to(3);
    run_until(State::WAIT_FLOOR);
    run(9.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 1);
    run(3.0);
    EXPECT_EQ(count(Prompt::STEP_OUT), 2);
}

// 没有挡着，就留在原地
TEST_F(CoordinatorTest, StopOnTheWay)
{
    enter_cabin();
    ride_to(1);
    in.people_present = in.people_moving = true;
    in.stuck_time = 5.0;
    run(15.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_FLOOR);
    in.people_present = in.people_moving = false;
    in.stuck_time = 0.0;
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(moves.size(), 3U);
}

// 自己到了，停在门口，后面的人也要下，过不来：不等他们先走，自己先出去
TEST_F(CoordinatorTest, GoFirstWhenInFront)
{
    enter_cabin();
    in.near_door = in.in_the_way = true;
    in.people_present = in.people_moving = true;
    ride_to(2);
    run(5.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    in.stuck_time = 1.0; // 刚停下，说不定他自己走得过去
    run(2.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    in.stuck_time = 3.0;
    run_until(State::EXITING, 1.0);
    run_until(State::DONE);
}

// 出门出到一半又被人堵住，请他让一下
TEST_F(CoordinatorTest, AskInDoorway)
{
    enter_cabin();
    ride_to(2);
    run_until(State::EXITING);
    move_time = -20.0; // 走得比平时慢
    run(7.0);
    EXPECT_FALSE(said(Prompt::MAKE_WAY)); // 没有人，说了也没有用
    in.people_present = true;
    run(1.0);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    run_until(State::DONE);
    EXPECT_TRUE(said(Prompt::THANKS));
}

// 到站以后有人一直挡着：提示，等 30 s，放电梯走，跟着坐一趟回来再出去
TEST_F(CoordinatorTest, ExitBlocked)
{
    enter_cabin();
    in.exit_clear = false;
    in.people_present = true;
    ride_to(2);
    run(20.0);
    EXPECT_EQ(coordinator.get_state(), State::YIELD_EXIT);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    EXPECT_EQ(count(Move::TO_EXIT), 0);
    run_until(State::LET_GO);
    EXPECT_TRUE(said(Prompt::STAY_IN));
    step();
    EXPECT_FALSE(command.active);
    ride_to(0);
    in.exit_clear = true;
    in.people_present = false;
    run_until(State::WAIT_FLOOR);
    ride_to(2);
    run_until(State::DONE);
    EXPECT_TRUE(said(Prompt::THANKS));
}

// 旁边的人一直不让，路窄一点但是过得去：请他让几秒，还不让就慢慢出去
TEST_F(CoordinatorTest, SqueezeOut)
{
    enter_cabin();
    in.exit_clear = false;
    in.exit_tight = true;
    in.people_present = true;
    ride_to(2);
    run_until(State::YIELD_EXIT);
    run(5.0);
    EXPECT_TRUE(said(Prompt::MAKE_WAY));
    EXPECT_EQ(count(Move::TO_EXIT), 0);
    run_until(State::DONE);
    EXPECT_EQ(count(Move::TO_EXIT), 1);
    EXPECT_FALSE(said(Prompt::STAY_IN));
}

// 来回好几趟都出不去，放弃
TEST_F(CoordinatorTest, NeverGetOut)
{
    enter_cabin();
    in.exit_clear = false;
    in.people_present = true;
    ride_to(2);
    for (int i = 0; i < 10000 && coordinator.is_active(); ++i)
    {
        in.door = coordinator.get_state() == State::LET_GO ? DoorState::CLOSED : DoorState::OPEN;
        step();
    }
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
    EXPECT_EQ(coordinator.get_reason(), "cannot leave the cabin");
}

// ---------- 说话 ----------
// 没有别人时只说三句：进去时说去几楼，快到了说一声，门一开就说要出来
TEST_F(CoordinatorTest, SayWhenAlone)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    run(1.0);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::ENTERING})); // 开始往里走的时候就说了
    run_until(State::WAIT_FLOOR);
    in.accepted = in.arriving = true;
    ride_to(2);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::ENTERING, Prompt::ARRIVING}));
    run_until(State::YIELD_EXIT);
    run(0.2);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::ENTERING, Prompt::ARRIVING, Prompt::EXITING}));
    EXPECT_EQ(count(Move::TO_EXIT), 0); // 先说，再动
    run_until(State::DONE);
    EXPECT_EQ(prompts.size(), 3U);
}

// 轿厢里有人：中途停靠时说自己还没到，快到了先说一声，到了直接说要出去，不请站着不动的人先走
TEST_F(CoordinatorTest, SayToPassengers)
{
    enter_cabin();
    in.accepted = true;
    in.people_present = true;
    run(5.0);
    EXPECT_FALSE(said(Prompt::GOING)); // 还在上来的那一层，进来时刚说过
    ride_to(1);
    run(8.0);
    EXPECT_EQ(count(Prompt::GOING), 1);
    EXPECT_FALSE(said(Prompt::ARRIVING));
    in.arriving = true;
    prompts.clear();
    ride_to(2);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::ARRIVING}));
    in.arriving = false;
    run_until(State::DONE);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::ARRIVING, Prompt::EXITING}));
}

// 没有选上楼层，不一定会在那里停，就不说快到了
TEST_F(CoordinatorTest, SayNothingWhenNotSelected)
{
    enter_cabin();
    in.arriving = true;
    ride_to(2);
    EXPECT_FALSE(said(Prompt::ARRIVING));
}

// 到了以后等别人走了很久，动身前再说一遍；没等多久就不重复
TEST_F(CoordinatorTest, SayAgainAfterWaiting)
{
    enter_cabin();
    ride_to(2);
    in.people_present = in.people_moving = true;
    run(12.0);
    EXPECT_EQ(count(Prompt::EXITING), 1);
    EXPECT_TRUE(said(Prompt::GO_FIRST));
    in.people_present = in.people_moving = false;
    run_until(State::EXITING);
    EXPECT_EQ(count(Prompt::EXITING), 2);
}

// 机械臂伸出来之前先提醒，按第二下时刚说过，不重复
TEST_F(CoordinatorTest, SayBeforePressing)
{
    in.control = Control::ARM;
    arm_ok = false;
    coordinator.start(2, false);
    run_until(State::PRESS);
    run(0.1);
    EXPECT_EQ(presses.size(), 1U);
    EXPECT_EQ(prompts, (std::vector<Prompt>{Prompt::PRESS_CALL}));
    run(7.5);
    EXPECT_EQ(presses.size(), 2U);
    EXPECT_EQ(prompts.size(), 1U);
}

// ---------- 请人代按 ----------
TEST_F(CoordinatorTest, WholeTripByPerson)
{
    in.control = Control::PERSON;
    enter_cabin();
    ride_to(1);
    run(3.0);
    ride_to(2);
    run_until(State::DONE);
    for (const Prompt prompt : {Prompt::CALL, Prompt::SELECT_FLOOR, Prompt::GOING, Prompt::THANKS})
    {
        EXPECT_TRUE(said(prompt));
    }
}

TEST_F(CoordinatorTest, AskPerson)
{
    in.control = Control::PERSON;
    enter_cabin();
    in.door = DoorState::CLOSED;
    run(2.0);
    in.riding = true;
    run(8.0);
    in.riding = false;
    in.floor_known = false;
    run(12.0);
    EXPECT_TRUE(said(Prompt::OPEN_DOOR)); // 门一直不开
    in.door = DoorState::OPEN;
    run(5.0);
    EXPECT_FALSE(said(Prompt::TELL_FLOOR));
    in.floor_lost = true;
    run(3.0);
    EXPECT_TRUE(said(Prompt::TELL_FLOOR));
    in.floor_known = true;
    in.floor = 2;
    run_until(State::DONE);
}

// 8 s 提醒一次，15 分钟没有电梯来就放弃
TEST_F(CoordinatorTest, NobodyCalls)
{
    in.control = Control::PERSON;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    const size_t before = prompts.size();
    run(80.0);
    EXPECT_NEAR(static_cast<double>(prompts.size() - before), 10.0, 1.0);
    run(830.0);
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
    EXPECT_EQ(coordinator.get_reason(), "the elevator does not come");
}

// ---------- 不管用哪种办法都一样 ----------
// 在轿厢里接到任务，车头没有朝着门：先掉头，再看门
TEST_F(CoordinatorTest, FaceDoor)
{
    in.in_cabin = true;
    in.facing_door = false;
    coordinator.start(2, true);
    run(6.0);
    EXPECT_EQ(count(Move::TO_CABIN), 1);
    EXPECT_EQ(options.back(), -1);
    EXPECT_TRUE(in.facing_door);
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(count(Move::TO_CABIN), 1);
}

// 没有人也一直进不去，退回来重试 3 次以后放弃，不会没完没了
TEST_F(CoordinatorTest, CannotEnter)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    for (int i = 0; i < 3000 && coordinator.is_active(); ++i)
    {
        navigation_ok = move != Move::TO_CABIN;
        step();
    }
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
    EXPECT_EQ(coordinator.get_reason(), "cannot enter the cabin");
    EXPECT_EQ(count(Move::TO_CABIN), 4);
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

// 正要出去门就关了：不算失败，等门再开
TEST_F(CoordinatorTest, DoorClosesInFront)
{
    enter_cabin();
    ride_to(2);
    for (int i = 0; i < 6; ++i)
    {
        run_until(State::EXITING);
        navigation_ok = false;
        in.door = DoorState::CLOSED;
        run(5.0);
        EXPECT_EQ(coordinator.get_state(), State::WAIT_DOOR);
        navigation_ok = true;
        in.door = DoorState::OPEN;
    }
    run_until(State::DONE);
}

// 到站以后没来得及出去，电梯又走了，回来再出去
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

// 电梯一直不走，放弃
TEST_F(CoordinatorTest, ElevatorDoesNotMove)
{
    enter_cabin();
    run(310.0);
    EXPECT_EQ(coordinator.get_state(), State::FAILED);
    EXPECT_EQ(coordinator.get_reason(), "the elevator does not move");
}

// IMU 和气压计都坏了，也没有通信：靠门判断，门开以后等楼层管理认出楼层
TEST_F(CoordinatorTest, Blind)
{
    enter_cabin();
    in.accepted = true;
    run(0.5);
    in.can_feel = in.accepted = false;
    in.control = Control::NONE;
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

// 坐到一半升降传感器都坏了，也改成看门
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

// 测距传感器全坏：立刻取消导航，求助；恢复以后接着走
TEST_F(CoordinatorTest, PauseAndResume)
{
    coordinator.start(2, false);
    run(1.0);
    in.out_of_door = false;
    in.can_move = false;
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::PAUSED);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    EXPECT_TRUE(said(Prompt::HELP));
    // 停在门中间才按住门，免得被夹；在别的地方不占着电梯
    EXPECT_TRUE(command.active);
    in.out_of_door = true;
    run(20.0);
    EXPECT_FALSE(command.active);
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
    EXPECT_EQ(count(Prompt::RECOVERED), 3); // 每次恢复都说一声，路过的人不用再管它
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

TEST_F(CoordinatorTest, Cancel)
{
    coordinator.start(2, false);
    run(1.0);
    coordinator.cancel();
    run(0.2);
    EXPECT_EQ(moves.back(), Move::CANCEL);
    EXPECT_FALSE(coordinator.is_active());
    EXPECT_FALSE(command.active);
}

// ---------- 倒着进 ----------
// 背对着门等，倒着进去，出来直接往前走
TEST_F(BackwardTest, WholeTrip)
{
    in.car_away = true;
    coordinator.start(2, false);
    run(1.0);
    EXPECT_FALSE(command.active); // 还在路上
    run(1.0);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
    expect_command(false, false); // 走到了，正在转身。电梯在别的楼层，就先叫，还不用按住门
    run_until(State::WAIT_CALL);
    run(1.0);
    expect_command(false, true);
    in.car_away = false;
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    ride_to(2);
    run_until(State::DONE);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_CABIN, Move::TO_EXIT}));
    EXPECT_EQ(backward, (std::vector<bool>{true, true, false}));
}

// 电梯就在这一层：先叫的话门会开着等它转身，所以转好了再叫
TEST_F(BackwardTest, CallAfterTurning)
{
    coordinator.start(2, false);
    run(2.5);
    EXPECT_EQ(coordinator.get_state(), State::GO_WAITING);
    EXPECT_FALSE(command.active);
    run_until(State::WAIT_CALL);
    step();
    expect_command(false, true);
}

// 没有开这个功能，或者看不到身后，就和原来一样
TEST_F(BackwardTest, CannotSeeBack)
{
    in.can_see_back = false;
    enter_cabin();
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_CABIN}));
    EXPECT_EQ(backward, (std::vector<bool>{false, false}));
}

TEST_F(CoordinatorTest, BackwardIsOff)
{
    in.can_see_back = in.back_to_door = true;
    enter_cabin();
    EXPECT_EQ(std::count(backward.begin(), backward.end(), true), 0);
}

// 等着的时候看不到身后了：转过来，还是正着进。闪一下不算
TEST_F(BackwardTest, LoseSightWhileWaiting)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.can_see_back = false;
    run(1.0);
    in.can_see_back = true;
    run(3.0);
    EXPECT_EQ(coordinator.get_state(), State::WAIT_CALL);
    in.can_see_back = false;
    run_until(State::GO_WAITING);
    EXPECT_FALSE(backward.back());
    run_until(State::WAIT_CALL);
    in.can_see_back = true; // 又看得到了，也不用再转回去
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_WAITING, Move::TO_CABIN}));
    EXPECT_EQ(backward, (std::vector<bool>{true, false, false}));
}

// 倒着进的时候看不到身后了：先出来，转过来再进
TEST_F(BackwardTest, LoseSightWhileEntering)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    EXPECT_TRUE(backward.back());
    run(0.5);
    in.out_of_door = false; // 到门口了
    in.can_see_back = false;
    run_until(State::STEP_OUT);
    EXPECT_EQ(moves.back(), Move::TO_WAITING);
    EXPECT_FALSE(backward.back());
    expect_command(false, true); // 出来以前按住门
    run_until(State::ENTERING);
    EXPECT_FALSE(backward.back());
    run_until(State::WAIT_FLOOR);
    // 已经进去了就不管
    enter_cabin();
}

// 用机械臂：按完转过身在门边等；门马上就开的话，正对着面板，直接正着进去，不在门外转
TEST_F(BackwardTest, ByArm)
{
    in.control = Control::ARM;
    coordinator.start(2, false);
    run(10.0);
    run_until(State::WAIT_CALL);
    run(3.0);
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_BESIDE, Move::TO_CABIN}));
    EXPECT_EQ(backward, (std::vector<bool>{false, true, true}));
}

// 直接去轿厢里的面板前面，也是倒着进。没有别人时停得离门的中线近一些；里面有人、外面还有人等着，就停在靠边的位置，给他们留路
TEST_F(BackwardTest, EnterToPanel)
{
    in.control = Control::ARM;
    in.panel_free = true;
    for (const auto& [people, waiting] : {std::pair{false, false}, std::pair{true, false}, std::pair{false, true}})
    {
        in.people_present = people;
        in.waiting_taken = {false, waiting};
        in.in_cabin = in.back_to_door = false;
        in.out_of_door = true;
        in.door = DoorState::CLOSED;
        moves.clear();
        backward.clear();
        coordinator.start(2, false);
        run(10.0);
        run_until(State::WAIT_CALL);
        run(3.0);
        in.door = DoorState::OPEN;
        run_until(State::PRESS);
        EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_BESIDE, Move::TO_CABIN_PANEL}));
        EXPECT_EQ(backward, (std::vector<bool>{false, true, true}));
        EXPECT_EQ(options.back(), people || waiting ? 0 : 1);
    }
}

// 没有按到，还是回到原来那个位置对准
TEST_F(BackwardTest, LineUpAgain)
{
    in.control = Control::ARM;
    in.panel_free = true;
    coordinator.start(2, false);
    run(10.0);
    run_until(State::WAIT_CALL);
    run(3.0);
    in.door = DoorState::OPEN;
    run_until(State::PRESS);
    arm_ok = false;
    run_until(State::GO_PANEL);
    EXPECT_EQ(moves.back(), Move::TO_CABIN_PANEL);
    EXPECT_EQ(options.back(), 1);
    EXPECT_FALSE(backward.back());
}

TEST_F(BackwardTest, ByArmFromPanel)
{
    in.control = Control::ARM;
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_HALL_PANEL, Move::TO_CABIN}));
    EXPECT_EQ(backward, (std::vector<bool>{false, false}));
}

// 中途出来让人：往前走出来，等他走了再倒着进去，前后都不用掉头
TEST_F(BackwardTest, StepOut)
{
    enter_cabin();
    in.near_door = in.in_the_way = in.spot_in_the_way = in.others_inside = in.people_present = true;
    ride_to(1);
    in.stuck_time = 3.0;
    run_until(State::STEP_OUT);
    EXPECT_TRUE(backward.back());
    in.near_door = in.in_the_way = in.spot_in_the_way = in.others_inside = in.people_present = false;
    in.stuck_time = 0.0;
    run_until(State::WAIT_FLOOR);
    EXPECT_EQ(moves, (std::vector<Move>{Move::TO_WAITING, Move::TO_CABIN, Move::TO_WAITING, Move::TO_CABIN}));
    EXPECT_EQ(backward, (std::vector<bool>{true, true, true, true}));
}

// 要去的位置被人占了，换一个，还是倒着进
TEST_F(BackwardTest, SpotTaken)
{
    coordinator.start(2, false);
    run_until(State::WAIT_CALL);
    in.door = DoorState::OPEN;
    run_until(State::ENTERING);
    in.spot = 1;
    in.spot_taken = true;
    run(2.0);
    EXPECT_EQ(options.back(), 1);
    EXPECT_TRUE(backward.back());
}
