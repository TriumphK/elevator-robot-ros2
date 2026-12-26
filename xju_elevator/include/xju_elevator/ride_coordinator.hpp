#pragma once

#include <algorithm>
#include <string>

#include "xju_elevator/doorway_monitor.hpp"

namespace xju_elevator
{
/*
    乘电梯的流程，机器人不能按按钮，由现场的人代按
    ---人优先：门口或轿厢里有人在走动时一律等待；站着不动的，多等一会儿；路不通只提示，不硬挤
    ---不在目标楼层时留在原地，中途停靠不受影响
    ---传感器都坏到不能走时停在原地求助，恢复以后根据当时的情况接着走
    ---IMU 和气压计都坏了：门关上就当作电梯在走，门打开以后再判断是几楼
*/
class RideCoordinator
{
public:
    struct Params
    {
        double yield_time = 1.5;          // 周围没人时，安静这么久就可以走 s
        double person_delay = 4.0;        // 有人但是站着不动，等这么久再走 s
        double door_open_time = 0.5;      // 门开了多久才算开 s
        double door_closed_time = 1.0;    // 门关了多久才算关 s
        double ask_open_time = 6.0;       // 到站后门多久没开就请人按开门 s
        double look_time = 2.0;           // 到了候梯点，停多久以后开始看门 s
        double settle_time = 1.0;         // 停稳以后等楼层判断的时间 s
        double prompt_period = 8.0;       // 同一句提示隔多久重复 s
        double prompt_gap = 2.5;          // 不同的提示之间至少隔多久 s
        double call_timeout = 900.0;      // 一直等不到电梯，多久以后放弃 s
        double ride_timeout = 300.0;      // 在轿厢里一直不走，多久以后放弃 s
        double help_timeout = 600.0;      // 求助以后多久没有恢复就放弃 s
        int max_retries = 3;              // 进梯、出梯、去候梯点，各允许失败几次
        int max_pauses = 5;               // 求助几次以后放弃
    };

    enum class State
    {
        IDLE,
        GO_WAITING,     // 去候梯点
        WAIT_CALL,      // 等电梯来
        YIELD_ENTER,    // 门开了，让人先出来
        ENTERING,
        WAIT_FLOOR,     // 在轿厢里，等电梯动
        RIDING,
        IDENTIFY,       // 停了，但是不确定是几楼
        WAIT_DOOR,      // 到了，等门开
        YIELD_EXIT,     // 门开了，让人先走
        EXITING,
        PAUSED,         // 传感器坏了，停在原地求助
        DONE,
        FAILED
    };

    enum class Prompt
    {
        NONE,
        CALL,
        GO_FIRST,
        ENTERING,
        CABIN_FULL,
        SELECT_FLOOR,
        NOT_MY_FLOOR,
        OPEN_DOOR,
        TELL_FLOOR,
        EXITING,
        MAKE_WAY,
        HELP,
        THANKS
    };

    enum class Move
    {
        NONE,
        TO_WAITING,
        TO_CABIN,
        TO_EXIT,
        CANCEL
    };

    enum class MoveResult
    {
        NONE,
        SUCCEEDED,
        FAILED
    };

    struct Input
    {
        double dt = 0.1;
        // 楼层
        int floor = 0;
        bool floor_known = true;      // 楼层确定，而且地图已经换好
        bool floor_busy = false;      // 正在换地图，很快就好
        bool floor_ask = false;       // 自己判断不出来，要问人
        // 升降
        bool can_feel = true;         // IMU 和气压计至少有一个能用
        bool riding = false;
        // 位置
        bool in_cabin = false;        // 整个机器人都在轿厢里
        bool out_of_door = false;     // 已经完全出了电梯门
        bool facing_door = true;      // 在轿厢里时车头朝着门
        // 看
        bool can_move = true;         // 测距传感器和里程计能用
        DoorState door = DoorState::UNKNOWN;
        bool people_present = false;
        bool people_moving = false;
        bool enter_clear = false;
        bool exit_clear = false;
        // 导航的结果，只报一次
        MoveResult move_result = MoveResult::NONE;
    };

    struct Output
    {
        Move move = Move::NONE;
        Prompt prompt = Prompt::NONE;
    };

    RideCoordinator() = default;

    explicit RideCoordinator(const Params& params): params(params)
    {
    }

    State get_state() const
    {
        return state;
    }

    int get_target() const
    {
        return target;
    }

    // 失败的原因
    const std::string& get_reason() const
    {
        return reason;
    }

    bool is_active() const
    {
        return state != State::IDLE && state != State::DONE && state != State::FAILED;
    }

    static const char* get_state_name(State state)
    {
        static const char* names[] = {"IDLE",      "GO_WAITING", "WAIT_CALL",  "YIELD_ENTER", "ENTERING",
                                      "WAIT_FLOOR", "RIDING",     "IDENTIFY",   "WAIT_DOOR",   "YIELD_EXIT",
                                      "EXITING",    "PAUSED",     "DONE",       "FAILED"};
        return names[static_cast<int>(state)];
    }

    // 开始乘梯。已经在轿厢里的话直接等电梯动
    void start(int target, bool in_cabin)
    {
        this->target = target;
        reason.clear();
        waiting_retries = enter_retries = exit_retries = pauses = 0;
        last_prompt = Prompt::NONE;
        prompt_time = 1e9;
        call_time = 0.0;
        door_time = 0.0;
        door = DoorState::UNKNOWN;
        if (in_cabin)
        {
            enter(State::WAIT_FLOOR);
        }
        else
        {
            enter(State::GO_WAITING);
            next_move = Move::TO_WAITING;
        }
    }

    void cancel()
    {
        next_move = is_active() ? Move::CANCEL : Move::NONE;
        enter(State::IDLE);
    }

    Output update(const Input& in)
    {
        Output out;
        state_time += in.dt;
        prompt_time += in.dt;
        out.move = next_move;
        next_move = Move::NONE;
        update_door(in);
        if (!is_active())
        {
            return out;
        }
        if (state != State::PAUSED && !in.can_move)
        {
            pause(out);
        }

        switch (state)
        {
            case State::GO_WAITING:
                if (in.move_result == MoveResult::SUCCEEDED)
                {
                    waiting_retries = 0;
                    door = DoorState::UNKNOWN;    // 路上看到的不算
                    enter(State::WAIT_CALL);
                }
                else if (in.move_result == MoveResult::FAILED && retry(waiting_retries, "cannot reach the waiting pose"))
                {
                    out.move = Move::TO_WAITING;
                }
                break;

            case State::WAIT_CALL:
                call_time += in.dt;
                // 刚停下来时定位还没有对准，过 look_time 再看门
                if (door == DoorState::OPEN && state_time > params.look_time)
                {
                    enter(State::YIELD_ENTER);
                }
                else if (call_time > params.call_timeout)
                {
                    fail("the elevator does not come");
                }
                else
                {
                    say(out, Prompt::CALL);
                }
                break;

            case State::YIELD_ENTER:
                if (door == DoorState::CLOSED)
                {
                    enter(State::WAIT_CALL);    // 没赶上，重新请人按
                }
                else if (yield(in, out, in.enter_clear, Prompt::CABIN_FULL))
                {
                    say(out, Prompt::ENTERING, true);
                    enter(State::ENTERING);
                    out.move = Move::TO_CABIN;
                }
                break;

            case State::ENTERING:
                // 整个车都进去了就算成功，停得偏一点没有关系
                if (in.move_result == MoveResult::SUCCEEDED || (in.move_result == MoveResult::FAILED && in.in_cabin))
                {
                    enter_retries = 0;
                    enter(State::WAIT_FLOOR);
                }
                else if (in.move_result == MoveResult::FAILED && retry(enter_retries, "cannot enter the cabin"))
                {
                    // 被人挡住或者门关了，退回候梯点重来。次数在真正进去以后才清零
                    enter(State::GO_WAITING);
                    out.move = Move::TO_WAITING;
                }
                break;

            case State::WAIT_FLOOR:
                face_door(in, out);
                if (in.riding)
                {
                    enter(State::RIDING);
                }
                else if (!in.floor_known)
                {
                    enter(State::IDENTIFY);
                }
                else if (in.floor == target && state_time > 1.0)
                {
                    enter(State::WAIT_DOOR);
                }
                else if (!in.can_feel && door == DoorState::CLOSED)
                {
                    blind = true;
                    enter(State::RIDING);
                }
                else if (state_time > params.ride_timeout)
                {
                    fail("the elevator does not move");
                }
                else
                {
                    say(out, Prompt::SELECT_FLOOR);
                }
                break;

            case State::RIDING:
                update_riding(in, out);
                break;

            case State::IDENTIFY:
                face_door(in, out);
                if (in.riding)
                {
                    enter(State::RIDING);
                }
                else if (in.floor_known)
                {
                    arrive(in, out);
                }
                else if (in.floor_ask)
                {
                    say(out, Prompt::TELL_FLOOR);
                }
                else if (door != DoorState::OPEN && state_time > params.ask_open_time)
                {
                    say(out, Prompt::OPEN_DOOR);    // 门开了才看得到标签和外面的样子
                }
                break;

            case State::WAIT_DOOR:
                face_door(in, out);
                if (in.riding)
                {
                    enter(State::RIDING);    // 没来得及出去，电梯又走了
                }
                else if (!in.floor_known)
                {
                    enter(State::IDENTIFY);
                }
                else if (in.floor != target)
                {
                    enter(State::WAIT_FLOOR);
                }
                else if (door == DoorState::OPEN)
                {
                    enter(State::YIELD_EXIT);
                }
                else if (state_time > params.ask_open_time)
                {
                    say(out, Prompt::OPEN_DOOR);
                }
                break;

            case State::YIELD_EXIT:
                if (is_leaving(in))
                {
                    enter(State::RIDING);
                }
                else if (door == DoorState::CLOSED)
                {
                    // 门关了，电梯可能去别的楼层
                    enter(in.can_feel ? State::WAIT_DOOR : State::WAIT_FLOOR);
                }
                else if (!in.floor_known || in.floor != target)
                {
                    enter(State::WAIT_DOOR);    // 门开着时发现楼层不对
                }
                else if (yield(in, out, in.exit_clear, Prompt::MAKE_WAY))
                {
                    say(out, Prompt::EXITING, true);
                    enter(State::EXITING);
                    out.move = Move::TO_EXIT;
                }
                break;

            case State::EXITING:
                if (is_leaving(in))
                {
                    enter(State::RIDING);    // 还没有出去电梯就走了
                    out.move = Move::CANCEL;
                }
                else if (in.move_result == MoveResult::SUCCEEDED ||
                         (in.move_result == MoveResult::FAILED && in.out_of_door))
                {
                    say(out, Prompt::THANKS, true);
                    enter(State::DONE);
                }
                else if (in.move_result == MoveResult::FAILED && retry(exit_retries, "cannot leave the cabin"))
                {
                    enter(in.in_cabin ? State::YIELD_EXIT : State::EXITING);
                    // 已经走到门口了就接着往外走，不要停在门中间
                    out.move = in.in_cabin ? Move::NONE : Move::TO_EXIT;
                }
                break;

            case State::PAUSED:
                if (in.can_move)
                {
                    resume(in, out);
                }
                else if (state_time > params.help_timeout)
                {
                    fail("sensors do not recover");
                }
                else
                {
                    say(out, Prompt::HELP);
                }
                break;

            default:
                break;
        }
        return out;
    }

private:
    // 电梯带着机器人走了。门还开着时电梯不会动，这时候说在动是传感器错了
    bool is_leaving(const Input& in) const
    {
        return in.riding && in.in_cabin && door != DoorState::OPEN;
    }

    // 没有朝着门就看不到门（在轿厢里才接到任务，或者出去时被打断），回停车点掉个头。失败了过一会儿再试
    void face_door(const Input& in, Output& out)
    {
        if (in.in_cabin && !in.facing_door && !in.riding && !in.people_moving && state_time > turn_time)
        {
            turn_time = state_time + 30.0;
            out.move = Move::TO_CABIN;
        }
    }

    void enter(State value)
    {
        state = value;
        state_time = 0.0;
        turn_time = 1.0;
        calm_time = 0.0;
        settle_time = 0.0;
        if (state != State::RIDING)
        {
            blind = false;
        }
    }

    void fail(const std::string& why)
    {
        reason = why;
        enter(State::FAILED);
    }

    // 还能再试返回 true
    bool retry(int& count, const std::string& why)
    {
        if (++count <= params.max_retries)
        {
            return true;
        }
        fail(why);
        return false;
    }

    // 门的状态要持续一段时间才算数
    void update_door(const Input& in)
    {
        if (in.door != seen_door)
        {
            seen_door = in.door;
            door_time = 0.0;
        }
        door_time += in.dt;
        if ((seen_door == DoorState::OPEN && door_time >= params.door_open_time) ||
            (seen_door == DoorState::CLOSED && door_time >= params.door_closed_time))
        {
            door = seen_door;
        }
    }

    // 同一句隔 prompt_period 重复，不同的隔 prompt_gap
    void say(Output& out, Prompt prompt, bool force = false)
    {
        if (force || prompt_time >= (prompt == last_prompt ? params.prompt_period : params.prompt_gap))
        {
            out.prompt = prompt;
            last_prompt = prompt;
            prompt_time = 0.0;
        }
    }

    // 礼让，返回 true 表示可以走了
    bool yield(const Input& in, Output& out, bool clear, Prompt blocked)
    {
        if (in.people_moving)
        {
            calm_time = 0.0;
        }
        else
        {
            calm_time += in.dt;
        }
        if (calm_time < (in.people_present ? params.person_delay : params.yield_time))
        {
            if (in.people_present)
            {
                say(out, Prompt::GO_FIRST);
            }
            return false;
        }
        if (!clear)
        {
            say(out, blocked);
        }
        return clear;
    }

    void update_riding(const Input& in, Output& out)
    {
        if (blind)
        {
            if (in.can_feel && in.riding)
            {
                blind = false;    // 传感器恢复了
            }
            else if (door == DoorState::OPEN)
            {
                // 楼层管理也看着门，给它一点时间重新判断楼层
                settle_time += in.dt;
                if (settle_time >= params.settle_time && !in.floor_busy)
                {
                    in.floor_known ? arrive(in, out) : enter(State::IDENTIFY);
                }
            }
            else if (state_time > params.ride_timeout)
            {
                fail("the door does not open");
            }
            else if (state_time > 60.0)
            {
                say(out, Prompt::OPEN_DOOR);
            }
            return;
        }
        if (in.riding)
        {
            settle_time = 0.0;
            return;
        }
        if (!in.can_feel && settle_time == 0.0 && door != DoorState::OPEN)
        {
            blind = true;    // 坐到一半升降传感器坏了，改成看门
            return;
        }
        // 停稳了，等楼层判断和换地图
        settle_time += in.dt;
        if (settle_time < params.settle_time || in.floor_busy)
        {
            return;
        }
        if (in.floor_known)
        {
            arrive(in, out);
        }
        else
        {
            enter(State::IDENTIFY);
        }
    }

    // 停稳而且知道是几楼了
    void arrive(const Input& in, Output& out)
    {
        if (in.floor == target)
        {
            enter(State::WAIT_DOOR);
        }
        else
        {
            say(out, Prompt::NOT_MY_FLOOR, true);
            enter(State::WAIT_FLOOR);
        }
    }

    void pause(Output& out)
    {
        if (++pauses > params.max_pauses)
        {
            fail("sensors fail again and again");
        }
        else
        {
            was_leaving = state == State::EXITING;
            enter(State::PAUSED);
            say(out, Prompt::HELP, true);
        }
        out.move = Move::CANCEL;
    }

    // 传感器恢复了，按现在的位置接着走
    void resume(const Input& in, Output& out)
    {
        if (in.in_cabin)
        {
            enter(in.riding ? State::RIDING : !in.floor_known ? State::IDENTIFY : State::WAIT_FLOOR);
        }
        else if (was_leaving)
        {
            enter(State::EXITING);
            out.move = Move::TO_EXIT;
        }
        else
        {
            enter(State::GO_WAITING);
            out.move = Move::TO_WAITING;
        }
    }

    Params params;
    State state = State::IDLE;
    int target = -1;
    std::string reason;
    Move next_move = Move::NONE;
    double state_time = 0.0;
    double turn_time = 1.0;    // 这个阶段过了多久可以掉头
    double calm_time = 0.0;
    double settle_time = 0.0;
    double call_time = 0.0;
    int waiting_retries = 0;
    int enter_retries = 0;
    int exit_retries = 0;
    int pauses = 0;
    bool was_leaving = false;
    bool blind = false;    // 没有升降传感器，靠门判断
    DoorState seen_door = DoorState::UNKNOWN;
    DoorState door = DoorState::UNKNOWN;
    double door_time = 0.0;
    Prompt last_prompt = Prompt::NONE;
    double prompt_time = 1e9;
};
} // namespace xju_elevator
