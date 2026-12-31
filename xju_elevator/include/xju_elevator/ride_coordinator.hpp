#pragma once

#include <algorithm>
#include <string>
#include <vector>

#include "xju_elevator/doorway_monitor.hpp"

namespace xju_elevator
{
/*
    乘电梯的流程，全部由机器人自己完成
    ---操作电梯有三种办法：和电梯通信、用机械臂按按钮、请人代按。哪种能用就用哪种，中途可以换
    ---人优先：门口或轿厢里有人在走动时一律等待；站着不动的，还在候梯的，多等一会儿；路不通只提示，不硬挤
    ---一直让会一直坐不上，所以连着让过几趟以后按先来后到：里面的人出来了就进。让几趟可以改，也可以一直让
    ---轿厢里没有合适的位置就等下一趟；停在门口挡了别人的路，就先出来让一让
    ---按住门有时间限制，等太久就放电梯走，回头再来，不耽误别人。整个车身一进来、一出去就放开，不等停好
    ---不在目标楼层时留在原地，中途停靠不受影响
    ---传感器都坏到不能走时停在原地求助，恢复以后根据当时的情况接着走
    ---IMU 和气压计都坏了，又没有电梯报告的状态：门关上就当作电梯在走，门打开以后再判断是几楼
    ---用机械臂时没有人请电梯等着，门开几秒就关，所以跟着人进出：在门边等，不往远处退。里面的人出来了、前面没有人正在进，
       就紧跟着进；到站了，正往外走的先走，然后马上跟着出去；出去让人也只退到门边，他一出来就倒回去
    ---可以倒着进：等电梯时就转过身，背对着门，倒进去以后正好朝着门，不用在轿厢里掉头，出来时直接往前走
       要看得到身后才这样做；看不到了就转回来，正着进
*/
class RideCoordinator
{
public:
    struct Params
    {
        double yield_time = 1.5;       // 周围没人时，安静这么久就可以走 s
        double person_delay = 4.0;     // 有人但是站着不动，等这么久再走 s
        double door_open_time = 0.5;   // 门开了多久才算开 s
        double door_closed_time = 1.0; // 门关了多久才算关 s
        double door_lost_time = 3.0;   // 在门边等时，多久看不清门，就不再当作开着 s
        double ask_open_time = 6.0;    // 到站后门多久没开，就要按开门 s
        double door_missed_time = 1.0; // 没来得及出去，门又关了，多久就再按 s
        double look_time = 2.0;        // 到了候梯点，停多久以后开始看门 s
        double clear_time = 1.0;       // 站在门前面时，里面的人动了多久就退开 s
        double settle_time = 1.0;      // 停稳以后等楼层判断的时间 s
        double stuck_time = 2.0;       // 里面的人往外走，停在半路这么久，就是被自己挡住了 s
        double front_time = 0.3;    // 自己停在门的正前方时，他一停住就让，这么久就算停住了 s
        double open_timeout = 10.0; // 门开着，没有人进出，电梯却这么久都不走，也当作挡住了人 s
        double doorway_calm = 0.5; // 门中间多久没有人，才算没有人进出 s
        double enter_calm = 0.8;   // 按先来后到进去时，轿厢里的人安静多久就可以走 s
        double cut_in_time = 1.5; // 往里走时，要去的地方被人挡住多久才算被占了，从前面走过去的不算 s
        double full_time = 3.0;       // 看了这么久都没有空位置，才算满了 s
        double taken_time = 1.0;      // 要去的地方被人站着多久，就换一个 s
        double hold_timeout = 30.0;   // 一次最多按住门多久 s
        double let_go_time = 6.0;     // 放电梯走以后，门关上多久才再叫 s。每多一次就多等一些
        double lost_time = 3.0;       // 在轿厢里没法选楼层，多久以后出去等 s
        double stranded_time = 30.0;  // 没有办法操作电梯，被关在轿厢里多久以后求助 s
        double press_gap = 2.0;       // 没按到的话隔多久再按 s
        double turn_timeout = 4.0;    // 出去之前最多花多久转到朝着门 s
        double ride_turn_delay = 3.0; // 电梯走了多久，才算走稳了 s
        double back_lost_time = 2.0;  // 背对着门，看不到身后多久，就转过来正着进 s
        bool enter_backward = false;  // 倒着进轿厢
        bool enter_to_panel = true;   // 用机械臂时，进去直接停到按钮面板前面，马上按
        int alone_panel = 1;          // 倒着进、没有别人时，停在第几个地方按
        double panel_time = 4.0;      // 按完先在面板前面等多久 s，电梯可能就在这一层
        bool follow_people = true;    // 没有人请电梯等着时，在门边等，紧跟着前面的人进出
        double react_time = 1.2;      // 轿厢里有人，门开了多久还没有往外走，才当作他不下 s
        double follow_time = 0.15;    // 前面的人都走完了，过多久就跟上 s
        double block_time = 3.0;      // 在门边等时，门中间的人停了多久，就退开 s
        double held_up_time = 1.0;    // 从里面出来的人被自己挡住，过多久就退开 s
        double ask_panel_time = 5.0;  // 有人站在面板前面，多久以后请他让一下 s
        double ask_way_time = 5.0;    // 往外走，多久还没有出门，就请人让一下 s
        double squeeze_time = 5.0;   // 出不去，请人让了多久还没有让开，就只留一半的余量出去 s
        double step_out_time = 12.0; // 出去让人，在轿厢里多久还走不出去，就不出去了 s
        double park_out_time = 20.0; // 出去让人，已经出了门，多久还停不到位，就停在那里 s
        double recall_time = 60.0;   // 用机械臂按过以后，多久没有动静就再按 s
        double hurry_ratio = 0.3;    // 没有人按住门时，让人的时间缩短到几成
        double prompt_period = 8.0;  // 同一句提示隔多久重复 s
        double prompt_gap = 2.5;     // 不同的提示之间至少隔多久 s
        double call_timeout = 900.0; // 一直等不到电梯，多久以后放弃 s
        double ride_timeout = 300.0; // 在轿厢里一直不走，也出不去，多久以后放弃 s
        double help_timeout = 600.0; // 求助以后多久没有恢复就放弃 s
        int max_yields = 2;          // 连着让了几趟，下一趟就不再等外面的人都进去。0 是一直让
        int max_retries = 3;         // 进梯、出梯、去候梯点、去面板，各允许失败几次
        int max_presses = 2;         // 每次走到面板前面，最多按几下
        int max_exits = 5;           // 到站以后被挡住出不去，最多来回几趟
        int max_pauses = 5;          // 求助几次以后放弃
    };

    enum class State
    {
        IDLE,
        GO_PANEL,    // 用机械臂时，去按钮面板前面
        PRESS,       // 用机械臂按按钮
        GO_WAITING,  // 去候梯点
        WAIT_CALL,   // 等电梯来
        YIELD_ENTER, // 门开了，让人先出来，再看里面有没有位置
        LOOK,        // 从候梯点看不全，到门前面看一眼
        ENTERING,
        WAIT_FLOOR, // 在轿厢里，等电梯动
        RIDING,
        IDENTIFY,   // 停了，但是不确定是几楼
        WAIT_DOOR,  // 到了，等门开
        YIELD_EXIT, // 门开了，让人先走
        EXITING,
        STEP_OUT, // 挡了别人的路，或者没法选楼层，先出去
        LET_GO,   // 不耽误别人，放电梯走
        PAUSED,   // 传感器坏了，停在原地求助
        DONE,
        FAILED
    };

    // 现在能用什么办法操作电梯
    enum class Control
    {
        NONE,
        LINK,  // 和电梯通信
        ARM,   // 机械臂按按钮
        PERSON // 请人代按
    };

    // 说什么。顺序和 get_prompt_name 一致
    enum class Prompt
    {
        NONE,
        ENTERING,   // 要进去了，去几楼
        GOING,      // 中途停靠，还没到
        ARRIVING,   // 快到了，要出去
        EXITING,    // 到了，要出去
        PRESS_CALL, // 机械臂要伸出来了
        PRESS_FLOOR,
        GO_FIRST,
        WAIT_NEXT,
        STEP_OUT,
        GET_OFF, // 没法选楼层，先出去等
        MAKE_WAY,
        ASK_PANEL, // 有人一直站在按钮面板前面
        STAY_IN,
        THANKS,
        HELP,
        RECOVERED,
        // 请人代按时才有
        CALL,
        SELECT_FLOOR,
        OPEN_DOOR,
        TELL_FLOOR
    };

    enum class Move
    {
        NONE,
        TO_WAITING, // option 是第几个候梯点
        TO_LOOK,
        TO_BESIDE,    // option 是门边第几个位置，跟着人进出时在那里等
        TO_CABIN,     // option 是第几个停车位，-1 是就在原地朝着门
        TO_DOOR_SIDE, // 去第 option 个停车位，但是朝着门的方向停，准备出去
        BACK_IN,      // 想出去让人，没有出去成，倒回刚才停的地方
        TO_EXIT,
        TO_HALL_PANEL,  // option 是 1 就走得准一些，刚才没有按到时用
        TO_CABIN_PANEL, // option 是 1 就停得离门的中线近一些，倒着进、没有别人时用
        CANCEL
    };

    // 导航和机械臂的结果
    enum class MoveResult
    {
        NONE,
        SUCCEEDED,
        FAILED
    };

    // 机械臂按哪个按钮
    enum class Press
    {
        NONE,
        CALL,  // 厅外的呼梯键
        TARGET // 目标楼层
    };

    // 通信时要电梯怎样，一直有效，直到下一次改变
    struct Command
    {
        bool active = false;
        bool to_target = false; // true 去目标楼层，false 来机器人现在这一层
        bool hold_door = false;
    };

    struct Input
    {
        double dt = 0.1;
        Control control = Control::LINK;
        // 楼层
        int floor = 0;
        bool floor_known = true; // 楼层确定，而且地图已经换好
        bool floor_busy = false; // 正在换地图，很快就好
        bool floor_lost = false; // 试过了还是判断不出来
        // 升降
        bool can_feel = true; // IMU、气压计、电梯报告的状态，至少有一个能用
        bool riding = false;
        bool arriving = false; // 过了前一层，再停就是目标楼层
        // 电梯报告的状态，没有通信时都是 false
        bool accepted = false;  // 接受了机器人要去的楼层
        bool car_away = false;  // 轿厢不在这一层
        bool car_ready = false; // 轿厢在这一层，门开着
        // 位置
        bool in_cabin = false;      // 整个机器人都在轿厢里
        bool clear_of_door = false; // 在轿厢里，车身也都过了门口，门关上碰不到
        bool out_of_door = false;   // 已经完全出了电梯门
        bool in_doorway = false;    // 车身有一截在门的位置，门关不上
        bool facing_door = true;    // 在轿厢里时车头朝着门
        bool turn_clear = true;     // 在轿厢里，原地转到朝着门，离旁边的人够远
        bool turn_tight = true;     // 只有一半那么远，转得过来
        bool in_the_way = false;    // 在轿厢里，停在门的正前方，别人不好进出
        bool near_door = false;     // 在轿厢里，停的位置靠近门，里面的人要从旁边过
        bool in_front = false;      // 在厅外，站在门的正前方：看得清里面，但是会挡着出来的人
        bool at_door = false;       // 在厅外，紧挨着门停在正前面，别人进不去也出不来
        bool beside_door = false;   // 在厅外，就在门边，车头或者车尾正对着门，直着走就进得去
        bool back_to_door = false;  // 在厅外，车尾朝着电梯
        bool near_goal = false;     // 已经走到要去的地方，最多还差转身
        bool rolling = false;       // 刚走到，车还在往前、往后滑
        // 看
        bool can_move = true;      // 测距传感器和里程计能用
        bool can_see_back = false; // 看得到身后，可以倒着走
        DoorState door = DoorState::UNKNOWN;
        bool people_present = false;
        bool people_moving = false;
        bool cabin_moving = false;    // 只看轿厢里，有没有人在动
        bool others_inside = false;   // 轿厢里除了自己还有人，看不到身后时也当作有
        double stuck_time = 0.0;      // 轿厢里有人想出去，走到一半停住多久了，0 是没有 s
        bool doorway_busy = false;    // 门中间有人
        bool cabin_occupied = false;  // 在厅外看，轿厢里有人
        int spot = 0;                 // 第一个空的停车位，-1 是没有
        bool spot_in_the_way = false; // 这个停车位在门的正前方，停在那里会挡路
        int possible_spot = 0;        // 第一个空的，或者看不到的停车位，-1 是没有
        bool spot_taken = false;      // 正在去的停车位，或者按钮面板前面，被人占了
        int front_spot = -1;          // 在轿厢里时，比现在离门更近的空位置，-1 是没有
        bool exit_clear = false;
        bool exit_tight = false;                       // 两边只留一半的余量，出得去
        bool door_clear = false;                       // 门外站着人，不过走得到门中间
        std::vector<bool> waiting_taken{false, false}; // 每个候梯点有没有站着人
        std::vector<bool> beside_taken{false, false};  // 门边的每个位置有没有站着人
        bool goal_taken = false;                       // 正在去的位置上站着人
        bool panel_taken = false; // 按钮面板前面站着人，在厅外看厅外的，在轿厢里看轿厢里的
        bool panel_free = false;  // 在厅外看，轿厢里的面板前面空着，去得了
        int panel_spot = 0;       // 轿厢里按得到按钮的地方有几个，现在用第几个
        bool panel_in_the_way = false; // 那个地方在门的正前方，别人不好进出
        bool facing_panel = false;     // 在轿厢里，就停在面板前面，朝着它，不用挪就按得到

        DoorwayMonitor::Traffic traffic; // 门口的人往哪边走
        // 导航和机械臂的结果，各只报一次
        MoveResult move_result = MoveResult::NONE;
        MoveResult press_result = MoveResult::NONE;
    };

    struct Output
    {
        Move move = Move::NONE;
        int option = 0;
        bool backward = false; // 去候梯点、门前面时，停成背对着门；进轿厢时，倒着进去
        Press press = Press::NONE;
        Prompt prompt = Prompt::NONE;
        Command command;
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

    // 正在去第几个停车位
    int get_spot() const
    {
        return spot;
    }

    // 正在往轿厢里的按钮面板前面走，不是去停车位
    bool is_to_panel() const
    {
        return to_panel;
    }

    // 在轿厢里按按钮，停在第几个地方，或者正要去第几个地方。没有要按就返回 -1
    int get_panel_spot() const
    {
        const bool entering = state == State::ENTERING && to_panel;
        const bool pressing = panel_inside && (state == State::GO_PANEL || state == State::PRESS);
        return entering || pressing ? panel_option : -1;
    }

    // 请站在面板前面的人让了，还没有让开：只留一半的余量就去按
    bool is_panel_tight() const
    {
        return tight_panel;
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
        static const char* names[] = {"IDLE",        "GO_PANEL",  "PRESS",      "GO_WAITING", "WAIT_CALL",
                                      "YIELD_ENTER", "LOOK",      "ENTERING",   "WAIT_FLOOR", "RIDING",
                                      "IDENTIFY",    "WAIT_DOOR", "YIELD_EXIT", "EXITING",    "STEP_OUT",
                                      "LET_GO",      "PAUSED",    "DONE",       "FAILED"};
        return names[static_cast<int>(state)];
    }

    // 在 config/elevator_voice.yaml 里的名字
    static const char* get_prompt_name(Prompt prompt)
    {
        static const char* names[] = {
            "",         "entering",  "going",     "arriving", "exiting",      "press_call", "press_floor",
            "go_first", "wait_next", "step_out",  "get_off",  "make_way",     "ask_panel",  "stay_in",
            "thanks",   "help",      "recovered", "call",     "select_floor", "open_door",  "tell_floor"};
        return names[static_cast<int>(prompt)];
    }

    // 开始乘梯。已经在轿厢里的话直接选楼层
    void start(int target, bool in_cabin)
    {
        *this = RideCoordinator(params);
        this->target = target;
        enter(in_cabin ? State::WAIT_FLOOR : State::GO_WAITING);
        just_started = !in_cabin;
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
        enter_time += in.dt;
        exit_time += in.dt;
        miss_time += in.dt;
        out.move = next_move;
        next_move = Move::NONE;
        turning = turning && in.move_result == MoveResult::NONE;
        update_door(in);
        count_visit(in);
        if (!is_active())
        {
            return out;
        }
        if (state != State::PAUSED && !in.can_move)
        {
            pause(out);
        }
        if (just_started && state == State::GO_WAITING)
        {
            just_started = false;
            call_elevator(in, out);
        }
        if (is_back_lost(in))
        {
            face_elevator(in, out);
            check_idle(in);
            out.command = get_command(in);
            return out;
        }

        switch (state)
        {
            case State::GO_PANEL:
                update_go_panel(in, out);
                break;
            case State::PRESS:
                update_press(in, out);
                break;

            case State::GO_WAITING:
                update_go_waiting(in, out);
                break;
            case State::WAIT_CALL:
                update_wait_call(in, out);
                break;
            case State::YIELD_ENTER:
                update_yield_enter(in, out);
                break;
            case State::LOOK:
                hold_time += in.dt;
                if (in.move_result != MoveResult::NONE || is_taken(in, in.goal_taken) ||
                    hold_time > params.hold_timeout)
                {
                    // 门前面站着人的话，就在现在的地方看
                    out.move = in.move_result == MoveResult::NONE ? Move::CANCEL : Move::NONE;
                    looked = true;
                    enter(State::YIELD_ENTER);
                }
                break;
            case State::ENTERING:
                update_entering(in, out);
                break;

            case State::WAIT_FLOOR:
                check_aside(in, out);
                update_wait_floor(in, out);
                break;
            case State::RIDING:
                check_aside(in, out);
                update_riding(in, out);
                break;
            case State::IDENTIFY:
                update_identify(in, out);
                break;
            case State::WAIT_DOOR:
                update_wait_door(in, out);
                break;
            case State::YIELD_EXIT:
                update_yield_exit(in, out);
                break;
            case State::EXITING:
                update_exiting(in, out);
                break;
            case State::STEP_OUT:
                update_step_out(in, out);
                break;
            case State::LET_GO:
                update_let_go(in, out);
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
        turning = turning && (out.move == Move::NONE || out.move == Move::TO_CABIN || out.move == Move::TO_DOOR_SIDE ||
                              out.move == Move::BACK_IN); // 改去别的地方，或者停下了，就不是在挪了
        check_idle(in);
        out.command = get_command(in);
        return out;
    }

private:
    // ---------- 厅外 ----------
    // 用机械臂时先去按呼梯键，否则直接去候梯点
    void call_elevator(const Input& in, Output& out)
    {
        if (in.control == Control::ARM)
        {
            go_panel(in, out, false);
        }
        else
        {
            go_waiting(in, out);
        }
    }

    void go_waiting(const Input& in, Output& out)
    {
        if (must_follow(in) && waiting_retries == 0 && find_free(in.beside_taken, 0) >= 0)
        {
            go_front(in, out); // 离门远了来不及进
            return;
        }
        enter(State::GO_WAITING);
        move_to_waiting(in, out);
    }

    // 找一个没有人的候梯点。去不了的话，下次从后面一个找起
    void move_to_waiting(const Input& in, Output& out)
    {
        looked = to_front = false;
        waiting = std::max(0, find_free(in.waiting_taken, waiting_retries));
        out.move = Move::TO_WAITING;
        out.option = waiting;
        out.backward = backward = wants_backward(in);
    }

    // 用机械臂叫的电梯没有人按住门，在门边或者门的正前方等，门开了直接进去
    void go_front(const Input& in, Output& out)
    {
        enter(State::GO_WAITING);
        to_front = true;
        out.backward = backward = wants_backward(in);
        out.move = Move::TO_LOOK;
        if (must_follow(in))
        {
            out.move = Move::TO_BESIDE;
            out.option = std::max(0, find_free(in.beside_taken, 0));
        }
    }

    // 等电梯的时候要不要转过身，背对着门
    bool wants_backward(const Input& in) const
    {
        return params.enter_backward && in.can_see_back;
    }

    // 背对着门等着，或者正在倒着进，却看不到身后了
    bool is_back_lost(const Input& in)
    {
        const bool outside = state == State::GO_WAITING || state == State::WAIT_CALL || state == State::YIELD_ENTER ||
                             state == State::LOOK || (state == State::ENTERING && !in.in_cabin);
        back_time = outside && backward && !in.can_see_back ? back_time + in.dt : 0.0;
        return back_time > params.back_lost_time;
    }

    // 转过来朝着电梯，还是正着进。已经倒到门口的，先出来
    void face_elevator(const Input& in, Output& out)
    {
        back_time = 0.0;
        if (state == State::ENTERING)
        {
            back_out(in, out);
        }
        else if (to_front)
        {
            go_front(in, out);
        }
        else
        {
            go_waiting(in, out);
        }
    }

    // 从第 first 个找起，第一个没有人的。都有人返回 -1
    static int find_free(const std::vector<bool>& taken, int first)
    {
        const int count = static_cast<int>(taken.size());
        for (int i = first; i < first + count; ++i)
        {
            if (!taken[i % count])
            {
                return i % count;
            }
        }
        return -1;
    }

    // 别的候梯点还站着人，多半也在等这部电梯，只是还没有迈步
    bool is_anyone_waiting(const Input& in) const
    {
        for (size_t i = 0; i < in.waiting_taken.size(); ++i)
        {
            if (in.waiting_taken[i] && (to_front || static_cast<int>(i) != waiting))
            {
                return true;
            }
        }
        return false;
    }

    bool is_waiting_taken(const Input& in) const
    {
        return !to_front && waiting < static_cast<int>(in.waiting_taken.size()) && in.waiting_taken[waiting];
    }

    void update_go_waiting(const Input& in, Output& out)
    {
        if (is_leaving(in))
        {
            enter(State::RIDING); // 还没退出来门就关了，被电梯带走了，先跟着坐
            out.move = Move::CANCEL;
        }
        else if (in.move_result == MoveResult::SUCCEEDED)
        {
            waiting_retries = 0;
            door = DoorState::UNKNOWN; // 路上看到的不算
            enter(State::WAIT_CALL);
        }
        else if (to_front && (pressed || must_follow(in)) && door == DoorState::OPEN)
        {
            enter(State::YIELD_ENTER); // 门几秒就关，不用等走到位
        }
        else if (in.move_result == MoveResult::FAILED)
        {
            if (in.traffic.near && !in.in_doorway && !in.in_cabin)
            {
                door = DoorState::UNKNOWN;
                enter(State::WAIT_CALL); // 旁边有人，多半是被挡住了，不算故障，就在这里等
            }
            else if (retry(waiting_retries, "cannot reach the waiting pose"))
            {
                go_waiting(in, out);
            }
        }
        else if (is_taken(in, in.out_of_door && (in.goal_taken || is_waiting_taken(in))))
        {
            // 那里站着人，换一个。都有人就停在现在的地方等，不往人堆里挤。人还在门口就先走开，不能停在门中间
            if (find_free(in.waiting_taken, 0) >= 0)
            {
                go_waiting(in, out);
            }
            else
            {
                out.move = Move::CANCEL;
                door = DoorState::UNKNOWN;
                enter(State::WAIT_CALL);
            }
        }
    }

    void update_wait_call(const Input& in, Output& out)
    {
        call_time += in.dt;
        hold_time = in.car_ready ? hold_time + in.dt : 0.0;
        // 刚停下来时定位还没有对准，过 look_time 再看门。刚按完按钮的话早就停好了
        // 没有办法选楼层时，门开了也不进去
        if (door == DoorState::OPEN && (at_panel || state_time > params.look_time) && in.control != Control::NONE)
        {
            enter(State::YIELD_ENTER);
        }
        else if (in.at_door && state_time > params.look_time)
        {
            go_waiting(in, out); // 停在门的正前面，会挡着人进出，先让开
        }
        else if (call_time > params.call_timeout)
        {
            fail("the elevator does not come");
        }
        else if (hold_time > params.hold_timeout)
        {
            enter(State::LET_GO); // 电梯说门开着，自己却一直看不到
        }
        else if (in.control == Control::ARM && state_time > params.look_time &&
                 (!pressed || state_time > params.recall_time))
        {
            if (in.panel_taken)
            {
                free_time = 0.0;
                wait_panel(in, out);
            }
            else if ((free_time += in.dt) > params.taken_time / 2.0)
            {
                go_panel(in, out, false);
            }
        }
        else if (at_panel && state_time > params.panel_time)
        {
            go_front(in, out); // 电梯在别的楼层，把面板让出来
        }
        else if (in.control == Control::PERSON)
        {
            say(out, Prompt::CALL);
        }
    }

    void update_yield_enter(const Input& in, Output& out)
    {
        hold_time += in.dt;
        if (door == DoorState::CLOSED || in.control == Control::NONE)
        {
            let_go_count += must_follow(in) ? 1 : 0; // 没有坐上，也算让了一趟
            pressed = false;                         // 没赶上，重新叫
            if (in.in_front && in.control != Control::ARM)
            {
                go_waiting(in, out);
            }
            else
            {
                enter(State::WAIT_CALL);
            }
            return;
        }
        if (must_follow(in))
        {
            go_in_behind(in, out);
            return;
        }
        if (std::max(hold_time, visit_time) > params.hold_timeout)
        {
            let_go(in, out, Prompt::WAIT_NEXT);
            return;
        }
        if (in.in_front && in.people_moving && state_time > params.clear_time)
        {
            pressed = false;     // 等他出来，门多半已经关了
            go_waiting(in, out); // 站在门前面，里面有人要出来，退到旁边让他
            return;
        }
        // 已经让过几趟了，这一趟里面的人出来以后就进，不再等外面的人都进去
        enter_calm_time = in.cabin_moving ? 0.0 : enter_calm_time + in.dt;
        if (params.max_yields > 0 && let_go_count >= params.max_yields && enter_calm_time > params.enter_calm &&
            in.spot >= 0)
        {
            start_entering(in, in.spot, out);
            return;
        }
        if (!is_calm(in, out))
        {
            return;
        }
        // 已经让过一趟的，看到的位置能用就不去看了，这几秒里又会被别人占掉
        const bool good_enough = let_go_count > 0 && in.spot >= 0 && !in.spot_in_the_way;
        if (in.possible_spot != in.spot && !good_enough && !looked && can_hold(in))
        {
            enter(State::LOOK); // 还有更好的位置，但是看不到，去门前面看一眼
            out.move = Move::TO_LOOK;
            out.backward = backward = wants_backward(in);
        }
        else if (in.spot >= 0)
        {
            start_entering(in, in.spot, out);
        }
        else if (in.possible_spot >= 0 && (!can_hold(in) || (full_time += in.dt) > params.full_time))
        {
            // 没有人按住门，来不及先看一眼；或者到门前面看了一会儿，还是看不清：路是通的，边走边看
            start_entering(in, in.possible_spot, out);
        }
        else if (in.possible_spot < 0 && (full_time += in.dt) > params.full_time)
        {
            let_go(in, out, Prompt::WAIT_NEXT); // 里面没有位置了
        }
    }

    // 没有人请电梯等着，门几秒就关：不退开，里面的人出来了、前面没有人正在进，就紧跟着进
    void go_in_behind(const Input& in, Output& out)
    {
        if (give_way(in, out) || lose_door())
        {
            return;
        }
        get_beside(in, out);
        const DoorwayMonitor::Traffic& people = in.traffic;
        // 自己已经在门口了，别人也过不去，再让谁都走不了
        const bool blocking = in.in_doorway;
        const bool coming =
            people.is_coming_out() || people.held_up || (in.doorway_busy && !people.passing_in && !blocking);
        // 连着让过几趟了，就不等外面的人都进去，跟着一起进
        const bool going = people.going_in && !blocking && (params.max_yields <= 0 || let_go_count < params.max_yields);
        gone_time = coming ? 0.0 : gone_time + in.dt;
        if (gone_time < params.follow_time || going || (in.cabin_occupied && door_time < params.react_time))
        {
            if (coming || going)
            {
                say(out, Prompt::GO_FIRST);
            }
        }
        else if (in.spot >= 0 || in.possible_spot >= 0)
        {
            start_entering(in, in.spot >= 0 ? in.spot : in.possible_spot, out);
        }
        else if ((full_time += in.dt) > (blocking ? params.cut_in_time : params.full_time))
        {
            if (blocking)
            {
                back_out(in, out); // 里面没有位置，不停在门口
            }
            else
            {
                let_go(in, out, Prompt::WAIT_NEXT);
            }
        }
    }

    // 还没有在门边站好就去站好：离得远，或者刚按完按钮还没有转过来。让人的这几秒里正好去。车头、车尾哪一头离得近就用哪一头对着门
    void get_beside(const Input& in, Output& out)
    {
        lining_up = lining_up && in.move_result == MoveResult::NONE;
        const int place = find_free(in.beside_taken, 0);
        if (!in.beside_door && !lining_up && place >= 0)
        {
            lining_up = true;
            out.move = Move::TO_BESIDE;
            out.option = place;
            out.backward = backward = wants_backward(in) && in.back_to_door;
        }
    }

    // 出来的人停在门口走不过去，或者有人一直站在门中间，多半是被自己挡住了，退到候梯点
    bool give_way(const Input& in, Output& out)
    {
        const bool stopped = in.doorway_busy && !in.traffic.is_coming_out() && !in.traffic.going_in;
        block_time = in.traffic.held_up || (in.in_front && stopped) ? block_time + in.dt : 0.0;
        if (block_time < (in.traffic.held_up ? params.held_up_time : params.block_time))
        {
            return false;
        }
        pressed = false; // 等他出来，门多半已经关了
        enter(State::GO_WAITING);
        move_to_waiting(in, out);
        return true;
    }

    // 被人挡着，好一会儿看不清门了，多半已经关了，重新叫
    bool lose_door()
    {
        if (seen_door != DoorState::UNKNOWN || door_time < params.door_lost_time)
        {
            return false;
        }
        pressed = false;
        door = DoorState::UNKNOWN;
        enter(State::WAIT_CALL);
        return true;
    }

    // 背对着门就倒着进，进去以后正好朝着门。朝着门的话，转身要的时间一样，就先进去再转
    void start_entering(const Input& in, int where, Output& out)
    {
        backward = wants_backward(in) && in.back_to_door;
        selected = false;
        if (enter_time > params.prompt_period)
        {
            enter_time = 0.0;
            say(out, Prompt::ENTERING, true); // 刚说过就不重复
        }
        enter(State::ENTERING);
        go_spot(where, out);
        // 只剩门的正前方按得到时，旁边还有停车位的话先停过去，不挡着后面的人
        if (params.enter_to_panel && in.control == Control::ARM && in.panel_free &&
            (!in.panel_in_the_way || in.spot_in_the_way))
        {
            // 要自己按楼层，直接停到面板前面。倒着进、又没有别人时，停得离门的中线近一些：不用给谁留路，少绕、少转一点。
            // 正着进是斜着走过来的，本来就顺路，不用改
            to_panel = true;
            panel_option =
                backward && !in.people_present && !is_anyone_waiting(in) ? params.alone_panel : in.panel_spot;
            out.move = Move::TO_CABIN_PANEL;
            out.option = panel_option;
        }
    }

    void go_spot(int where, Output& out)
    {
        to_panel = false;
        spot = where;
        out.move = Move::TO_CABIN;
        out.option = spot;
        out.backward = backward;
    }

    void update_entering(const Input& in, Output& out)
    {
        selected = selected || (in.clear_of_door && in.accepted); // 一进来就选了楼层，还没有停好
        // 整个车都进去了就算成功，停得偏一点没有关系
        if (in.move_result == MoveResult::SUCCEEDED || (in.move_result == MoveResult::FAILED && in.in_cabin))
        {
            get_in();
            if (to_panel && in.move_result == MoveResult::SUCCEEDED && in.control == Control::ARM && in.floor_known)
            {
                prepare_press(true); // 已经在面板前面了，直接按
                enter(State::PRESS);
            }
        }
        else if (is_leaving(in))
        {
            // 还没有停好电梯就走了。去停车位的接着停好；去按钮面板前面的，别人按了楼层，先不用去了
            get_in();
            enter(State::RIDING);
            turning = !to_panel;
            out.move = to_panel ? Move::CANCEL : Move::NONE;
        }
        else if (door == DoorState::CLOSED && !in.in_cabin)
        {
            let_go_count += must_follow(in) ? 1 : 0;
            call_elevator(in, out); // 没赶上，重新叫
        }
        else if (must_follow(in) && is_anyone_coming(in))
        {
            out.move = Move::CANCEL; // 还没有到门口，里面又有人要出来，先让他
            enter(State::YIELD_ENTER);
        }
        else if (in.move_result == MoveResult::FAILED)
        {
            // 被人挡住不算故障，退回去重来。没有人也走不进去才算，次数在真正进去以后才清零
            if (in.people_present || in.traffic.near || retry(enter_retries, "cannot enter the cabin"))
            {
                back_out(in, out);
            }
        }
        else if (is_taken(in, in.in_cabin ? to_panel && is_panel_lost(in) : in.spot_taken, params.cut_in_time))
        {
            // 位置被别人占了，换一个；都没有了就退出来，已经全进来的就停在这里
            taken_time = 0.0;
            if (to_panel && change_panel(in, out))
            {
                return;
            }
            if (in.spot >= 0)
            {
                go_spot(in.spot, out);
            }
            else if (in.in_cabin)
            {
                get_in();
                out.move = Move::CANCEL;
            }
            else
            {
                back_out(in, out);
            }
        }
    }

    // 正往里走，还没有到门口，里面又有人往外走。看到一下的不算，可能是站着的人动了动
    bool is_anyone_coming(const Input& in)
    {
        come_time = in.out_of_door && in.traffic.is_coming_out() ? come_time + in.dt : 0.0;
        return come_time > 0.25;
    }

    // 进来了
    void get_in()
    {
        enter_retries = 0;
        let_go_count = 0;
        pressed = false;
        press_wait = lost_time = 0.0;
        told_stop = true; // 进来的时候说过去几楼了
        stopped_by = false;
        enter(State::WAIT_FLOOR);
    }

    // 这一趟电梯为自己等了多久：从门开了、等着进去算起，中间退出来重来也接着算
    // 不然每退出来一次又可以按住 30 s，轿厢里的人要等很久
    void count_visit(const Input& in)
    {
        const bool trying = state == State::YIELD_ENTER || state == State::LOOK || state == State::ENTERING ||
                            state == State::STEP_OUT || state == State::GO_WAITING || state == State::WAIT_CALL;
        if (!trying || door == DoorState::CLOSED)
        {
            visit_time = 0.0;
        }
        else if (state == State::YIELD_ENTER || visit_time > 0.0)
        {
            visit_time += in.dt;
        }
    }

    // 往里走时进不去，退回去重来。已经到门口了，就按住门退出去，不然门关上会把自己带走
    void back_out(const Input& in, Output& out)
    {
        if (must_follow(in) && !in.in_doorway && !in.in_cabin && door == DoorState::OPEN)
        {
            out.move = Move::CANCEL; // 门还开着，就在门边看有没有别的机会，不急着回去按
            enter(State::YIELD_ENTER);
        }
        else if (in.out_of_door)
        {
            call_elevator(in, out);
        }
        else
        {
            enter(State::STEP_OUT);
            move_to_waiting(in, out);
        }
    }

    // ---------- 机械臂 ----------
    void go_panel(const Input& in, Output& out, bool inside)
    {
        prepare_press(inside);
        if (inside && in.facing_panel)
        {
            enter(State::PRESS); // 按完一直没有转过来，还在面板前面，不用再挪。按不到会重新对准
            return;
        }
        panel_option = inside ? in.panel_spot : 0;
        move_to_panel(out);
    }

    // 正要去的那个地方站不下了
    bool is_panel_lost(const Input& in) const
    {
        return in.panel_taken || in.panel_spot != panel_option;
    }

    // 轿厢里按得到按钮的地方不止一个，换一个站得下的
    bool change_panel(const Input& in, Output& out)
    {
        if ((in.in_cabin ? in.panel_taken : !in.panel_free) || in.panel_spot == panel_option)
        {
            return false;
        }
        panel_option = in.panel_spot;
        out.move = Move::TO_CABIN_PANEL;
        out.option = panel_option;
        return true;
    }

    void move_to_panel(Output& out)
    {
        enter(State::GO_PANEL);
        out.move = panel_inside ? Move::TO_CABIN_PANEL : Move::TO_HALL_PANEL;
        out.option = panel_option;
    }

    void prepare_press(bool inside)
    {
        panel_inside = inside;
        press_retries = 0;
        backward = false;                 // 按钮在前面按
        press_wait = inside ? 20.0 : 0.0; // 在轿厢里这次按不到的话，过一会儿再试
        hold_time = 0.0;
        turn_time = 0.0; // 按完要转回来朝着门，不用等
        door_missed = false;
    }

    void update_go_panel(const Input& in, Output& out)
    {
        if (panel_inside && in.riding)
        {
            enter(State::RIDING); // 别人按了楼层，电梯走了
            out.move = Move::CANCEL;
        }
        else if (!panel_inside && door == DoorState::OPEN)
        {
            enter(State::YIELD_ENTER); // 别人叫的电梯来了，不用按了
            out.move = Move::CANCEL;
        }
        else if (in.move_result == MoveResult::SUCCEEDED)
        {
            enter(State::PRESS);
        }
        else if (in.move_result == MoveResult::FAILED)
        {
            give_up_panel(in, out, "cannot reach the button panel");
        }
        else if (is_taken(in, panel_inside ? is_panel_lost(in) : in.panel_taken))
        {
            taken_time = 0.0;
            if (panel_inside && change_panel(in, out))
            {
                return;
            }
            // 有人在用面板，退到旁边等他走开
            say(out, Prompt::GO_FIRST);
            if (panel_inside)
            {
                out.move = Move::CANCEL;
                enter(State::WAIT_FLOOR);
            }
            else
            {
                go_waiting(in, out);
            }
        }
    }

    // 有人在用面板，等他走开。一直不走，就请他让一下，再不行就请他帮着按，他就站在按钮旁边。两句轮着说
    // 请了 10 s 还没有让开，站得下就慢慢挪过去按，只留一半的余量
    void wait_panel(const Input& in, Output& out)
    {
        panel_wait += in.dt;
        tight_panel = in.in_cabin && panel_wait > params.ask_panel_time + 2.0 * params.squeeze_time;
        const int turn = static_cast<int>((panel_wait - params.ask_panel_time) / params.prompt_period);
        const Prompt help = in.in_cabin ? Prompt::SELECT_FLOOR : Prompt::CALL;
        say(out, panel_wait < params.ask_panel_time ? Prompt::GO_FIRST : turn % 2 == 0 ? Prompt::ASK_PANEL : help);
    }

    void update_press(const Input& in, Output& out)
    {
        if (panel_inside && in.riding && !pressing)
        {
            enter(State::RIDING);
        }
        else if (in.press_result == MoveResult::SUCCEEDED)
        {
            press_retries = panel_retries = 0;
            pressed = true;
            if (panel_inside)
            {
                // 就在目标楼层，按了是为了开门，门几秒就关，马上转过去等着
                enter(in.floor_known && in.floor == target && !in.riding ? State::WAIT_DOOR : State::WAIT_FLOOR);
            }
            else
            {
                enter(State::WAIT_CALL);
                at_panel = true;
            }
        }
        else if (in.press_result == MoveResult::FAILED)
        {
            pressing = lined_up = false;
            miss_time = 0.0;
            if (++press_retries >= params.max_presses)
            {
                give_up_panel(in, out, "cannot press the button");
            }
        }
        else if (!pressing && !in.rolling && (press_retries == 0 || miss_time > params.press_gap) &&
                 (!in.people_moving || state_time > 10.0))
        {
            // 车停住了才伸手，旁边有人在动也先不伸
            if (press_retries > 0 && !lined_up)
            {
                lined_up = true;
                panel_option = panel_inside ? panel_option : 1;
                move_to_panel(out); // 多半是没有对准：刚转完身时定位差得多，过了这一会儿准了，再对一次
                return;
            }
            pressing = true;
            out.press = panel_inside ? Press::TARGET : Press::CALL;
            say(out, panel_inside ? Prompt::PRESS_FLOOR : Prompt::PRESS_CALL, press_retries == 0);
        }
    }

    // 面板前面去不了，或者按了灯不亮。在厅外就退开重新走过来，在轿厢里先等着，过一会儿再来
    void give_up_panel(const Input& in, Output& out, const std::string& why)
    {
        press_retries = 0;
        if (panel_inside && in.in_cabin)
        {
            enter(State::WAIT_FLOOR);
        }
        else if (in.traffic.near || retry(panel_retries, why))
        {
            go_waiting(in, out); // 旁边有人，多半是被挡住了，不算故障，过一会儿再来
        }
    }

    // ---------- 轿厢里 ----------
    void update_wait_floor(const Input& in, Output& out)
    {
        face_door(in, out, 1.5); // 刚按完按钮，电梯马上就走，先不动
        selected = selected || in.accepted;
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
        else if (is_blocking(in))
        {
            step_out(in, out, Prompt::STEP_OUT); // 里面的人要下，自己正好挡着
        }
        else if (is_in_others_way(in) && is_anyone_boarding(in))
        {
            make_room(in, out);
        }
        else if (in.control == Control::NONE && !selected && !pressed)
        {
            // 没法选楼层，待在里面也没有用，趁门开着出去等
            lost_time = door == DoorState::OPEN ? lost_time + in.dt : 0.0;
            if (lost_time > params.lost_time && in.exit_clear && !in.people_moving)
            {
                step_out(in, out, Prompt::GET_OFF);
            }
        }
        else if (in.control == Control::ARM && state_time > 0.5 && (!pressed || state_time > params.recall_time))
        {
            // 要停到门的正前方才按得到的话，门开着、有人在进出时先等一等
            const bool in_the_way = in.panel_in_the_way && !in.in_the_way && door != DoorState::CLOSED;
            if (in.panel_taken)
            {
                wait_panel(in, out);
            }
            else if (press_wait <= 0.0 && !(in_the_way && in.people_moving))
            {
                go_panel(in, out, true);
            }
            press_wait -= in.dt;
        }
        else if (in.control == Control::PERSON)
        {
            say(out, Prompt::SELECT_FLOOR);
        }
        if (state == State::WAIT_FLOOR && in.floor != target)
        {
            tell_going(in, out);
        }
        check_stranded(in, out);
    }

    // 自己停在门的正前方，别人不好上下，旁边还有空的地方可以挪。有人紧挨着、转不开身，就不挪
    bool is_in_others_way(const Input& in) const
    {
        return in.in_the_way && in.spot >= 0 && !in.spot_in_the_way && !turning && (in.facing_door || in.turn_clear);
    }

    // 会有人上来：中途停靠，或者外面的人正在进。里面有人正往外走的时候先不挪，会和他撞到一起；想出去让他却出不去的，才往里挪
    bool is_anyone_boarding(const Input& in) const
    {
        const bool leaving = in.traffic.leaving || in.traffic.wants_out;
        return door != DoorState::CLOSED && (!leaving || shut_in) &&
               (stopped_by || in.traffic.going_in || in.traffic.passing_in);
    }

    void make_room(const Input& in, Output& out)
    {
        turning = aside = true;
        to_panel = false;
        spot = in.spot;
        out.move = Move::TO_CABIN;
        out.option = spot;
        out.backward = true;
    }

    // 正往旁边挪，要去的地方被刚上来的人站了：马上停下，不往他那里挤
    void check_aside(const Input& in, Output& out)
    {
        aside = aside && turning;
        aside_time = aside && in.spot_taken ? aside_time + in.dt : 0.0;
        if (aside_time > 0.3)
        {
            aside = false;
            stop_turning(out);
        }
    }

    // 中途停靠，有人上下，或者要靠别人按电梯：告诉他们自己去几楼，还不下。正好停在门口的话多看一会儿，可能要说的是“我挡住您了”
    void tell_going(const Input& in, Output& out)
    {
        if (!told_stop && in.stuck_time <= 0.0 && door == DoorState::OPEN && door_time > (in.in_the_way ? 3.0 : 1.0) &&
            (in.people_present || in.people_moving || in.control == Control::PERSON))
        {
            told_stop = true;
            say(out, Prompt::GOING, true);
        }
    }

    // 没有办法操作电梯，门又关着：走不了也出不去，叫工作人员来看看。这期间门开了还是照常走
    void check_stranded(const Input& in, Output& out)
    {
        if (in.control == Control::NONE && door != DoorState::OPEN && state_time > params.stranded_time)
        {
            say(out, Prompt::HELP);
            stranded = true;
        }
    }

    void update_riding(const Input& in, Output& out)
    {
        selected = selected || in.accepted;
        if (blind)
        {
            if (in.can_feel && in.riding)
            {
                blind = false; // 传感器恢复了
            }
            else if (door == DoorState::OPEN)
            {
                stop_turning(out);
                // 楼层管理也看着门，给它一点时间重新判断楼层
                settle_time += in.dt;
                if (settle_time >= params.settle_time && !in.floor_busy)
                {
                    in.floor_known ? arrive(in) : enter(State::IDENTIFY);
                }
            }
            else if (state_time > params.ride_timeout)
            {
                fail("the door does not open");
            }
            else if (state_time > 60.0 && in.control == Control::PERSON)
            {
                say(out, Prompt::OPEN_DOOR);
            }
            else
            {
                get_ready(in, out);
            }
            return;
        }
        if (in.riding)
        {
            settle_time = 0.0;
            if (stranded)
            {
                stranded = false;
                say(out, Prompt::RECOVERED, true); // 刚才叫过人，现在能走了
            }
            tell_arriving(in, out);
            get_ready(in, out);
            return;
        }
        stop_turning(out);
        if (!in.can_feel && settle_time == 0.0 && door != DoorState::OPEN)
        {
            blind = true; // 坐到一半升降传感器坏了，改成看门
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
            arrive(in);
        }
        else
        {
            enter(State::IDENTIFY);
        }
    }

    // 下一站就到了，先跟轿厢里的人说一声，让他们有时间挪开。激光看不到身后，所以没看见人也说
    // 没选上楼层的话不一定会停，就不说
    void tell_arriving(const Input& in, Output& out)
    {
        if (in.arriving && !told_arriving && (selected || pressed || in.control == Control::PERSON))
        {
            told_arriving = true;
            say(out, Prompt::ARRIVING, true);
        }
    }

    // 电梯走稳以后，做好出去的准备
    void get_ready(const Input& in, Output& out)
    {
        if (in.people_moving || state_time < ride_turn_time)
        {
            return;
        }
        if (in.others_inside && is_in_others_way(in))
        {
            make_room(in, out);
        }
        else if (!can_hold(in) && !in.people_present && in.front_spot >= 0)
        {
            // 没有人按住门，门开几秒就关，先往门口挪一点。里面有人就不挪，给他留着路
            out.move = Move::TO_DOOR_SIDE;
            out.option = in.front_spot;
            turning = true;
        }
        else if (!in.facing_door && in.turn_clear)
        {
            turn_to_door(out); // 按完按钮还没有转过来。转过来才看得到门和人。旁边站着人就先不转，等他挪开
        }
        else
        {
            return;
        }
        ride_turn_time = state_time + 20.0;
    }

    // 停了要换地图，还没有走到位也先停下
    void stop_turning(Output& out)
    {
        if (turning)
        {
            turning = false;
            out.move = Move::CANCEL;
        }
    }

    // 停稳而且知道是几楼了
    void arrive(const Input& in)
    {
        stopped_by = in.floor != target;
        enter(in.floor == target ? State::WAIT_DOOR : State::WAIT_FLOOR);
    }

    void update_identify(const Input& in, Output& out)
    {
        face_door(in, out);
        if (in.riding)
        {
            enter(State::RIDING);
        }
        else if (in.floor_known)
        {
            arrive(in);
        }
        else if (in.control == Control::PERSON)
        {
            if (in.floor_lost)
            {
                say(out, Prompt::TELL_FLOOR);
            }
            else if (door != DoorState::OPEN && state_time > params.ask_open_time)
            {
                say(out, Prompt::OPEN_DOOR); // 门开了才看得到标签和外面的样子
            }
        }
        else if (in.control == Control::ARM && door == DoorState::CLOSED && state_time > 30.0)
        {
            // 按目标楼层：门马上又开，就是已经到了；开走了，下一站再看
            go_panel(in, out, true);
        }
    }

    void update_wait_door(const Input& in, Output& out)
    {
        face_door(in, out);
        look_for_door(in, out);
        if (in.riding)
        {
            enter(State::RIDING); // 没来得及出去，电梯又走了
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
            hold_time = 0.0;
            enter(State::YIELD_EXIT);
        }
        else if (state_time > (door_missed ? params.door_missed_time : params.ask_open_time) && !turning)
        {
            if (in.control == Control::PERSON)
            {
                say(out, Prompt::OPEN_DOOR);
            }
            else if (in.control == Control::ARM)
            {
                go_panel(in, out, true); // 再按一次这一层，门就会开
            }
        }
        check_stranded(in, out);
    }

    void update_yield_exit(const Input& in, Output& out)
    {
        hold_time += in.dt;
        if (is_leaving(in))
        {
            enter(State::RIDING);
        }
        else if (door == DoorState::CLOSED)
        {
            // 门关了，电梯可能去别的楼层
            door_missed = true;
            enter(in.can_feel ? State::WAIT_DOOR : State::WAIT_FLOOR);
        }
        else if (!in.floor_known || in.floor != target)
        {
            enter(State::WAIT_DOOR); // 门开着时发现楼层不对
        }
        else if (hold_time > params.hold_timeout && in.control == Control::LINK)
        {
            // 一直出不去，别让电梯一直等着，先放它走，回头再出来
            if (++exit_rounds > params.max_exits)
            {
                fail("cannot leave the cabin");
            }
            else
            {
                let_go(in, out, Prompt::STAY_IN);
            }
        }
        else if (!told_exiting)
        {
            told_exiting = true;
            stranded = false;
            tell_exiting(out); // 门一开就说，要让路的人有时间动
        }
        else if (is_my_turn(in, out) || is_anyone_stuck(in)) // 后面的人等着自己出去，先出去就是让他
        {
            const bool squeeze = way_time > params.squeeze_time;
            if (!in.facing_door && in.turn_clear && state_time < params.turn_timeout)
            {
                face_door(in, out); // 朝着门才看得清外面
            }
            else if (can_turn(in) &&
                     (in.exit_clear || (in.exit_tight && squeeze) ||
                      (in.door_clear && params.follow_people && !can_hold(in)))) // 先走到门中间，门就关不上了
            {
                tell_exiting(out);
                enter(State::EXITING);
                out.move = Move::TO_EXIT;
            }
            else
            {
                asked_way = true;
                way_time += in.dt;
                say(out, Prompt::MAKE_WAY);
            }
        }
    }

    // 到站了，轮到自己出去了。请电梯等着的话，等大家都不动了再走。没有人请电梯等着，就跟着人出去：
    // 正往外走的先走，抢着进来的等他过去，然后马上走
    bool is_my_turn(const Input& in, Output& out)
    {
        if (!params.follow_people || can_hold(in))
        {
            return is_calm(in, out);
        }
        const bool busy = in.traffic.leaving || in.traffic.going_in || in.traffic.passing_in;
        gone_time = busy ? 0.0 : gone_time + in.dt;
        if (busy)
        {
            say(out, Prompt::GO_FIRST);
        }
        return gone_time >= params.follow_time;
    }

    // 自己停在门口，里面有人想出去又过不来，门中间也没有别人在走
    bool is_anyone_stuck(const Input& in)
    {
        doorway_time = in.doorway_busy ? 0.0 : doorway_time + in.dt;
        return in.near_door && in.stuck_time > params.stuck_time && doorway_time > params.doorway_calm;
    }

    // 刚说过就不重复
    void tell_exiting(Output& out)
    {
        if (exit_time > params.prompt_period)
        {
            exit_time = 0.0;
            say(out, Prompt::EXITING, true);
        }
    }

    void update_exiting(const Input& in, Output& out)
    {
        if (is_leaving(in))
        {
            enter(State::RIDING); // 还没有出去电梯就走了
            out.move = Move::CANCEL;
        }
        else if (in.move_result == MoveResult::SUCCEEDED ||
                 (in.out_of_door && (in.move_result == MoveResult::FAILED || is_taken(in, in.goal_taken))))
        {
            if (asked_way || in.control == Control::PERSON)
            {
                say(out, Prompt::THANKS, true);
            }
            enter(State::DONE);
        }
        else if (in.in_cabin && door == DoorState::CLOSED)
        {
            door_missed = true;
            enter(State::WAIT_DOOR); // 门先关上了，不算失败，等它再开
            out.move = Move::CANCEL;
        }
        else if (in.move_result == MoveResult::FAILED && retry(exit_retries, "cannot leave the cabin"))
        {
            enter(in.in_cabin ? State::YIELD_EXIT : State::EXITING);
            // 已经走到门口了就接着往外走，不要停在门中间
            out.move = in.in_cabin ? Move::NONE : Move::TO_EXIT;
        }
        else
        {
            ask_in_doorway(in, out);
        }
    }

    // ---------- 让路、放行 ----------
    // 中途停靠时，里面的人要出去，被自己挡住了
    bool is_blocking(const Input& in)
    {
        const bool stuck = is_anyone_stuck(in);
        if (door != DoorState::OPEN || (seen_door == DoorState::CLOSED && !can_hold(in)))
        {
            return false; // 门正在关，请不了电梯等着的话，已经来不及出去了
        }
        // 刚才没有走出去。自己已经放开门了，电梯却还不走，是他一直按着开门键，真的要下，再试一次。
        // 自己动过以后要重新看人，他站着不动就看不出来，所以不能等看出来
        if (shut_in && in.others_inside && state_time > params.open_timeout)
        {
            return true;
        }
        if (shut_in && !in.exit_clear)
        {
            return false;
        }
        // 没有人按住门，也没有人进出，门却一直开着，或者关了又开：多半是他在按开门键，只是没有看到
        open_time = in.doorway_busy ? 0.0 : open_time + (in.near_door && in.others_inside ? in.dt : 0.0);
        // 停在门的正前方，谁出去都要绕着走，他一停住就让。停在旁边，走得过去的让他走，过不来的才让，比如推着车，还要出得去
        return (in.in_the_way && in.stuck_time > params.front_time) || (stuck && in.exit_clear) ||
               (open_time > params.open_timeout && !stepped_out);
    }

    void step_out(const Input& in, Output& out, Prompt prompt)
    {
        stepped_out = true;
        hold_time = 0.0;
        say(out, prompt, true);
        enter(State::STEP_OUT);
        const int place = must_follow(in) ? find_free(in.beside_taken, 0) : -1;
        if (place >= 0)
        {
            // 没有人请电梯等着，就停在门边，车尾对着门。他一出来，马上倒回去
            to_front = true;
            out.move = Move::TO_BESIDE;
            out.option = place;
            out.backward = backward = wants_backward(in);
        }
        else
        {
            move_to_waiting(in, out);
        }
    }

    void update_step_out(const Input& in, Output& out)
    {
        if (is_leaving(in))
        {
            enter(State::RIDING);
            back_in(out);
        }
        else if (in.move_result == MoveResult::SUCCEEDED || (in.move_result == MoveResult::FAILED && in.out_of_door))
        {
            wait_outside(in);
        }
        else if (must_follow(in) && door == DoorState::CLOSED && !in.in_cabin && !in.in_doorway)
        {
            out.move = Move::CANCEL; // 已经不在门口，门也关上了，不用非要走到位
            wait_outside(in);
        }
        else if (is_let_past(in) || (in.in_cabin && door == DoorState::CLOSED && !can_hold(in)))
        {
            // 自己刚动了一点，他已经从旁边走出去了；或者门先关上了：都不用再出去
            stepped_out = false;
            enter(State::WAIT_FLOOR);
            back_in(out);
        }
        else if (in.move_result == MoveResult::FAILED)
        {
            if (in.in_cabin)
            {
                stay_in(out);
            }
            else if (retry(exit_retries, "cannot leave the cabin"))
            {
                move_to_waiting(in, out);
            }
        }
        else if (in.in_cabin && state_time > params.step_out_time)
        {
            stay_in(out);
        }
        else if (in.out_of_door && !in.in_front && state_time > params.park_out_time)
        {
            // 候梯点旁边站着人，停不到位。已经不挡着门口了，不用再走，不然会一直按住门
            out.move = Move::CANCEL;
            wait_outside(in);
        }
        else
        {
            ask_in_doorway(in, out);
        }
    }

    // 退回刚才停的地方，不停在门口
    void back_in(Output& out)
    {
        turning = true;
        out.move = Move::BACK_IN;
        out.backward = true;
    }

    // 正要出去让人，还在轿厢里，他已经走出去了，后面也没有别人要出去
    bool is_let_past(const Input& in)
    {
        let_past = let_past || in.traffic.went_out;
        gone_time = let_past && !in.traffic.leaving && !in.traffic.wants_out ? gone_time + in.dt : 0.0;
        return in.in_cabin && gone_time > 0.3;
    }

    // 出来了。门还开着就等人走完再进去，关了就重新叫
    void wait_outside(const Input& in)
    {
        pressed = false;
        door = in.door;
        enter(in.door == DoorState::OPEN ? State::YIELD_ENTER : State::WAIT_CALL);
    }

    // 想出去让人，门口却一直站着别人，出不去：不再按住门，跟着电梯走。路空出来了，或者电梯一直不走，才再试
    void stay_in(Output& out)
    {
        shut_in = true;
        out.move = Move::CANCEL;
        enter(State::WAIT_FLOOR);
    }

    // 正往外走，在门口又被人堵住了，请他让一下。没有人，或者是门关上了，就不用说
    void ask_in_doorway(const Input& in, Output& out)
    {
        if (!in.out_of_door && in.people_present && in.door != DoorState::CLOSED && state_time > params.ask_way_time)
        {
            asked_way = true;
            say(out, Prompt::MAKE_WAY);
        }
    }

    void let_go(const Input& in, Output& out, Prompt prompt)
    {
        ++let_go_count;
        say(out, prompt, true);
        enter(State::LET_GO);
        if (in.in_front && !must_follow(in))
        {
            move_to_waiting(in, out); // 正站在门前面，退到旁边
        }
    }

    void update_let_go(const Input& in, Output& out)
    {
        call_time += in.dt;
        const double wait = params.let_go_time * (must_follow(in) ? 1 : std::min(let_go_count, 4));
        const bool closed = door == DoorState::CLOSED;
        if (in.in_cabin)
        {
            if (in.riding)
            {
                enter(State::RIDING); // 跟着坐一程，到了别的楼层再选回来
            }
            else if (!in.can_feel && closed)
            {
                enter(State::WAIT_FLOOR);
            }
            else if (closed && door_time > wait)
            {
                enter(State::WAIT_DOOR); // 没有人要用，再试一次
            }
            else if (door == DoorState::OPEN && in.exit_clear && in.floor_known && in.floor == target &&
                     state_time > 2.0)
            {
                hold_time = 0.0;
                enter(State::YIELD_EXIT); // 路让开了
            }
            return;
        }
        if (must_follow(in) && (give_way(in, out) || lose_door()))
        {
            return;
        }
        if (call_time > params.call_timeout)
        {
            fail("the elevator is always full");
        }
        else if (closed && (in.car_away || door_time > wait))
        {
            pressed = false;
            enter(State::WAIT_CALL);
        }
        else if (door == DoorState::OPEN && state_time > 2.0 * params.hold_timeout)
        {
            enter(State::WAIT_CALL); // 门一直没有关，再看一次
        }
    }

    // ---------- 公用 ----------
    // 在轿厢里一直不走，也出不去
    void check_idle(const Input& in)
    {
        if (!in.in_cabin || !is_active() || state == State::RIDING || state == State::PAUSED)
        {
            idle_time = turn_time = 0.0;
            door_missed = false;
        }
        else if ((idle_time += in.dt) > params.ride_timeout)
        {
            fail(state == State::IDENTIFY     ? "cannot tell the floor"
                 : state == State::WAIT_FLOOR ? "the elevator does not move"
                                              : "cannot leave the cabin");
        }
    }

    // 能不能一直按住门。用机械臂叫的，或者没法操作时，门开几秒就会关
    static bool can_hold(const Input& in)
    {
        return in.control == Control::LINK || in.control == Control::PERSON;
    }

    // 用机械臂时没有人请电梯等着，要紧跟着前面的人进出
    bool must_follow(const Input& in) const
    {
        return params.follow_people && in.control == Control::ARM;
    }

    // 要去的地方一直有人，站一下就走的不算
    bool is_taken(const Input& in, bool taken, double time)
    {
        taken_time = taken ? taken_time + in.dt : 0.0;
        return taken_time > time;
    }

    bool is_taken(const Input& in, bool taken)
    {
        return is_taken(in, taken, params.taken_time);
    }

    // 通信时要电梯怎样，只由现在的状态决定
    Command get_command(const Input& in) const
    {
        const Command none;
        const Command here{true, false, true};
        switch (state)
        {
            case State::GO_WAITING:
                // 走到了，正在转身。轿厢还在别的楼层，就先叫，它来的时候正好转完
                return backward && in.near_goal && in.car_away ? Command{true, false, false} : none;
            case State::WAIT_CALL:
            case State::YIELD_ENTER:
            case State::LOOK:
            case State::STEP_OUT:
                return here;
            case State::ENTERING:
                // 车身都进来了，就选楼层、放开门，不等停好：门过几秒才关，这几秒里正好停好。又退到门口了，就再按住
                return in.clear_of_door ? Command{true, true, false} : here;
            case State::WAIT_FLOOR:
            case State::RIDING:
                return {true, true, false};
            case State::IDENTIFY:
                // 门开着才看得到标签和外面，但也不能一直占着
                return state_time < params.hold_timeout / 2.0 ? here : Command{true, true, false};
            case State::WAIT_DOOR:
            case State::YIELD_EXIT:
                return {true, true, true};
            case State::EXITING:
                // 车身都出去了，就用不着电梯了，不等走到位
                return in.out_of_door ? none : Command{true, true, true};
            case State::PAUSED:
                // 停在门中间时按住门，免得被夹。在里面或者外面就不占着电梯
                return !in.in_cabin && !in.out_of_door ? here : none;
            default:
                return none;
        }
    }

    // 电梯带着机器人走了。门还开着时电梯不会动，这时候说在动是传感器错了
    bool is_leaving(const Input& in) const
    {
        return in.riding && in.in_cabin && door != DoorState::OPEN;
    }

    // 没有朝着门就看不到门（在轿厢里才接到任务，刚按完按钮，或者出去时被打断），掉个头。失败了过一会儿再试
    void face_door(const Input& in, Output& out, double delay = 0.0)
    {
        if (in.in_cabin && !in.facing_door && in.turn_clear && !in.riding && !in.people_moving &&
            idle_time > turn_time && state_time > delay)
        {
            turn_time = idle_time + 20.0;
            turn_to_door(out);
        }
    }

    // 到站了，旁边站着人，还没有转过来，门也被他们挡住了看不到：请他们让，转过去看。不然门开着也不知道，一直在原地按这一层
    void look_for_door(const Input& in, Output& out)
    {
        if (seen_door != DoorState::UNKNOWN || door_time < params.back_lost_time || !in.in_cabin || in.riding ||
            in.facing_door || in.turn_clear || turning)
        {
            return;
        }
        asked_way = true;
        way_time += in.dt;
        say(out, Prompt::MAKE_WAY);
        if (can_turn(in) && idle_time > turn_time)
        {
            turn_time = idle_time + 20.0;
            turn_to_door(out);
        }
    }

    // 到站以后能不能转过去。旁边站着人：没有人请电梯等着，门几秒就关，留得出一半的余量就转；有人请着的先等他让。
    // 请了两倍这么久他还挨着，多半是自己也走不动，正等着机器人出去：不再等，让导航慢慢转，快碰到时它会停
    bool can_turn(const Input& in) const
    {
        return in.facing_door || in.turn_clear ||
               (in.turn_tight && (way_time > params.squeeze_time || !can_hold(in))) ||
               way_time > 2.0 * params.squeeze_time;
    }

    // 就在原地掉头
    void turn_to_door(Output& out)
    {
        turning = true;
        out.move = Move::TO_CABIN;
        out.option = -1;
    }

    void enter(State value)
    {
        state = value;
        state_time = 0.0;
        calm_time = 0.0;
        settle_time = 0.0;
        full_time = 0.0;
        taken_time = 0.0;
        free_time = 0.0;
        panel_wait = 0.0;
        open_time = doorway_time = 0.0;
        enter_calm_time = 0.0;
        gone_time = block_time = come_time = 0.0;
        lining_up = let_past = false;
        pressing = at_panel = told_exiting = false;
        tight_panel = tight_panel && (state == State::GO_PANEL || state == State::PRESS);
        ride_turn_time = params.ride_turn_delay;
        if (state == State::RIDING)
        {
            told_stop = told_arriving = stepped_out = shut_in = false;
            way_time = 0.0;
        }
        else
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

    // 礼让：没有人动了，而且过了一会儿，才可以走
    bool is_calm(const Input& in, Output& out)
    {
        calm_time = in.people_moving ? 0.0 : calm_time + in.dt;
        const bool present = in.people_present || (state == State::YIELD_ENTER && is_anyone_waiting(in));
        if (calm_time >=
            (present ? params.person_delay : params.yield_time) * (can_hold(in) ? 1.0 : params.hurry_ratio))
        {
            return true;
        }
        // 自己已经到了、正要出去时，站着不动的多半不下，就不请了
        if (in.people_moving || (in.people_present && state != State::YIELD_EXIT))
        {
            say(out, Prompt::GO_FIRST);
        }
        return false;
    }

    void pause(Output& out)
    {
        if (++pauses > params.max_pauses)
        {
            fail("sensors fail again and again");
        }
        else
        {
            was_leaving = state == State::EXITING || state == State::STEP_OUT;
            just_started = false;
            enter(State::PAUSED);
            say(out, Prompt::HELP, true);
        }
        out.move = Move::CANCEL;
    }

    // 传感器恢复了，按现在的位置接着走
    void resume(const Input& in, Output& out)
    {
        say(out, Prompt::RECOVERED, true);
        if (in.in_cabin)
        {
            enter(in.riding ? State::RIDING : !in.floor_known ? State::IDENTIFY : State::WAIT_FLOOR);
        }
        else if (was_leaving && in.floor == target)
        {
            enter(State::EXITING);
            out.move = Move::TO_EXIT;
        }
        else
        {
            call_elevator(in, out);
        }
    }

    Params params;
    State state = State::IDLE;
    int target = -1;
    std::string reason;
    Move next_move = Move::NONE;
    bool just_started = false;

    double state_time = 0.0;
    double turn_time = 0.0;      // 停下来多久以后可以再掉头
    double ride_turn_time = 0.0; // 电梯走了多久以后可以再掉头
    double calm_time = 0.0;
    double settle_time = 0.0;
    double full_time = 0.0;
    double taken_time = 0.0;
    double free_time = 0.0;
    double panel_wait = 0.0;      // 等面板前面的人走开，等了多久
    double open_time = 0.0;       // 这次停靠时，门开着又没有人进出，一共多久
    double doorway_time = 0.0;    // 门中间多久没有人了
    double enter_calm_time = 0.0; // 等着进去时，轿厢里的人多久没有动了
    double gone_time = 0.0;       // 跟着人进出时，前面的人走完多久了
    double block_time = 0.0;      // 在门边等时，出来的人在门口停了多久
    double come_time = 0.0;       // 正往里走时，看到里面有人往外走多久了
    double hold_time = 0.0;       // 门按住多久了
    double visit_time = 0.0;      // 这一趟电梯为自己等了多久
    double call_time = 0.0;
    double idle_time = 0.0; // 在轿厢里多久没有动
    double lost_time = 0.0;
    double press_wait = 0.0;
    double miss_time = 0.0;  // 上次没有按到以后多久了
    double enter_time = 1e9; // 说过“我要进电梯了”以后多久了
    double exit_time = 1e9;  // 说过“我要出电梯了”以后多久了
    double way_time = 0.0;   // 这次停靠时，出不去、请人让了多久
    double back_time = 0.0;  // 背对着门，多久没有看到身后了

    int waiting = 0; // 去第几个候梯点
    int spot = 0;
    bool to_panel = false; // 正在往里走，去的是按钮面板前面，不是停车位
    bool looked = false;   // 已经到门前面看过
    bool to_front = false; // 去的是门边或者门的正前方，不是候梯点
    bool backward = false; // 背对着门等，或者正在倒着进
    bool selected = false; // 电梯接受过目标楼层
    bool pressed = false;  // 机械臂按过了
    bool pressing = false;
    bool lined_up = false; // 没有按到以后，重新对准过了
    bool panel_inside = false;
    int panel_option = 0;     // 在轿厢里按按钮，停在第几个地方
    bool tight_panel = false; // 请人让了还没有让开，停下按按钮时只留一半的余量
    bool at_panel = false;    // 刚按完呼梯键，还在面板前面
    bool stepped_out = false; // 这次停靠时，已经出去让过一次了
    bool shut_in = false;     // 想出去让人，但是出不去
    bool door_missed = false; // 这次停靠时，没来得及出去，门又关了
    bool asked_way = false;
    bool was_leaving = false;
    bool stopped_by = false;    // 现在是中途停靠
    bool lining_up = false;     // 一边让人，一边去门边站好
    bool let_past = false;      // 正要出去让人，有人从旁边走出去了
    bool turning = false;       // 正在轿厢里掉头，或者往门口挪，或者电梯走了还没有停好
    bool aside = false;         // 正往旁边挪，让开门口
    double aside_time = 0.0;    // 往旁边挪时，要去的地方被别人站了多久
    bool blind = false;         // 没有办法知道电梯动没动，靠门判断
    bool stranded = false;      // 关在轿厢里走不了，叫过人
    bool told_stop = false;     // 这次停靠时说过自己还没到
    bool told_arriving = false; // 这一趟说过快到了
    bool told_exiting = false;  // 这次开门时说过要出去

    int waiting_retries = 0;
    int enter_retries = 0;
    int exit_retries = 0;
    int panel_retries = 0;
    int press_retries = 0;
    int exit_rounds = 0;
    int let_go_count = 0;
    int pauses = 0;

    DoorState seen_door = DoorState::UNKNOWN;
    DoorState door = DoorState::UNKNOWN;
    double door_time = 0.0;
    Prompt last_prompt = Prompt::NONE;
    double prompt_time = 1e9;
};
} // namespace xju_elevator
