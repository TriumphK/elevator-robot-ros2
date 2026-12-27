#pragma once

#include <string>

#include "xju_interfaces/msg/elevator_prompt.hpp"

namespace xju_elevator
{
/*
    说话排队，同一时间只说一句
    ---更要紧的打断正在说的，一样要紧的等它说完
    ---只留一句等着，新的换掉旧的；等太久就不说了，那时候说已经不对了
    ---正在说或者正在等的那一句，又来一遍不重复
*/
class VoiceQueue
{
public:
    explicit VoiceQueue(double max_wait = 3.0): max_wait(max_wait)
    {
    }

    // 有多要紧：求助最要紧；其次是自己马上要动，让别人注意的；最后是礼貌的话
    static int get_level(uint8_t type)
    {
        using Type = xju_interfaces::msg::ElevatorPrompt;
        switch (type)
        {
            case Type::HELP:
                return 3;
            case Type::ENTERING:
            case Type::EXITING:
            case Type::PRESSING:
            case Type::STEP_OUT:
            case Type::MAKE_WAY:
            case Type::RECOVERED:
                return 2;
            default:
                return 1;
        }
    }

    // 来了一句。返回 true 就是要马上打断正在说的
    bool add(const std::string& text, int level, double time)
    {
        if (text.empty() || text == speaking.text || text == waiting.text ||
            (!waiting.text.empty() && level < waiting.level && time - waiting.time < max_wait))
        {
            return false;
        }
        waiting = {text, level, time};
        return !speaking.text.empty() && level > speaking.level;
    }

    // 接下来说哪一句，没有就返回空的
    std::string take(double time)
    {
        speaking = waiting;
        waiting = Item();
        if (time - speaking.time > max_wait)
        {
            speaking = Item();
        }
        return speaking.text;
    }

    // 说完了，或者被打断了
    void finish()
    {
        speaking = Item();
    }

private:
    struct Item
    {
        std::string text;
        int level = 0;
        double time = 0.0;
    };

    double max_wait;
    Item speaking;
    Item waiting;
};
} // namespace xju_elevator
