#pragma once

#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "xju_elevator/floor_table.hpp"
#include "xju_interfaces/msg/elevator_prompt.hpp"

namespace xju_elevator
{
// 一句话
struct Sentence
{
    std::string name; // 配置里的名字
    uint8_t type;     // xju_interfaces/ElevatorPrompt 的 type
    std::string text; // {floor} 是要去的楼层
};

/*
    机器人会说的所有话
    ---说法写在 config/elevator_voice.yaml 里，没有写的用这里的，写成空的就不说
    ---名字带 _person 的，请人代按电梯时用
*/
class PromptTexts
{
public:
    // 用配置里的说法
    void load(rclcpp::Node& node)
    {
        for (auto& sentence : sentences)
        {
            sentence.text = node.declare_parameter("prompts." + sentence.name, sentence.text);
        }
    }

    // 有 by_person 专用的就用专用的
    Sentence get(const std::string& name, const Floor& floor, bool by_person = false) const
    {
        const Sentence* sentence = by_person ? find(name + "_person") : nullptr;
        sentence = sentence ? sentence : find(name);
        return sentence ? fill(*sentence, floor) : Sentence{name, 0, ""};
    }

    // 在这栋楼里可能说的每一句，名字后面加上楼层，比如 entering_F5。录音时用
    std::vector<Sentence> get_all(const std::vector<Floor>& floors) const
    {
        std::vector<Sentence> all;
        std::set<std::string> texts;
        for (const auto& sentence : sentences)
        {
            const bool has_floor = sentence.text.find(FLOOR) != std::string::npos;
            for (size_t i = 0; i < (has_floor ? floors.size() : 1); ++i)
            {
                Sentence filled = has_floor ? fill(sentence, floors[i]) : sentence;
                filled.name += has_floor ? "_" + floors[i].name : "";
                if (!filled.text.empty() && texts.insert(filled.text).second)
                {
                    all.push_back(filled);
                }
            }
        }
        return all;
    }

    const std::vector<Sentence>& get_sentences() const
    {
        return sentences;
    }

private:
    const Sentence* find(const std::string& name) const
    {
        for (const auto& sentence : sentences)
        {
            if (sentence.name == name)
            {
                return &sentence;
            }
        }
        return nullptr;
    }

    static Sentence fill(Sentence sentence, const Floor& floor)
    {
        for (size_t i = sentence.text.find(FLOOR); i != std::string::npos;
             i = sentence.text.find(FLOOR, i + floor.say.size()))
        {
            sentence.text.replace(i, std::string(FLOOR).size(), floor.say);
        }
        return sentence;
    }

    static constexpr const char* FLOOR = "{floor}";
    using Type = xju_interfaces::msg::ElevatorPrompt;

    std::vector<Sentence> sentences{
        // 告诉别人自己要做什么
        {"entering", Type::ENTERING, "我要进电梯了，去{floor}，请注意。"},
        {"going", Type::GOING, "我去{floor}，还没到，您先请。"},
        {"arriving", Type::ARRIVING, "快到{floor}了，我要出电梯，麻烦让一让。"},
        {"exiting", Type::EXITING, "{floor}到了，我要出电梯了，请注意。"},
        {"press_call", Type::PRESSING, "我要按电梯了，请小心。"},
        {"press_floor", Type::PRESSING, "我要按{floor}，请小心。"},
        // 礼让
        {"go_first", Type::GO_FIRST, "您先请。"},
        {"wait_next", Type::WAIT_NEXT, "您先走，我等下一趟。"},
        {"step_out", Type::STEP_OUT, "我挡住您了，我先出去，您先请。"},
        {"get_off", Type::STEP_OUT, "我选不了楼层，先出去等，请注意。"},
        {"make_way", Type::MAKE_WAY, "不好意思，我要出电梯，麻烦让一下。"},
        {"ask_panel", Type::MAKE_WAY, "不好意思，我要按电梯，麻烦让一下。"},
        {"stay_in", Type::WAIT_NEXT, "您先走，我等一下再出去。"},
        {"thanks", Type::THANKS, "谢谢您。"},
        // 出问题
        {"help", Type::HELP, "我遇到问题了，请联系工作人员。"},
        {"help_cabin", Type::HELP, "我出不去了，请联系工作人员。"},
        {"help_door", Type::HELP, "我挡住电梯门了，请帮忙把我推开，再联系工作人员。"},
        {"recovered", Type::RECOVERED, "我恢复正常了，要接着走了，谢谢。"},
        // 请人代按电梯时才说
        {"call", Type::CALL, "您好，我要去{floor}，请帮我按一下电梯，谢谢。"},
        {"select_floor", Type::SELECT_FLOOR, "请帮我按一下{floor}，谢谢。"},
        {"open_door", Type::OPEN_DOOR, "请帮我按一下开门键，谢谢。"},
        {"tell_floor", Type::TELL_FLOOR, "请问现在是几楼？请告诉我，再帮我按住开门键，谢谢。"},
        {"entering_person", Type::ENTERING, "我要进电梯了，去{floor}，请帮我挡一下门。"},
        {"going_person", Type::GOING, "我还没到，我要去{floor}。"},
        {"exiting_person", Type::EXITING, "{floor}到了，我要出电梯了，请帮我挡一下门。"},
        {"thanks_person", Type::THANKS, "我出来了，谢谢您。"},
    };
};
} // namespace xju_elevator
