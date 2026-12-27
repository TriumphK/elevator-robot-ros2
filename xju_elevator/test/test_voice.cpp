#include <gtest/gtest.h>

#include <chrono>
#include <fstream>
#include <map>
#include <set>
#include <thread>

#include "rclcpp/parameter_map.hpp"
#include "xju_elevator/child_process.hpp"
#include "xju_elevator/prompt_texts.hpp"
#include "xju_elevator/ride_coordinator.hpp"
#include "xju_elevator/voice_queue.hpp"

using namespace xju_elevator;
using Type = xju_interfaces::msg::ElevatorPrompt;

namespace
{
Floor make_floor(const std::string& name)
{
    Floor floor;
    floor.name = name;
    floor.say = get_spoken_floor(name);
    return floor;
}

// 等程序结束，最多 2 s
void wait(ChildProcess& process)
{
    for (int i = 0; i < 200 && process.is_running(); ++i)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
}
} // namespace

TEST(SpokenFloor, Names)
{
    const std::map<std::string, std::string> names{{"F1", "一楼"},
                                                   {"F2", "二楼"},
                                                   {"F5", "五楼"},
                                                   {"F10", "十楼"},
                                                   {"F12", "十二楼"},
                                                   {"F20", "二十楼"},
                                                   {"F35", "三十五楼"},
                                                   {"F100", "一百楼"},
                                                   {"F105", "一百零五楼"},
                                                   {"F118", "一百一十八楼"},
                                                   {"5F", "五楼"},
                                                   {"L3", "三楼"},
                                                   {"6", "六楼"},
                                                   {"B1", "负一楼"},
                                                   {"-2", "负二楼"},
                                                   {"大堂", "大堂"},
                                                   {"G", "G"},
                                                   {"M2A", "M2A"},
                                                   {"F", "F"},
                                                   {"F0", "F0"},
                                                   {"", ""},
                                                   {"F1234", "F1234"}};
    for (const auto& [name, say] : names)
    {
        EXPECT_EQ(get_spoken_floor(name), say) << name;
    }
}

// 乘梯流程要说的每一句，都要有对应的文字
TEST(PromptTexts, EveryPromptHasText)
{
    const PromptTexts texts;
    const Floor floor = make_floor("F5");
    for (int i = 1; i <= static_cast<int>(RideCoordinator::Prompt::TELL_FLOOR); ++i)
    {
        const std::string name = RideCoordinator::get_prompt_name(static_cast<RideCoordinator::Prompt>(i));
        const Sentence sentence = texts.get(name, floor);
        EXPECT_NE(sentence.type, 0) << name;
        EXPECT_FALSE(sentence.text.empty()) << name;
        EXPECT_EQ(sentence.text.find('{'), std::string::npos) << sentence.text;
    }
    for (const char* name : {"help_cabin", "help_door"})
    {
        EXPECT_EQ(texts.get(name, floor).type, Type::HELP);
    }
    EXPECT_TRUE(texts.get("nothing", floor).text.empty());
}

TEST(PromptTexts, FloorAndPerson)
{
    const PromptTexts texts;
    EXPECT_EQ(texts.get("entering", make_floor("F5")).text, "我要进电梯了，去五楼，请注意。");
    EXPECT_EQ(texts.get("exiting", make_floor("B1")).text, "负一楼到了，我要出电梯了，请注意。");
    EXPECT_EQ(texts.get("exiting", make_floor("F3"), true).text, "三楼到了，我要出电梯了，请帮我挡一下门。");
    EXPECT_EQ(texts.get("go_first", make_floor("F3"), true).text, "您先请。"); // 没有专用的
}

// 录音用的清单：每句一次，带楼层的每层一次
TEST(PromptTexts, AllSentences)
{
    const PromptTexts texts;
    const auto all = texts.get_all({make_floor("F1"), make_floor("F2"), make_floor("F3")});
    std::set<std::string> names;
    std::set<std::string> words;
    for (const auto& sentence : all)
    {
        EXPECT_TRUE(names.insert(sentence.name).second) << sentence.name;
        EXPECT_TRUE(words.insert(sentence.text).second) << sentence.text;
        EXPECT_EQ(sentence.text.find('{'), std::string::npos) << sentence.text;
    }
    EXPECT_TRUE(names.count("entering_F2"));
    EXPECT_TRUE(names.count("exiting_person_F3"));
    EXPECT_TRUE(names.count("go_first"));
}

// 配置文件里的说法要和代码里的一致，也不能有写错的名字
TEST(PromptTexts, ConfigIsTheSame)
{
    const auto map = rclcpp::parameter_map_from_yaml_file(std::string(CONFIG_DIR) + "/elevator_voice.yaml");
    ASSERT_EQ(map.size(), 1u);
    std::map<std::string, std::string> config;
    for (const auto& parameter : map.begin()->second)
    {
        config[parameter.get_name()] = parameter.as_string();
    }
    const PromptTexts texts;
    for (const auto& sentence : texts.get_sentences())
    {
        EXPECT_EQ(config["prompts." + sentence.name], sentence.text) << sentence.name;
    }
    EXPECT_EQ(config.size(), texts.get_sentences().size());
}

// 五层楼的每一句都有录音。改了说法忘记重新录音，会在这里发现
TEST(PromptTexts, EverySentenceIsRecorded)
{
    const std::string dir = std::string(CONFIG_DIR) + "/../voice/";
    std::map<std::string, std::string> files;
    std::ifstream index(dir + "index.txt");
    std::string line;
    while (std::getline(index, line))
    {
        const size_t tab = line.find('\t');
        ASSERT_NE(tab, std::string::npos) << line;
        files[line.substr(tab + 1)] = line.substr(0, tab);
    }
    const auto all = PromptTexts().get_all(
        {make_floor("F1"), make_floor("F2"), make_floor("F3"), make_floor("F4"), make_floor("F5")});
    EXPECT_EQ(files.size(), all.size());
    for (const auto& sentence : all)
    {
        EXPECT_EQ(files[sentence.text], sentence.name + ".wav") << sentence.text;
        EXPECT_TRUE(std::ifstream(dir + sentence.name + ".wav").good()) << sentence.name;
    }
}

TEST(VoiceQueue, OneAtATime)
{
    VoiceQueue queue(3.0);
    EXPECT_EQ(queue.take(0.0), "");
    EXPECT_FALSE(queue.add("您先请", 1, 0.0));
    EXPECT_EQ(queue.take(0.1), "您先请");
    // 一样要紧的等着，只留最新的
    EXPECT_FALSE(queue.add("甲", 1, 0.5));
    EXPECT_FALSE(queue.add("乙", 1, 1.0));
    queue.finish();
    EXPECT_EQ(queue.take(1.5), "乙");
    queue.finish();
    EXPECT_EQ(queue.take(1.6), "");
}

TEST(VoiceQueue, UrgentFirst)
{
    VoiceQueue queue(3.0);
    queue.add("您先请", 1, 0.0);
    queue.take(0.0);
    EXPECT_TRUE(queue.add("我要进电梯了", 2, 0.5)); // 打断
    queue.finish();
    EXPECT_EQ(queue.take(0.5), "我要进电梯了");
    EXPECT_FALSE(queue.add("我要出电梯了", 2, 1.0)); // 一样要紧，不打断
    EXPECT_FALSE(queue.add("您先请", 1, 1.5));       // 不挤掉更要紧的
    EXPECT_TRUE(queue.add("我遇到问题了", 3, 2.0));
    queue.finish();
    EXPECT_EQ(queue.take(2.0), "我遇到问题了");
}

TEST(VoiceQueue, OldAndRepeated)
{
    VoiceQueue queue(3.0);
    queue.add("甲", 1, 0.0);
    queue.take(0.0);
    EXPECT_FALSE(queue.add("甲", 1, 0.5)); // 正在说
    queue.add("乙", 2, 1.0);
    queue.add("乙", 2, 3.5); // 已经在等了，不重新计时
    queue.finish();
    EXPECT_EQ(queue.take(4.5), ""); // 等太久了，不说了
    queue.add("乙", 2, 5.0);
    EXPECT_EQ(queue.take(5.0), "乙"); // 过后可以再说
    queue.add("丙", 2, 5.5);
    EXPECT_FALSE(queue.add("丁", 1, 9.0)); // 等着的那句已经过时了，后来的可以顶替
    queue.finish();
    EXPECT_EQ(queue.take(9.1), "丁");
}

TEST(VoiceQueue, Levels)
{
    EXPECT_GT(VoiceQueue::get_level(Type::HELP), VoiceQueue::get_level(Type::EXITING));
    for (const auto type : {Type::ENTERING, Type::EXITING, Type::MAKE_WAY, Type::PRESSING, Type::STEP_OUT})
    {
        EXPECT_GT(VoiceQueue::get_level(type), VoiceQueue::get_level(Type::GO_FIRST));
        EXPECT_GT(VoiceQueue::get_level(type), VoiceQueue::get_level(Type::GOING));
    }
}

TEST(ChildProcess, Results)
{
    ChildProcess process;
    ASSERT_TRUE(process.start({"sh", "-c", "exit 0"}));
    wait(process);
    EXPECT_FALSE(process.is_running());
    EXPECT_TRUE(process.is_successful());
    ASSERT_TRUE(process.start({"sh", "-c", "exit 3"}));
    wait(process);
    EXPECT_FALSE(process.is_successful());
    EXPECT_FALSE(process.start({"no_such_program_here"}));
    EXPECT_FALSE(process.is_running());
    EXPECT_FALSE(process.start({}));
}

// 停的时候，它启动的程序也要一起停
TEST(ChildProcess, Stop)
{
    ChildProcess process;
    ASSERT_TRUE(process.start({"sh", "-c", "sleep 30; true"}));
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    EXPECT_TRUE(process.is_running());
    const auto start = std::chrono::steady_clock::now();
    process.stop();
    EXPECT_LT(std::chrono::steady_clock::now() - start, std::chrono::seconds(1));
    EXPECT_FALSE(process.is_running());
    EXPECT_FALSE(process.is_successful());
}
