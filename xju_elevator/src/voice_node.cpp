#include <algorithm>
#include <chrono>
#include <fstream>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"
#include "xju_elevator/child_process.hpp"
#include "xju_elevator/prompt_texts.hpp"
#include "xju_elevator/voice_queue.hpp"
#include "xju_interfaces/msg/elevator_prompt.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using ElevatorPrompt = xju_interfaces::msg::ElevatorPrompt;

/*
    语音播报：把机器人对人说的话（elevator/prompt）念出来
    ---放录好的音，按文字找。没有录音的，可以在 speak_commands 里指定一个语音合成程序来念，不指定就不出声
    ---同一时间只说一句，要紧的先说，过时的不说，规则在 voice_queue.hpp
    ---没有喇叭、没有装播放程序，都只是没有声音，不影响乘梯
*/
class Voice: public rclcpp::Node
{
public:
    Voice(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a Voice.");
        const auto floors = load_floors(*this);
        PromptTexts texts;
        texts.load(*this);
        sentences = texts.get_all(floors);
        voice_dir = this->declare_parameter("voice_dir", "");
        play_commands =
            this->declare_parameter("play_commands", std::vector<std::string>{"paplay {file}", "aplay -q {file}"});
        speak_commands = this->declare_parameter("speak_commands", std::vector<std::string>());
        queue = VoiceQueue(this->declare_parameter("max_wait", 3.0));
        if (voice_dir.empty())
        {
            voice_dir = ament_index_cpp::get_package_share_directory("xju_elevator") + "/voice";
        }
        load_recordings();

        speaking_pub_ = this->create_publisher<std_msgs::msg::String>("voice/speaking", 10);
        prompt_sub_ = this->create_subscription<ElevatorPrompt>(
            "elevator/prompt", 10, std::bind(&Voice::prompt_cb, this, std::placeholders::_1));
        // 声音按真实的时间放，不用仿真时钟
        timer_ = this->create_wall_timer(50ms, std::bind(&Voice::on_timer, this));
    }

    // 所有可能说的话，一行一句：名字、制表符、文字。录音程序用
    void print_sentences() const
    {
        for (const auto& sentence : sentences)
        {
            std::cout << sentence.name << "\t" << sentence.text << std::endl;
        }
    }

private:
    // index.txt 一行一段录音：文件名、制表符、文字
    void load_recordings()
    {
        std::ifstream file(voice_dir + "/index.txt");
        std::string line;
        while (std::getline(file, line))
        {
            const size_t tab = line.find('\t');
            if (tab != std::string::npos)
            {
                recordings[line.substr(tab + 1)] = voice_dir + "/" + line.substr(0, tab);
            }
        }
        std::string missing;
        int count = 0;
        for (const auto& sentence : sentences)
        {
            if (recordings.count(sentence.text) == 0)
            {
                ++count;
                missing += "\n  " + sentence.name + ": " + sentence.text;
            }
        }
        RCLCPP_INFO(this->get_logger(), "%zu recordings in %s.", recordings.size(), voice_dir.c_str());
        if (count > 0)
        {
            RCLCPP_WARN(this->get_logger(), "No recordings for %d sentences, run make_voice.py to make them:%s", count,
                        missing.c_str());
        }
    }

    static double get_time()
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    }

    void prompt_cb(const ElevatorPrompt::ConstSharedPtr msg)
    {
        if (queue.add(msg->text, VoiceQueue::get_level(msg->type), get_time()))
        {
            process.stop();
            finish();
            next_time = 0.0;
        }
    }

    void on_timer()
    {
        if (!text.empty() && !process.is_running())
        {
            if (process.is_successful())
            {
                finish();
            }
            else
            {
                ++get_index(); // 这个程序放不出来，换下一个
                run();
            }
        }
        if (text.empty() && get_time() >= next_time)
        {
            text = queue.take(get_time());
            if (!text.empty())
            {
                tries = 0;
                run();
            }
        }
    }

    const std::vector<std::string>& get_commands() const
    {
        return recordings.count(text) > 0 ? play_commands : speak_commands;
    }

    // 现在用第几个程序。能用的那个会记住，下次直接用它
    size_t& get_index()
    {
        return recordings.count(text) > 0 ? play_index : speak_index;
    }

    // 念现在这一句。所有的程序都不行就算了
    void run()
    {
        const auto& commands = get_commands();
        if (commands.empty())
        {
            finish(); // 没有录音，启动的时候已经说过了
            return;
        }
        for (; tries < commands.size(); ++tries, ++get_index())
        {
            get_index() %= commands.size();
            if (process.start(get_arguments(commands[get_index()])))
            {
                ++tries;
                publish(text);
                return;
            }
        }
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 60000,
                             "Cannot speak, check the speaker and install alsa-utils, pulseaudio-utils.");
        finish();
    }

    std::vector<std::string> get_arguments(const std::string& command) const
    {
        std::vector<std::string> arguments;
        std::istringstream stream(command);
        std::string word;
        while (stream >> word)
        {
            const auto recording = recordings.find(text);
            arguments.push_back(word == "{text}"                                    ? text
                                : word == "{file}" && recording != recordings.end() ? recording->second
                                                                                    : word);
        }
        return arguments;
    }

    void finish()
    {
        queue.finish();
        text.clear();
        next_time = get_time() + 0.1; // 录音开头还有一点空白，两句之间一共停半秒，听得清楚
        publish("");
    }

    void publish(const std::string& value)
    {
        std_msgs::msg::String msg;
        msg.data = value;
        speaking_pub_->publish(msg);
    }

    std::vector<Sentence> sentences;
    std::string voice_dir;
    std::map<std::string, std::string> recordings; // 文字对应的录音文件
    std::vector<std::string> play_commands;
    std::vector<std::string> speak_commands;
    size_t play_index = 0;
    size_t speak_index = 0;
    VoiceQueue queue;
    ChildProcess process;
    std::string text; // 正在念的
    size_t tries = 0; // 这一句试过几个程序了
    double next_time = 0.0;

    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr speaking_pub_;
    rclcpp::Subscription<ElevatorPrompt>::SharedPtr prompt_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    const auto arguments = rclcpp::init_and_remove_ros_arguments(argc, argv);
    const auto node = std::make_shared<Voice>("voice");
    if (std::find(arguments.begin(), arguments.end(), "--list") != arguments.end())
    {
        node->print_sentences();
    }
    else
    {
        rclcpp::spin(node);
    }
    rclcpp::shutdown();
    return 0;
}
