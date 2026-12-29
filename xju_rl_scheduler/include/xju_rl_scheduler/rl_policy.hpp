#pragma once

#include "xju_scheduler/fleet_view.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <fstream>
#include <string>
#include <vector>

namespace xju_rl_scheduler
{
using xju_scheduler::Candidate;
using xju_scheduler::Estimator;
using xju_scheduler::FleetView;
using xju_scheduler::RobotView;
using xju_scheduler::TaskView;

/*
    把看到的情况和每一种安排变成一串数，交给网络打分
    ---COMMON 个是大家共用的：时间、电梯挤不挤、自己和别的机器人的电量、还有多少活
    ---ITEM 个是这一种安排自己的：来不来得及、要多久、坐几趟电梯、做完剩多少电
    ---都换算到 1 左右，训练起来才稳
*/
class RlFeatures
{
public:
    static constexpr int COMMON = 30;
    static constexpr int ITEM = 22;
    static constexpr int SIZE = COMMON + ITEM;

    static void make_common(const FleetView& view, const Estimator& estimator, float* out)
    {
        const RobotView& self = view.robots[view.robot];
        const double hour = std::fmod(view.time / xju_scheduler::HOUR, 24.0);
        int n = 0;
        out[n++] = static_cast<float>((hour - 13.0) / 6.0);
        // 现在和以后一段时间，等电梯大约多久
        for (double later : {0.0, 900.0, 1800.0, 3600.0, 7200.0})
        {
            out[n++] = static_cast<float>(estimator.profile.get(view.time + later) / 60.0 - 0.5);
        }
        out[n++] = static_cast<float>(view.wait_ratio - 1.0);
        out[n++] = static_cast<float>(self.battery);
        out[n++] = self.charging ? 1.0f : 0.0f;
        out[n++] = self.floor == estimator.robot.charger_floor ? 1.0f : 0.0f;
        out[n++] = static_cast<float>(self.walk / 60.0);
        // 训练时在 -0.7 到 1.2 之间。仿真的电池放快以后会大得多，不能原样给网络
        out[n++] = static_cast<float>(
            std::min(1.5, std::max(-1.0, estimator.robot.moving_power * 10.0 / estimator.robot.capacity - 2.0)));
        // 别的机器人
        int idle = 0;
        int charging = 0;
        double battery = 0.0;
        double lowest = 1.0;
        double soonest = 1800.0;
        const int others = static_cast<int>(view.robots.size()) - 1;
        for (int i = 0; i <= others; ++i)
        {
            const RobotView& robot = view.robots[i];
            if (i == view.robot)
            {
                continue;
            }
            idle += robot.available && !robot.charging ? 1 : 0;
            charging += robot.charging ? 1 : 0;
            battery += robot.battery;
            lowest = std::min(lowest, robot.battery);
            soonest = std::min(soonest, robot.free_time);
        }
        out[n++] = static_cast<float>(0.5 * others - 1.0);
        out[n++] = 0.5f * idle;
        out[n++] = 0.5f * charging;
        out[n++] = others > 0 ? static_cast<float>(battery / others) : 0.0f;
        out[n++] = static_cast<float>(lowest);
        out[n++] = static_cast<float>(soonest / 600.0);
        out[n++] = 0.5f * std::max(0, view.free_chargers);
        // 还没有派出去的活：三种各几件、几件已经晚了、几件快来不及、一共要干多久
        std::array<int, 3> count{};
        std::array<double, 3> hurry = {3.0, 3.0, 3.0};
        int late = 0;
        int soon = 0;
        double work = 0.0;
        for (const TaskView& task : view.tasks)
        {
            const double left = task.due - view.time;
            ++count[task.urgency];
            hurry[task.urgency] = std::min(hurry[task.urgency], left / 1200.0);
            late += left < 0.0 ? 1 : 0;
            soon += left >= 0.0 && left < 900.0 ? 1 : 0;
            work += task.load_work + task.unload_work + (task.from != task.to ? 120.0 : 0.0);
        }
        for (int k = 0; k < 3; ++k)
        {
            out[n++] = squash(count[k] / 4.0);
            out[n++] = static_cast<float>(std::max(-2.0, hurry[k]));
        }
        out[n++] = squash(late / 4.0);
        out[n++] = squash(soon / 4.0);
        out[n++] = squash(work / 1800.0 / view.robots.size());
        out[n++] = static_cast<float>(std::max(0.0, 19.5 - hour) / 12.0);
        while (n < COMMON)
        {
            out[n++] = 0.0f;
        }
    }

    static void make_item(const FleetView& view, const Estimator& estimator, const Candidate& item, float* out)
    {
        std::fill(out, out + ITEM, 0.0f);
        const RobotView& self = view.robots[view.robot];
        int n = 0;
        out[n++] = item.kind == xju_scheduler::GO_CHARGE ? 1.0f : 0.0f;
        out[n++] = item.kind == xju_scheduler::STAY ? 1.0f : 0.0f;
        out[n++] = static_cast<float>(item.rides * 0.5);
        out[n++] = static_cast<float>(item.lift_wait / 60.0);
        out[n++] = static_cast<float>(item.start / 300.0);
        out[n++] = static_cast<float>(item.finish / 300.0 - 1.0);
        out[n++] = static_cast<float>(item.battery);
        if (item.kind == xju_scheduler::DO_TASK)
        {
            const TaskView& task = view.tasks[item.task];
            const double slack = task.due - view.time - item.finish;
            out[n++] = task.urgency == xju_scheduler::URGENT ? 1.0f : 0.0f;
            out[n++] = task.urgency == xju_scheduler::NORMAL ? 1.0f : 0.0f;
            out[n++] = task.urgency == xju_scheduler::FLEXIBLE ? 1.0f : 0.0f;
            out[n++] = static_cast<float>(std::tanh(slack / 300.0));
            out[n++] = static_cast<float>(std::tanh(slack / 1800.0));
            out[n++] = static_cast<float>(std::tanh(slack / 7200.0));
            out[n++] = slack < 0.0 ? 1.0f : 0.0f;
            out[n++] = static_cast<float>(std::tanh((view.time - task.time) / 1800.0));
            out[n++] = task.from == self.floor ? 1.0f : 0.0f;
            out[n++] = task.to == estimator.robot.charger_floor ? 1.0f : 0.0f;
            // 换别的机器人去会不会更快
            out[n++] = static_cast<float>(std::tanh((item.other_start - item.start) / 200.0));
            out[n++] = item.other_idle ? 1.0f : 0.0f;
            // 送到的那一层还有没有别的活，有的话顺路
            int there = 0;
            for (const TaskView& other : view.tasks)
            {
                there += other.id != task.id && other.from == task.to ? 1 : 0;
            }
            out[n++] = squash(there / 2.0);
            out[n++] = static_cast<float>(task.load_work + task.unload_work) / 600.0f;
            out[n++] = static_cast<float>(estimator.profile.get(view.time + item.finish) / 60.0 - 0.5);
        }
    }

private:
    static float squash(double x)
    {
        return static_cast<float>(x / (1.0 + x));
    }
};

/*
    两层的小网络，给一种安排打一个分。几种安排各打一次，分最高的就是要选的
    ---一共七千多个数，写在一个文本文件里，不用装 PyTorch，电脑上算一次几十微秒
*/
class RlPolicy
{
public:
    static constexpr const char* FORMAT = "xju_rl_scheduler_1"; // 网络文件的开头，输入的算法改了就换一个
    static constexpr int INPUT = RlFeatures::SIZE;
    static constexpr int HIDDEN = 64;
    static constexpr int TRAINED_ROBOTS = 4; // 训练时最多几台机器人。再多没有练过，不保证比规则法好

    struct Layer
    {
        std::array<float, HIDDEN * INPUT> w1{}; // 第一层，按输入排：w1[i * HIDDEN + j]
        std::array<float, HIDDEN> b1{};
        std::array<float, HIDDEN * HIDDEN> w2{};
        std::array<float, HIDDEN> b2{};
        std::array<float, HIDDEN> w3{};
        float b3 = 0.0f;
    };

    bool load(const std::string& path)
    {
        std::ifstream file(path);
        std::string name;
        int input = 0;
        int hidden = 0;
        if (!(file >> name >> input >> hidden) || name != FORMAT || input != INPUT || hidden != HIDDEN)
        {
            return false;
        }
        visit([&file](float& value) { file >> value; });
        return static_cast<bool>(file);
    }

    bool save(const std::string& path)
    {
        std::ofstream file(path);
        file.precision(8);
        file << FORMAT << " " << INPUT << " " << HIDDEN << "\n";
        int n = 0;
        visit([&file, &n](float& value) { file << value << (++n % 16 == 0 ? "\n" : " "); });
        file << "\n";
        return static_cast<bool>(file);
    }

    // 共用的那一部分只算一次
    int select(const FleetView& view, const std::vector<Candidate>& candidates, const Estimator& estimator) const
    {
        std::array<float, RlFeatures::COMMON> common;
        RlFeatures::make_common(view, estimator, common.data());
        std::array<float, HIDDEN> base = layer.b1;
        add_inputs(common.data(), 0, RlFeatures::COMMON, base);
        int best = 0;
        float best_score = 0.0f;
        for (int i = 0; i < static_cast<int>(candidates.size()); ++i)
        {
            std::array<float, RlFeatures::ITEM> item;
            RlFeatures::make_item(view, estimator, candidates[i], item.data());
            const float score = run(base, item.data());
            if (i == 0 || score > best_score)
            {
                best = i;
                best_score = score;
            }
        }
        return best;
    }

    template <typename Function>
    void visit(Function function)
    {
        for (float& value : layer.w1)
        {
            function(value);
        }
        for (float& value : layer.b1)
        {
            function(value);
        }
        for (float& value : layer.w2)
        {
            function(value);
        }
        for (float& value : layer.b2)
        {
            function(value);
        }
        for (float& value : layer.w3)
        {
            function(value);
        }
        function(layer.b3);
    }

    Layer layer;

private:
    void add_inputs(const float* input, int first, int count, std::array<float, HIDDEN>& sum) const
    {
        for (int i = 0; i < count; ++i)
        {
            const float x = input[i];
            const float* w = &layer.w1[(first + i) * HIDDEN];
            for (int j = 0; j < HIDDEN; ++j)
            {
                sum[j] += x * w[j];
            }
        }
    }

    float run(std::array<float, HIDDEN> h1, const float* item) const
    {
        add_inputs(item, RlFeatures::COMMON, RlFeatures::ITEM, h1);
        std::array<float, HIDDEN> h2 = layer.b2;
        for (int i = 0; i < HIDDEN; ++i)
        {
            const float x = std::tanh(h1[i]);
            const float* w = &layer.w2[i * HIDDEN];
            for (int j = 0; j < HIDDEN; ++j)
            {
                h2[j] += x * w[j];
            }
        }
        float out = layer.b3;
        for (int j = 0; j < HIDDEN; ++j)
        {
            out += layer.w3[j] * std::tanh(h2[j]);
        }
        return out;
    }
};
} // namespace xju_rl_scheduler
