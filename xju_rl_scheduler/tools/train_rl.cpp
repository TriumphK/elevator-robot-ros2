#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "trainable_net.hpp"
#include "xju_scheduler/world_sampler.hpp"

using namespace xju_scheduler;
using namespace xju_rl_scheduler;

/*
    用强化学习（PPO）训练派活的网络，不用 PyTorch，也不用显卡
    ---先照规则法学一遍，再自己试：派得比预想的好，以后就多这样派，差就少这样派，反复几千万次
    ---每一轮：一百多个随机的日子各跑一天，记下每次看到的情况、怎么派的、后来扣了多少分，再改网络
    ---后来扣的分按时间打折，tau 秒以后的只算三分之一。去充电的好处要几个小时以后才看得出来，所以要看得远
    ---两个网络：一个派活，一个估计以后还要扣多少分。只有派活的要存下来，存的是最近十几轮的平均，比单独一轮的稳
*/
class RlTrainer
{
public:
    struct Options
    {
        std::string output = "rl_policy.txt";
        std::string from; // 从这个网络接着练，不填就从头开始
        int rounds = 900;
        int days = 160; // 每轮多少天
        int clone = 40; // 先照规则法学几轮
        uint64_t seed = 1;
        double rate = 6e-4;
        double entropy = 0.01; // 鼓励多试，慢慢减到 0
        double tau = 18000.0;  // s
    };

    explicit RlTrainer(const Options& values): options(values), random(values.seed)
    {
        actor.randomize(random, 0.01f);
        critic.randomize(random, 1.0f);
        // 检查用的日子，训练里没有
        for (int i = 0; i < CHECK; ++i)
        {
            check.emplace_back(sampler, 500000 + i);
        }
        references.resize(CHECK);
        run_parallel(
            CHECK, [this] { return [this](int i) { references[i] = check[i].get_reference(rule); }; }, get_threads());
        for (const double value : references)
        {
            rule_cost += (value - 60.0) / CHECK;
            rule_score += (value - 60.0) / value / CHECK;
        }
    }

    bool run()
    {
        const auto start = std::chrono::steady_clock::now();
        std::printf("检查用 %d 天，规则法平均扣 %.1f 分。先照规则法学，再自己试\n", CHECK, rule_cost);
        std::fflush(stdout);
        if (!options.from.empty())
        {
            RlPolicy net;
            if (!net.load(options.from))
            {
                std::printf("读不了 %s\n", options.from.c_str());
                return false;
            }
            actor.from_policy(net);
            // 估值网络是新的，先让它跟上
            for (int k = 0; k < 25; ++k)
            {
                Batch batch = collect(9000000 + 1000ull * k, false);
                improve(batch, Mode::ONLY_VALUE, 3, 1e-3f, 0.0f);
            }
        }
        for (int k = 0; options.from.empty() && k < options.clone; ++k)
        {
            Batch batch = collect(1000000 + 1000ull * k, true);
            improve(batch, Mode::IMITATE, 2, 1e-3f, 0.0f);
        }
        average = actor;
        std::printf("开始时: 扣的分是规则法的 %.3f\n", run_check().first);
        double best = 1e9;
        double decisions = 0.0;
        for (int k = 1; k <= options.rounds; ++k)
        {
            const float left = 1.0f - static_cast<float>(k - 1) / options.rounds;
            Batch batch = collect(20000000ull * options.seed + 1000ull * k, false);
            decisions += batch.steps.size();
            improve(batch, Mode::PPO, 4, static_cast<float>(options.rate) * (0.1f + 0.9f * left),
                    static_cast<float>(options.entropy) * left);
            average.blend(actor, 0.1f);
            if (k % 25 == 0 || k == options.rounds)
            {
                const auto result = run_check();
                const bool better = result.first < best;
                if (better)
                {
                    best = result.first;
                    average.to_policy().save(options.output);
                }
                std::printf("第 %4d 轮, %5.0f 万次决定: 扣的分是规则法的 %.3f, 平均 %.1f 分%s, %.0f s\n", k,
                            decisions / 1e4, result.first, result.second, better ? " *" : "",
                            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
                std::fflush(stdout);
            }
        }
        std::printf("最好是规则法的 %.3f, 存在 %s\n", best, options.output.c_str());
        return true;
    }

private:
    static constexpr int CHECK = 1000;
    static constexpr int MINIBATCH = 2048;
    static constexpr int MAX_CHOICES = 32;
    static constexpr float SCALE = 20.0f;  // 一天的分换算到 20 左右，网络好学
    static constexpr double LOOK = 2400.0; // 算“比预想的好多少”时，至少往后看多久 s

    enum class Mode
    {
        IMITATE,
        ONLY_VALUE,
        PPO
    };

    // 派了一次活
    struct Step
    {
        std::array<float, RlFeatures::COMMON> common;
        int first = 0; // 每种安排的输入从 Batch::items 的哪里开始
        int count = 0;
        int choice = 0;
        float log_probability = 0.0f;
        float value = 0.0f;
        float reward = 0.0f;
        float discount = 0.0f; // 到下一次派活隔了多久，折成多少
        float trace = 0.95f; // GAE 的 lambda。机器人越多派得越勤，要取大一些，看的时间才不会变短
        float advantage = 0.0f;
        float target = 0.0f;
    };

    struct Batch
    {
        std::vector<Step> steps;
        std::vector<float> items;
    };

    // 每个线程一份
    struct Scratch
    {
        TrainableNet::Tape tape;
        std::array<float, MAX_CHOICES> score;
        std::array<float, MAX_CHOICES> probability;
        std::array<float, MAX_CHOICES> slope;
    };

    static void softmax(int count, Scratch& scratch)
    {
        const float top = *std::max_element(scratch.score.begin(), scratch.score.begin() + count);
        float sum = 0.0f;
        for (int i = 0; i < count; ++i)
        {
            scratch.probability[i] = std::exp(scratch.score[i] - top);
            sum += scratch.probability[i];
        }
        for (int i = 0; i < count; ++i)
        {
            scratch.probability[i] /= sum;
        }
    }

    // 跑一天，把每一次派活都记下来
    void play(const Lesson& lesson, bool teacher, Random& pick, Scratch& scratch, Batch& batch) const
    {
        const float scale = static_cast<float>(SCALE / lesson.get_reference(rule));
        FleetSimulator sim = lesson.make_simulator();
        const size_t begin = batch.steps.size();
        double last_time = 0.0;
        while (sim.advance() >= 0)
        {
            const float cost = static_cast<float>(sim.take_cost()) * scale;
            if (batch.steps.size() > begin)
            {
                batch.steps.back().reward = -cost;
                const double gap = sim.get_time() - last_time;
                batch.steps.back().discount = static_cast<float>(std::exp(-gap / options.tau));
                batch.steps.back().trace = static_cast<float>(std::max(0.95, std::exp(-gap / LOOK)));
            }
            last_time = sim.get_time();
            const auto& candidates = sim.get_candidates();
            Step step;
            step.first = static_cast<int>(batch.items.size());
            step.count = static_cast<int>(candidates.size());
            RlFeatures::make_common(sim.get_view(), sim.get_estimator(), step.common.data());
            batch.items.resize(step.first + step.count * RlFeatures::ITEM);
            float* items = &batch.items[step.first];
            for (int i = 0; i < step.count; ++i)
            {
                RlFeatures::make_item(sim.get_view(), sim.get_estimator(), candidates[i], items + i * RlFeatures::ITEM);
            }
            actor.forward(step.common.data(), items, step.count, scratch.score.data(), scratch.tape);
            softmax(step.count, scratch);
            if (teacher)
            {
                step.choice = select_rule(rule, sim);
            }
            else
            {
                double chance = pick.uniform();
                while (step.choice + 1 < step.count && (chance -= scratch.probability[step.choice]) > 0.0)
                {
                    ++step.choice;
                }
            }
            step.log_probability = std::log(std::max(1e-8f, scratch.probability[step.choice]));
            critic.forward(step.common.data(), nullptr, 1, &step.value, scratch.tape);
            batch.steps.push_back(step);
            sim.apply(step.choice);
        }
        if (batch.steps.size() == begin)
        {
            return;
        }
        batch.steps.back().reward = -static_cast<float>(sim.take_cost()) * scale;
        // 从后往前，算每一次比预想的好多少（GAE）
        float advantage = 0.0f;
        float next_value = 0.0f;
        for (size_t i = batch.steps.size(); i-- > begin;)
        {
            Step& step = batch.steps[i];
            const float surprise = step.reward + step.discount * next_value - step.value;
            advantage = surprise + step.trace * step.discount * advantage;
            step.advantage = advantage;
            step.target = advantage + step.value;
            next_value = step.value;
        }
    }

    Batch collect(uint64_t seed, bool teacher) const
    {
        std::vector<Batch> days(options.days);
        run_parallel(
            options.days,
            [&]
            {
                auto scratch = std::make_shared<Scratch>();
                return [&, scratch](int i)
                {
                    Random pick(seed * 7 + i);
                    play(Lesson(sampler, seed + i), teacher, pick, *scratch, days[i]);
                };
            },
            get_threads());
        Batch all;
        for (const Batch& day : days)
        {
            const int offset = static_cast<int>(all.items.size());
            for (Step step : day.steps)
            {
                step.first += offset;
                all.steps.push_back(step);
            }
            all.items.insert(all.items.end(), day.items.begin(), day.items.end());
        }
        return all;
    }

    // 一次派活对两个网络的梯度
    void add_gradient(const Batch& batch, const Step& step, Mode mode, float entropy, Scratch& scratch,
                      TrainableNet::Gradient& actor_gradient, TrainableNet::Gradient& critic_gradient) const
    {
        if (mode != Mode::ONLY_VALUE)
        {
            const float* items = &batch.items[step.first];
            actor.forward(step.common.data(), items, step.count, scratch.score.data(), scratch.tape);
            softmax(step.count, scratch);
            float disorder = 0.0f;
            for (int i = 0; i < step.count; ++i)
            {
                disorder -= scratch.probability[i] * std::log(scratch.probability[i] + 1e-8f);
            }
            // PPO：和当初派的时候差得太多，就不再往那个方向改
            const float ratio = std::exp(std::log(scratch.probability[step.choice] + 1e-8f) - step.log_probability);
            const bool enough = (step.advantage > 0.0f && ratio > 1.2f) || (step.advantage < 0.0f && ratio < 0.8f);
            const float push = mode == Mode::IMITATE ? -1.0f : enough ? 0.0f : -step.advantage * ratio;
            for (int i = 0; i < step.count; ++i)
            {
                const float p = scratch.probability[i];
                scratch.slope[i] =
                    push * ((i == step.choice ? 1.0f : 0.0f) - p) + entropy * p * (std::log(p + 1e-8f) + disorder);
            }
            actor.backward(step.common.data(), items, step.count, scratch.slope.data(), scratch.tape, actor_gradient);
        }
        float value = 0.0f;
        critic.forward(step.common.data(), nullptr, 1, &value, scratch.tape);
        const float slope = std::max(-10.0f, std::min(10.0f, value - step.target));
        critic.backward(step.common.data(), nullptr, 1, &slope, scratch.tape, critic_gradient);
    }

    void improve(Batch& batch, Mode mode, int epochs, float rate, float entropy)
    {
        normalize(batch);
        const int total = static_cast<int>(batch.steps.size());
        const int threads = get_threads();
        std::vector<int> order(total);
        for (int i = 0; i < total; ++i)
        {
            order[i] = i;
        }
        for (int epoch = 0; epoch < epochs; ++epoch)
        {
            for (int i = total - 1; i > 0; --i)
            {
                std::swap(order[i], order[random.index(i + 1)]);
            }
            for (int first = 0; first + MINIBATCH / 2 < total; first += MINIBATCH)
            {
                const int last = std::min(total, first + MINIBATCH);
                std::vector<TrainableNet::Gradient> actor_part(threads, TrainableNet::Gradient(TrainableNet::SIZE));
                std::vector<TrainableNet::Gradient> critic_part(threads, TrainableNet::Gradient(TrainableNet::SIZE));
                run_parallel(
                    threads,
                    [&]
                    {
                        return [&](int part)
                        {
                            Scratch scratch;
                            for (int i = first + part; i < last; i += threads)
                            {
                                add_gradient(batch, batch.steps[order[i]], mode, entropy, scratch, actor_part[part],
                                             critic_part[part]);
                            }
                        };
                    },
                    threads);
                merge(actor_part, last - first);
                merge(critic_part, last - first);
                if (mode != Mode::ONLY_VALUE)
                {
                    actor.update(actor_part[0], rate, 0.5f);
                }
                critic.update(critic_part[0], mode == Mode::PPO ? 3.0f * rate : 1e-3f, 2.0f);
            }
        }
    }

    static void merge(std::vector<TrainableNet::Gradient>& parts, int count)
    {
        for (size_t k = 1; k < parts.size(); ++k)
        {
            for (int i = 0; i < TrainableNet::SIZE; ++i)
            {
                parts[0][i] += parts[k][i];
            }
        }
        for (float& value : parts[0])
        {
            value /= count;
        }
    }

    static void normalize(Batch& batch)
    {
        double mean = 0.0;
        double square = 0.0;
        for (const Step& step : batch.steps)
        {
            mean += step.advantage;
            square += static_cast<double>(step.advantage) * step.advantage;
        }
        mean /= batch.steps.size();
        const double deviation = std::sqrt(square / batch.steps.size() - mean * mean) + 1e-6;
        for (Step& step : batch.steps)
        {
            // 有的日子怎么派都忙不过来，差得特别多，不能让它们带偏别的日子
            const float value = static_cast<float>((step.advantage - mean) / deviation);
            step.advantage = std::max(-5.0f, std::min(5.0f, value));
        }
    }

    // 在没练过的日子里，扣的分是规则法的几成，平均扣多少
    std::pair<double, double> run_check() const
    {
        const RlPolicy net = average.to_policy();
        std::vector<double> cost(CHECK);
        run_parallel(
            CHECK,
            [&]
            {
                return [&](int i)
                {
                    FleetSimulator sim = check[i].make_simulator();
                    while (sim.advance() >= 0)
                    {
                        sim.apply(net.select(sim.get_view(), sim.get_candidates(), sim.get_estimator()));
                    }
                    cost[i] = sim.get_result().cost;
                };
            },
            get_threads());
        double score = 0.0;
        double mean = 0.0;
        for (int i = 0; i < CHECK; ++i)
        {
            score += cost[i] / references[i] / CHECK;
            mean += cost[i] / CHECK;
        }
        return {score / rule_score, mean};
    }

    Options options;
    Random random;
    WorldSampler sampler;
    RulePolicy rule = make_rule();
    TrainableNet actor;
    TrainableNet average;
    TrainableNet critic;
    std::vector<Lesson> check;
    std::vector<double> references;
    double rule_cost = 0.0;
    double rule_score = 0.0;
};

int main(int argc, char** argv)
{
    RlTrainer::Options options;
    const std::map<std::string, std::function<void(const std::string&)>> names = {
        {"--output", [&](const std::string& v) { options.output = v; }},
        {"--from", [&](const std::string& v) { options.from = v; }},
        {"--rounds", [&](const std::string& v) { options.rounds = std::stoi(v); }},
        {"--days", [&](const std::string& v) { options.days = std::stoi(v); }},
        {"--clone", [&](const std::string& v) { options.clone = std::stoi(v); }},
        {"--seed", [&](const std::string& v) { options.seed = std::stoull(v); }},
        {"--rate", [&](const std::string& v) { options.rate = std::stod(v); }},
        {"--entropy", [&](const std::string& v) { options.entropy = std::stod(v); }},
        {"--tau", [&](const std::string& v) { options.tau = std::stod(v); }}};
    for (int i = 1; i < argc; i += 2)
    {
        const auto item = names.find(argv[i]);
        if (item == names.end() || i + 1 >= argc)
        {
            std::printf(
                "用法: train_rl [--output 文件] [--from 文件] [--rounds 轮数] [--days 每轮天数] [--clone "
                "先学几轮]\n"
                "               [--seed 种子] [--rate 学习率] [--entropy 多试的程度] [--tau 看多远 s]\n");
            return 1;
        }
        item->second(argv[i + 1]);
    }
    return RlTrainer(options).run() ? 0 : 1;
}
