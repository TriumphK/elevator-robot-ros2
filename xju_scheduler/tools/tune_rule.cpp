#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "xju_scheduler/world_sampler.hpp"

using namespace xju_scheduler;

/*
    调规则法的几个数：在各种各样的日子里试，让平均扣的分最少
    ---办法是 CMA-ES：每轮在现在的数附近随机试十几组，往好的那几组靠
    ---每轮换一批日子，免得只适合那几天。最后把调好的数打印出来，填进 rule_policy.hpp
    用法: tune_rule [每轮几天] [几轮]
*/
class RuleTuner
{
public:
    static constexpr int N = RuleParams::COUNT;
    using Point = std::array<double, N>;

    explicit RuleTuner(int days): count(days)
    {
        for (int i = 0; i < CHECK; ++i)
        {
            check.emplace_back(sampler, 500000 + i);
        }
        deviation.fill(1.0);
        double sum = 0.0;
        for (int i = 0; i < PARENTS; ++i)
        {
            weight[i] = std::log(PARENTS + 0.5) - std::log(i + 1.0);
            sum += weight[i];
        }
        double squares = 0.0;
        for (double& value : weight)
        {
            value /= sum;
            squares += value * value;
        }
        effective = 1.0 / squares;
    }

    // 每个数是默认值乘 exp(x)
    static RuleParams decode(const Point& x)
    {
        RuleParams params;
        const auto values = params.get_values();
        for (int i = 0; i < N; ++i)
        {
            *values[i] *= std::exp(x[i]);
        }
        params.idle = std::min(params.idle, 0.95);
        params.leave = std::min(params.leave, 0.95);
        return params;
    }

    double evaluate_check(const Point& x) const
    {
        return evaluate(check, decode(x));
    }

    void step(int round)
    {
        std::vector<Lesson> lessons;
        for (int i = 0; i < count; ++i)
        {
            lessons.emplace_back(sampler, 100000 + 1000ull * round + i);
        }
        std::vector<std::pair<double, Point>> children(CHILDREN);
        for (auto& child : children)
        {
            for (int i = 0; i < N; ++i)
            {
                child.second[i] = mean[i] + sigma * std::sqrt(deviation[i]) * random.normal();
            }
            child.first = evaluate(lessons, decode(child.second));
        }
        std::sort(children.begin(), children.end());
        update(children);
    }

    Point mean{};
    double sigma = 0.35;

private:
    static constexpr int CHILDREN = 14;
    static constexpr int PARENTS = 7;
    static constexpr int CHECK = 1000;

    double evaluate(const std::vector<Lesson>& lessons, const RuleParams& params) const
    {
        std::vector<double> score(lessons.size());
        run_parallel(
            static_cast<int>(lessons.size()),
            [&]
            {
                return [&](int i)
                {
                    FleetSimulator sim = lessons[i].make_simulator();
                    // 每一天的分量由任务多少决定，不随正在试的数变
                    const double load = lessons[i].world.day.tasks / lessons[i].world.robot.robots;
                    const double usual =
                        150.0 + 60.0 * lessons[i].world.robot.robots + 0.6 * std::pow(std::max(0.0, load - 50.0), 2.0);
                    score[i] = run_rule(make_rule(params), sim) / usual;
                };
            },
            get_threads());
        double sum = 0.0;
        for (const double value : score)
        {
            sum += value;
        }
        return sum / score.size();
    }

    // CMA-ES 的更新，协方差只用对角线，几个数够用了
    void update(const std::vector<std::pair<double, Point>>& children)
    {
        const double n = N;
        const double cc = 4.0 / (n + 4.0);
        const double cs = (effective + 2.0) / (n + effective + 5.0);
        const double c1 = 2.0 / ((n + 1.3) * (n + 1.3) + effective);
        const double cm =
            std::min(1.0 - c1, 2.0 * (effective - 2.0 + 1.0 / effective) / ((n + 2.0) * (n + 2.0) + effective));
        const double expected = std::sqrt(n) * (1.0 - 1.0 / (4.0 * n) + 1.0 / (21.0 * n * n));
        const Point old = mean;
        double length = 0.0;
        for (int i = 0; i < N; ++i)
        {
            mean[i] = 0.0;
            double spread = 0.0;
            for (int k = 0; k < PARENTS; ++k)
            {
                const double y = (children[k].second[i] - old[i]) / sigma;
                mean[i] += weight[k] * children[k].second[i];
                spread += weight[k] * y * y;
            }
            const double move = (mean[i] - old[i]) / sigma;
            path_sigma[i] =
                (1.0 - cs) * path_sigma[i] + std::sqrt(cs * (2.0 - cs) * effective) * move / std::sqrt(deviation[i]);
            path[i] = (1.0 - cc) * path[i] + std::sqrt(cc * (2.0 - cc) * effective) * move;
            deviation[i] = (1.0 - c1 - cm) * deviation[i] + c1 * path[i] * path[i] + cm * spread;
            length += path_sigma[i] * path_sigma[i];
        }
        sigma *= std::exp(cs / (1.0 + cs) * (std::sqrt(length) / expected - 1.0));
    }

    int count;
    WorldSampler sampler;
    std::vector<Lesson> check;
    Random random{77};
    std::array<double, PARENTS> weight{};
    double effective = 1.0;
    Point deviation{};
    Point path{};
    Point path_sigma{};
};

int main(int argc, char** argv)
{
    const int days = argc > 1 ? std::atoi(argv[1]) : 400;
    const int rounds = argc > 2 ? std::atoi(argv[2]) : 60;
    RuleTuner tuner(days);
    RuleTuner::Point best = tuner.mean;
    double best_score = tuner.evaluate_check(best);
    std::printf("现在的数: %.4f\n", best_score);
    for (int k = 1; k <= rounds; ++k)
    {
        tuner.step(k);
        if (k % 10 == 0 || k == rounds)
        {
            const double score = tuner.evaluate_check(tuner.mean);
            std::printf("第 %3d 轮: %.4f, 步长 %.3f\n", k, score, tuner.sigma);
            std::fflush(stdout);
            if (score < best_score)
            {
                best_score = score;
                best = tuner.mean;
            }
        }
    }
    RuleParams params = RuleTuner::decode(best);
    static const std::array<const char*, RuleTuner::N> names = {
        "slack_scale", "ride_cost", "hold_flexible", "margin_normal", "margin_flexible", "idle", "leave"};
    std::printf("最好 %.4f\n", best_score);
    const auto values = params.get_values();
    for (int i = 0; i < RuleTuner::N; ++i)
    {
        std::printf("%s = %.4g\n", names[i], *values[i]);
    }
    return 0;
}
