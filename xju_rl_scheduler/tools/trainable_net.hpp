#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

#include "xju_rl_scheduler/rl_policy.hpp"
#include "xju_scheduler/random.hpp"

namespace xju_rl_scheduler
{
using xju_scheduler::Random;

/*
    和 RlPolicy 一样的网络，多了求梯度和更新
    ---输入分两段：COMMON 个大家共用，每种安排各有 ITEM 个。共用的部分只算一次
    ---估值网络也用它，没有 ITEM 那一段，只打一个分
*/
class TrainableNet
{
public:
    static constexpr int HIDDEN = RlPolicy::HIDDEN;
    static constexpr int COMMON = RlFeatures::COMMON;
    static constexpr int ITEM = RlFeatures::ITEM;
    static constexpr int SIZE = HIDDEN * RlPolicy::INPUT + HIDDEN + HIDDEN * HIDDEN + HIDDEN + HIDDEN + 1;

    // 往前算时两层的结果，求梯度时要用
    struct Tape
    {
        std::vector<float> first;
        std::vector<float> second;
    };

    using Gradient = std::vector<float>;

    TrainableNet(): weight(SIZE, 0.0f), momentum(SIZE, 0.0f), square(SIZE, 0.0f)
    {
    }

    void randomize(Random& random, float last)
    {
        std::fill(weight.begin(), weight.end(), 0.0f);
        fill(W1, HIDDEN * RlPolicy::INPUT, 1.0f / std::sqrt(static_cast<float>(RlPolicy::INPUT)), random);
        fill(W2, HIDDEN * HIDDEN, 1.0f / std::sqrt(static_cast<float>(HIDDEN)), random);
        fill(W3, HIDDEN, last / std::sqrt(static_cast<float>(HIDDEN)), random);
    }

    // 给 count 种安排各打一个分。items 为空时没有自己的那一段
    void forward(const float* common, const float* items, int count, float* out, Tape& tape) const
    {
        tape.first.resize(count * HIDDEN);
        tape.second.resize(count * HIDDEN);
        std::array<float, HIDDEN> base;
        std::copy_n(&weight[B1], HIDDEN, base.begin());
        for (int i = 0; i < COMMON; ++i)
        {
            add(&weight[W1 + i * HIDDEN], common[i], base.data());
        }
        for (int k = 0; k < count; ++k)
        {
            float* first = &tape.first[k * HIDDEN];
            float* second = &tape.second[k * HIDDEN];
            std::copy(base.begin(), base.end(), first);
            for (int i = 0; items != nullptr && i < ITEM; ++i)
            {
                add(&weight[W1 + (COMMON + i) * HIDDEN], items[k * ITEM + i], first);
            }
            squash(first);
            std::copy_n(&weight[B2], HIDDEN, second);
            for (int i = 0; i < HIDDEN; ++i)
            {
                add(&weight[W2 + i * HIDDEN], first[i], second);
            }
            squash(second);
            out[k] = weight[B3] + dot(&weight[W3], second);
        }
    }

    // slope 是损失对每个分的导数，把对每个权重的导数加到 gradient 里
    void backward(const float* common, const float* items, int count, const float* slope, const Tape& tape,
                  Gradient& gradient) const
    {
        std::array<float, HIDDEN> sum{};
        for (int k = 0; k < count; ++k)
        {
            if (slope[k] == 0.0f)
            {
                continue;
            }
            const float* first = &tape.first[k * HIDDEN];
            const float* second = &tape.second[k * HIDDEN];
            std::array<float, HIDDEN> back_second;
            std::array<float, HIDDEN> back_first;
            gradient[B3] += slope[k];
            for (int j = 0; j < HIDDEN; ++j)
            {
                gradient[W3 + j] += slope[k] * second[j];
                back_second[j] = slope[k] * weight[W3 + j] * (1.0f - second[j] * second[j]);
                gradient[B2 + j] += back_second[j];
            }
            for (int i = 0; i < HIDDEN; ++i)
            {
                add(back_second.data(), first[i], &gradient[W2 + i * HIDDEN]);
                back_first[i] = dot(&weight[W2 + i * HIDDEN], back_second.data()) * (1.0f - first[i] * first[i]);
                sum[i] += back_first[i];
            }
            for (int i = 0; items != nullptr && i < ITEM; ++i)
            {
                add(back_first.data(), items[k * ITEM + i], &gradient[W1 + (COMMON + i) * HIDDEN]);
            }
        }
        add(sum.data(), 1.0f, &gradient[B1]);
        for (int i = 0; i < COMMON; ++i)
        {
            add(sum.data(), common[i], &gradient[W1 + i * HIDDEN]);
        }
    }

    // Adam 更新一步。梯度太大就按比例缩小到 limit
    void update(const Gradient& gradient, float rate, float limit)
    {
        double norm = 0.0;
        for (const float value : gradient)
        {
            norm += static_cast<double>(value) * value;
        }
        norm = std::sqrt(norm);
        const float scale = norm > limit ? static_cast<float>(limit / norm) : 1.0f;
        ++steps;
        const float fix_momentum = 1.0f - std::pow(0.9f, static_cast<float>(steps));
        const float fix_square = 1.0f - std::pow(0.999f, static_cast<float>(steps));
        for (int i = 0; i < SIZE; ++i)
        {
            const float value = gradient[i] * scale;
            momentum[i] = 0.9f * momentum[i] + 0.1f * value;
            square[i] = 0.999f * square[i] + 0.001f * value * value;
            weight[i] -= rate * (momentum[i] / fix_momentum) / (std::sqrt(square[i] / fix_square) + 1e-6f);
        }
    }

    // 往另一个网络靠近一点，用来求最近几轮的平均
    void blend(const TrainableNet& other, float share)
    {
        for (int i = 0; i < SIZE; ++i)
        {
            weight[i] += share * (other.weight[i] - weight[i]);
        }
    }

    // 和 RlPolicy 互相转换，两边权重的顺序一样
    RlPolicy to_policy() const
    {
        RlPolicy net;
        int i = 0;
        net.visit([this, &i](float& value) { value = weight[i++]; });
        return net;
    }

    void from_policy(RlPolicy& net)
    {
        int i = 0;
        net.visit([this, &i](float& value) { weight[i++] = value; });
    }

    std::vector<float> weight;

private:
    // 各段权重从哪里开始
    static constexpr int W1 = 0;
    static constexpr int B1 = W1 + HIDDEN * RlPolicy::INPUT;
    static constexpr int W2 = B1 + HIDDEN;
    static constexpr int B2 = W2 + HIDDEN * HIDDEN;
    static constexpr int W3 = B2 + HIDDEN;
    static constexpr int B3 = W3 + HIDDEN;

    static void add(const float* row, float scale, float* out)
    {
        for (int j = 0; j < HIDDEN; ++j)
        {
            out[j] += scale * row[j];
        }
    }

    static float dot(const float* a, const float* b)
    {
        float sum = 0.0f;
        for (int j = 0; j < HIDDEN; ++j)
        {
            sum += a[j] * b[j];
        }
        return sum;
    }

    static void squash(float* values)
    {
        for (int j = 0; j < HIDDEN; ++j)
        {
            values[j] = std::tanh(values[j]);
        }
    }

    void fill(int first, int count, float scale, Random& random)
    {
        for (int i = 0; i < count; ++i)
        {
            weight[first + i] = scale * static_cast<float>(random.normal());
        }
    }

    std::vector<float> momentum;
    std::vector<float> square;
    int steps = 0;
};
} // namespace xju_rl_scheduler
