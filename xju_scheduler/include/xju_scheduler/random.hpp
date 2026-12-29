#pragma once

#include <cmath>
#include <cstdint>

namespace xju_scheduler
{
/*
    随机数。标准库的分布在不同编译器上结果不一样，这里自己算，换一台电脑也能重复出同样的一天
*/
class Random
{
public:
    explicit Random(uint64_t seed = 1)
    {
        // splitmix64，把相近的种子打散
        for (auto& word : state)
        {
            seed += 0x9E3779B97F4A7C15ull;
            uint64_t z = seed;
            z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
            z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
            word = z ^ (z >> 31);
        }
    }

    uint64_t next()
    {
        const uint64_t result = rotate(state[1] * 5, 7) * 9;
        const uint64_t t = state[1] << 17;
        state[2] ^= state[0];
        state[3] ^= state[1];
        state[1] ^= state[2];
        state[0] ^= state[3];
        state[2] ^= t;
        state[3] = rotate(state[3], 45);
        return result;
    }

    double uniform()
    {
        return static_cast<double>(next() >> 11) * 0x1.0p-53;
    }

    double uniform(double low, double high)
    {
        return low + (high - low) * uniform();
    }

    int index(int count)
    {
        return static_cast<int>(uniform() * count);
    }

    double exponential(double mean)
    {
        return -mean * std::log(1.0 - uniform());
    }

    double normal()
    {
        return std::sqrt(-2.0 * std::log(1.0 - uniform())) * std::cos(6.283185307179586 * uniform());
    }

private:
    static uint64_t rotate(uint64_t x, int k)
    {
        return (x << k) | (x >> (64 - k));
    }

    uint64_t state[4];
};
} // namespace xju_scheduler
