#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace xju_elevator
{
/*
    5 维卡尔曼滤波，状态 x = [h, v, a, b, d]
    ---h 高度 m，v 升降速度 m/s，a 升降加速度 m/s^2，b 加速度计零偏 m/s^2，d 气压高度的偏置 m
    ---量测都是标量，逐个更新，不需要矩阵求逆
*/
namespace kalman_5d
{
constexpr int N = 5;
enum Index
{
    H = 0,
    V = 1,
    A = 2,
    B = 3,
    D = 4
};

using Vec = std::array<double, N>;
using Mat = std::array<Vec, N>;

inline Mat identity()
{
    Mat m{};
    for (int i = 0; i < N; ++i)
    {
        m[i][i] = 1.0;
    }
    return m;
}

// 只有一个或两个分量为 1 的量测方向
inline Vec row(int i, int j = -1)
{
    Vec h{};
    h[i] = 1.0;
    if (j >= 0)
    {
        h[j] = 1.0;
    }
    return h;
}

inline void symmetrize(Mat& p)
{
    for (int i = 0; i < N; ++i)
    {
        for (int j = i + 1; j < N; ++j)
        {
            p[i][j] = p[j][i] = 0.5 * (p[i][j] + p[j][i]);
        }
        p[i][i] = std::max(p[i][i], 0.0);
    }
}

// x = F x, P = F P F' + Q
inline void predict(Vec& x, Mat& p, const Mat& f, const Mat& q)
{
    Vec next{};
    Mat fp{};
    for (int i = 0; i < N; ++i)
    {
        for (int k = 0; k < N; ++k)
        {
            if (f[i][k] == 0.0)
            {
                continue;
            }
            next[i] += f[i][k] * x[k];
            for (int j = 0; j < N; ++j)
            {
                fp[i][j] += f[i][k] * p[k][j];
            }
        }
    }
    x = next;
    p = q;
    for (int i = 0; i < N; ++i)
    {
        for (int j = 0; j < N; ++j)
        {
            for (int k = 0; k < N; ++k)
            {
                p[i][j] += fp[i][k] * f[j][k];
            }
        }
    }
    symmetrize(p);
}

// 新息 y 和它的方差 s
inline void innovation(const Vec& x, const Mat& p, const Vec& h, double z, double r, double& y, double& s)
{
    y = z;
    s = r;
    for (int i = 0; i < N; ++i)
    {
        y -= h[i] * x[i];
        for (int j = 0; j < N; ++j)
        {
            s += h[i] * p[i][j] * h[j];
        }
    }
}

// 标量量测更新，返回对数似然
inline double update(Vec& x, Mat& p, const Vec& h, double z, double r)
{
    double y = 0.0;
    double s = 0.0;
    innovation(x, p, h, z, r, y, s);
    if (!(s > 0.0))
    {
        return 0.0;
    }
    Vec ph{};
    for (int i = 0; i < N; ++i)
    {
        for (int j = 0; j < N; ++j)
        {
            ph[i] += p[i][j] * h[j];
        }
    }
    for (int i = 0; i < N; ++i)
    {
        x[i] += ph[i] / s * y;
        for (int j = 0; j < N; ++j)
        {
            p[i][j] -= ph[i] * ph[j] / s;
        }
    }
    symmetrize(p);
    return -0.5 * (std::log(2.0 * M_PI * s) + y * y / s);
}
} // namespace kalman_5d
} // namespace xju_elevator
