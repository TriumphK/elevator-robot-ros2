#pragma once

namespace xju_elevator
{
/*
    每升高 1 m 气压下降多少 Pa：气压 × 0.03416 / 绝对温度，不是常数
    ---海平面 20 度是 11.8，零下 10 度是 13.2，40 度是 11.1；昆明 20 度是 9.4，拉萨是 7.6
       写死 12.0 的话，在昆明上 4 层会算成 3 层多一点
    ---configured 大于 0 就直接用它，0 表示按测到的气压算。井道里的气温不知道，按 15 度，
       零下 10 度到 40 度之间差不到 10%，这部分误差由检测器算进标准差
*/
inline double get_pa_per_meter(double configured, double pressure)
{
    if (configured > 0.0)
    {
        return configured;
    }
    const bool sane = pressure > 50000.0 && pressure < 110000.0;
    return 0.0341632 * (sane ? pressure : 101325.0) / 288.15;
}
} // namespace xju_elevator
