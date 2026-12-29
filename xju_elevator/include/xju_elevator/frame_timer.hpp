#pragma once

#include <cmath>

namespace xju_elevator
{
/*
    这一帧数据离上一帧多久
    ---按数据自己的时间戳算，网络忽快忽慢不影响
    ---电脑对时会让系统时间跳一下，数据可能正好也断了一阵。往回跳的时候，只看时间戳两者会抵消，看上去像没有断过
       所以和不受对时影响的时钟比一比，把跳的那一部分去掉
*/
class FrameTimer
{
public:
    // stamp 是数据的时间戳；now 和 steady 是收到它的时候，系统时钟和不受对时影响的时钟的读数
    // simulated 表示用的是仿真时间，它和真实的时间本来就快慢不同。返回值不大于 0 时，这一帧不能用
    double get_dt(double stamp, double now, double steady, bool simulated)
    {
        const double passed = steady - last_steady;
        const double jump = now - last_now - passed;
        double dt = stamp - last_stamp;
        if (simulated)
        {
            dt = dt <= 0.0 && passed > 0.2 ? passed : dt; // 仿真重新开始了
        }
        else if (std::fabs(jump) > 0.1 && std::fabs(dt - jump - passed) < std::fabs(dt - passed))
        {
            dt -= jump; // 时间戳是跳之前打的、跳之后才收到，就不用去掉
        }
        dt = started ? dt : 0.0;
        started = true;
        last_stamp = stamp;
        last_now = now;
        last_steady = steady;
        return dt;
    }

private:
    bool started = false;
    double last_stamp = 0.0;
    double last_now = 0.0;
    double last_steady = 0.0;
};
} // namespace xju_elevator
