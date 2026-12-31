#pragma once

#include <algorithm>
#include <cmath>

namespace xju_pnc
{
/*
    车头、车尾都能走时，要不要用车尾朝前。角度都是弧度
    ---start 是路的开头在车的哪个方向，以车头为 0；finish 是车头朝前走到终点以后，还要转多少才是终点的朝向
    ---有一头已经对着路了，差不到 aligned，就用那一头
    ---近处挪一下，near 是 true：看哪一头一共转得少，到了以后还要转的也算上。只看开头的话，会倒着挪过去再原地掉头，
       车身从站在旁边的人跟前扫过去，还多花好几秒
    ---路长的，比如进出轿厢：哪一头近用哪一头，早一点动起来。门几秒就关，剩下的到了再转
*/
inline bool is_tail_first(double start, double finish, bool near, double aligned)
{
    const auto get_turn = [](double angle) { return std::fabs(std::remainder(angle, 2.0 * M_PI)); };
    const double head = get_turn(start);
    const double tail = get_turn(start - M_PI);
    if (!near || std::min(head, tail) < aligned)
    {
        return tail < head;
    }
    return tail + get_turn(finish - M_PI) < head + get_turn(finish);
}
} // namespace xju_pnc
