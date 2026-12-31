#include <gtest/gtest.h>

#include "xju_pnc/either_end.hpp"

using xju_pnc::is_tail_first;

/*
    用进出轿厢、在轿厢里挪动时真的会遇到的几种走法检查 is_tail_first。都写成度
*/
static bool use_tail(double start, double finish, bool near)
{
    return is_tail_first(start / 180.0 * M_PI, finish / 180.0 * M_PI, near, 0.35);
}

// 背对着门倒着进，朝着门往前出：哪一头近用哪一头
TEST(EitherEnd, GoesThroughTheDoorWithTheNearerEnd)
{
    EXPECT_TRUE(use_tail(180.0, 180.0, false));
    EXPECT_TRUE(use_tail(-135.0, 20.0, false)); // 停到侧壁的面板前面去。先掉头的话，门要多等两秒
    EXPECT_FALSE(use_tail(0.0, 0.0, false));
    EXPECT_FALSE(use_tail(-60.0, 60.0, false));
}

// 朝着门停在门的正前方，要去侧壁的面板前面按按钮：路在右后方，车尾离得近，但是倒着过去还要原地掉头
TEST(EitherEnd, TurnsOnceToThePanel)
{
    EXPECT_FALSE(use_tail(-108.0, 0.0, true));
    EXPECT_FALSE(use_tail(-150.0, 10.0, true));
    EXPECT_TRUE(use_tail(-108.0, 0.0, false));
}

// 朝着门往旁边挪，停下时还是朝着门：路上要转的，两头开始和结束一样多，哪一头近用哪一头
TEST(EitherEnd, MovesAsideWithTheNearerEnd)
{
    EXPECT_FALSE(use_tail(70.0, -70.0, true));
    EXPECT_TRUE(use_tail(110.0, -110.0, true));
}

// 有一头已经对着路了，就不为了到了以后少转一点先掉头，也不会走到一半又换一头
TEST(EitherEnd, KeepsTheEndOnThePath)
{
    EXPECT_FALSE(use_tail(10.0, 180.0, true));
    EXPECT_TRUE(use_tail(172.0, 0.0, true));
}
