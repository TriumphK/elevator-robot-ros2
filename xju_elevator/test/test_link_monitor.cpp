#include <gtest/gtest.h>

#include "xju_elevator/link_monitor.hpp"

using namespace xju_elevator;
using Send = LinkMonitor::Send;

namespace
{
/*
    一部听话的电梯：每 0.2 s 报告一次状态，收到请求就照做
*/
class LinkTest: public ::testing::Test
{
protected:
    LinkTest(): link("xju", LinkMonitor::Params())
    {
    }

    void run(double duration)
    {
        for (int i = 0; i < static_cast<int>(duration * 10.0 + 0.5); ++i)
        {
            time += 0.1;
            const Send send = link.update(time);
            requests += send == Send::REQUEST;
            ends += send == Send::END;
            if (obedient && send == Send::REQUEST)
            {
                report.session = "xju";
                report.destination = link.get_wish().floor;
            }
            if (obedient && send == Send::END)
            {
                report.session.clear();
                report.destination.clear();
            }
            if (alive && i % 2 == 0)
            {
                report.stamp = frozen ? report.stamp : time;
                link.add_report(time, report);
            }
        }
    }

    LinkMonitor link;
    LinkMonitor::Report report;
    double time = 100.0;
    bool alive = true;
    bool frozen = false;
    bool obedient = true;
    int requests = 0;
    int ends = 0;
};
} // namespace

// 一有状态，稳定 1 s 以后算连上；2 s 没有新的算断
TEST_F(LinkTest, Connect)
{
    EXPECT_FALSE(link.is_connected(time));
    EXPECT_EQ(link.get_reason(time), "no state from the elevator");
    run(0.5);
    EXPECT_FALSE(link.is_connected(time));
    run(1.0);
    EXPECT_TRUE(link.is_connected(time));
    alive = false;
    run(1.5);
    EXPECT_TRUE(link.is_connected(time));
    run(1.0);
    EXPECT_FALSE(link.is_connected(time));
    alive = true;
    run(0.5);
    EXPECT_FALSE(link.is_connected(time));
    run(1.0);
    EXPECT_TRUE(link.is_connected(time));
}

// 一直收到消息，但是里面的时间不走了，也是断了
TEST_F(LinkTest, Frozen)
{
    run(2.0);
    frozen = true;
    run(3.0);
    EXPECT_FALSE(link.is_connected(time));
    EXPECT_EQ(link.get_reason(time), "the state of the elevator is not updated");
}

// 消防、检修时不能用
TEST_F(LinkTest, Refused)
{
    run(2.0);
    report.refusal = "fire mode";
    run(0.5);
    EXPECT_FALSE(link.is_connected(time));
    EXPECT_EQ(link.get_reason(time), "fire mode");
    report.refusal.clear();
    run(0.5);
    EXPECT_FALSE(link.is_connected(time));
    run(1.0);
    EXPECT_TRUE(link.is_connected(time));
}

// 要电梯时每秒发一次，变了马上发；不要了就发结束，直到电梯放开
TEST_F(LinkTest, Requests)
{
    run(2.0);
    EXPECT_EQ(requests, 0);
    link.set_wish({true, "F3", true});
    run(0.1);
    EXPECT_EQ(requests, 1);
    run(0.3);
    EXPECT_EQ(link.get_destination(time), "F3");
    run(4.7);
    EXPECT_NEAR(requests, 5, 1);
    requests = 0;
    link.set_wish({true, "F1", false});
    run(0.1);
    EXPECT_EQ(requests, 1);
    link.set_wish({});
    run(3.0);
    EXPECT_EQ(requests, 1);
    EXPECT_GE(ends, 1);
    EXPECT_LE(ends, 2);
    EXPECT_EQ(link.get_destination(time), "");
}

// 结束的消息丢了，接着发
TEST_F(LinkTest, KeepEnding)
{
    run(2.0);
    link.set_wish({true, "F3", false});
    run(1.0);
    obedient = false;
    link.set_wish({});
    run(5.0);
    EXPECT_NEAR(ends, 5, 1);
}

// 别的机器人正在用，它要去的楼层不能当成我的
TEST_F(LinkTest, OthersSession)
{
    obedient = false;
    report.session = "other";
    report.destination = "F2";
    link.set_wish({true, "F2", false});
    run(2.0);
    EXPECT_TRUE(link.is_connected(time));
    EXPECT_EQ(link.get_destination(time), "");
}
