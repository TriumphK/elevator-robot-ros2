#pragma once

#include <algorithm>
#include <string>

namespace xju_elevator
{
/*
    和电梯通信的规则，不涉及具体的消息
    ---发：想去的楼层、要不要按住门，一有变化马上发，之后隔一会儿重发一次，电梯重启过也能接上
       不用电梯了就发“结束”，一直发到电梯把它放开为止
    ---收：太久没有新的状态，或者状态里的时间不再往前走，都算断了；恢复以后稳定一会儿才重新相信它
*/
class LinkMonitor
{
public:
    struct Params
    {
        double timeout = 2.0;       // 多久没有新的状态算断了 s
        double recover_time = 1.0;  // 恢复以后稳定多久才重新用 s
        double resend_period = 1.0; // 隔多久重发一次请求 s
    };

    // 机器人想要电梯怎样
    struct Wish
    {
        bool active = false;
        std::string floor;
        bool hold_door = false;

        bool operator==(const Wish& other) const
        {
            return active == other.active && floor == other.floor && hold_door == other.hold_door;
        }
    };

    // 电梯报告的状态
    struct Report
    {
        double stamp = 0.0;      // 电梯那边的时间，0 是没有填
        std::string destination; // 电梯接受的目的楼层
        std::string session;     // 现在归谁用
        std::string refusal;     // 不能用的原因，比如消防模式，空的是可以用
    };

    enum class Send
    {
        NONE,
        REQUEST,
        END
    };

    LinkMonitor() = default;

    LinkMonitor(const std::string& session, const Params& params): session(session), params(params)
    {
    }

    void set_wish(const Wish& value)
    {
        if (!(value == wish))
        {
            wish = value;
            send_time = -1e9; // 马上发
        }
    }

    const Wish& get_wish() const
    {
        return wish;
    }

    void add_report(double time, const Report& value)
    {
        const bool is_new = !has_report || value.stamp <= 0.0 || value.stamp != report.stamp;
        if (is_new)
        {
            if (!has_report || time - report_time > params.timeout)
            {
                good_since = time; // 刚连上，或者断了以后刚恢复
            }
            report_time = time;
        }
        if (!value.refusal.empty())
        {
            good_since = time;
        }
        report = value;
        has_report = true;
    }

    bool is_connected(double time) const
    {
        return has_report && report.refusal.empty() && time - report_time <= params.timeout &&
               time - good_since >= params.recover_time;
    }

    // 断了的原因
    std::string get_reason(double time) const
    {
        if (!has_report)
        {
            return "no state from the elevator";
        }
        if (time - report_time > params.timeout)
        {
            return "the state of the elevator is not updated";
        }
        return report.refusal;
    }

    // 电梯接受了去哪一层，没有就是空的
    std::string get_destination(double time) const
    {
        return is_connected(time) && report.session == session ? report.destination : "";
    }

    // 每个周期调用一次，告诉现在该发什么
    Send update(double time)
    {
        if (time - send_time < params.resend_period)
        {
            return Send::NONE;
        }
        if (wish.active)
        {
            send_time = time;
            return Send::REQUEST;
        }
        if (has_report && report.session == session)
        {
            send_time = time;
            return Send::END;
        }
        return Send::NONE;
    }

private:
    std::string session;
    Params params;
    Wish wish;
    Report report;
    bool has_report = false;
    double report_time = -1e9; // 上次收到新的状态
    double good_since = 0.0;
    double send_time = -1e9;
};
} // namespace xju_elevator
