#pragma once

#include "xju_scheduler/fleet_view.hpp"

#include <array>
#include <cmath>
#include <vector>

namespace xju_scheduler
{
/*
    规则法。每件任务打一个分，挑分最高的做：
        分 = 缓急的权重 / 要花的时间 * exp(-余量 / slack_scale - ride_cost * (坐几趟电梯 + 等几分钟电梯))
    ---余量是做完以后离最晚时间还有多久。快来不及的、要紧的、不用多坐电梯就能做完的排在前面
    ---等电梯久的时候，不急的先放一放
    ---没有活就去充电；正在充电的，充到 leave 以前只有快来不及的才叫它出来
    ---几个数是用 tune_rule 在仿真里调出来的，见 doc/tune_rule.md
*/
struct RuleParams
{
    double slack_scale = 3200.0; // s
    double ride_cost = 0.5;
    double hold_flexible = 14.5;    // 等电梯要这么久以上，不急的任务先放一放 s
    double margin_normal = 700.0;   // 普通任务余量不到这么多，算快来不及 s
    double margin_flexible = 800.0; // 不急的任务余量不到这么多，算快来不及 s
    double idle = 0.95;             // 没有活、电量低于它就去充电
    double leave = 0.95;            // 充到这么多才出来做不着急的

    static constexpr int COUNT = 7;

    std::array<double*, COUNT> get_values()
    {
        return {&slack_scale, &ride_cost, &hold_flexible, &margin_normal, &margin_flexible, &idle, &leave};
    }
};

class RulePolicy
{
public:
    RulePolicy(const RuleParams& rule_params, const std::array<double, 3>& task_weight):
        params(rule_params),
        weight(task_weight)
    {
    }

    int select(const FleetView& view, const std::vector<Candidate>& candidates, const Estimator& estimator) const
    {
        const RobotView& self = view.robots[view.robot];
        const double wait = estimator.profile.get(view.time) * view.wait_ratio;
        int best = -1;
        int charge = -1;
        int stay = -1;
        double best_score = 0.0;
        for (int i = 0; i < static_cast<int>(candidates.size()); ++i)
        {
            const Candidate& item = candidates[i];
            if (item.kind != DO_TASK)
            {
                (item.kind == GO_CHARGE ? charge : stay) = i;
                continue;
            }
            const TaskView& task = view.tasks[item.task];
            const double slack = task.due - view.time - item.finish;
            const bool pressed = task.urgency == URGENT ||
                                 slack < (task.urgency == NORMAL ? params.margin_normal : params.margin_flexible);
            const bool crowded = task.urgency == FLEXIBLE && item.rides > 0 && wait > params.hold_flexible;
            if (!pressed && (crowded || (self.charging && self.battery < params.leave)))
            {
                continue;
            }
            if (item.other_idle && item.other_start < item.start)
            {
                continue; // 有别的空闲机器人更近，让给它
            }
            const double score = weight[task.urgency] / std::max(30.0, item.finish) *
                                 std::exp(-std::max(0.0, slack) / params.slack_scale -
                                          params.ride_cost * (item.rides + item.lift_wait / 60.0));
            if (score > best_score)
            {
                best_score = score;
                best = i;
            }
        }
        if (best >= 0)
        {
            return best;
        }
        return charge >= 0 && (stay < 0 || self.battery < params.idle) ? charge : stay;
    }

private:
    RuleParams params;
    std::array<double, 3> weight;
};

/*
    常见的派法，用来对照：急件先做，其余先来先做，派给离得最近的空闲机器人；电量低于 30% 先去充电，没有活就回去充着
*/
class SimplePolicy
{
public:
    double low = 0.3;
    double leave = 0.5;

    int select(const FleetView& view, const std::vector<Candidate>& candidates, const Estimator&) const
    {
        const RobotView& self = view.robots[view.robot];
        int best = -1;
        int charge = -1;
        int stay = -1;
        for (int i = 0; i < static_cast<int>(candidates.size()); ++i)
        {
            const Candidate& item = candidates[i];
            if (item.kind != DO_TASK)
            {
                (item.kind == GO_CHARGE ? charge : stay) = i;
                continue;
            }
            if (item.other_idle && item.other_start < item.start)
            {
                continue;
            }
            if (best < 0 || is_before(view.tasks[item.task], view.tasks[candidates[best].task]))
            {
                best = i;
            }
        }
        if (charge >= 0 && (best < 0 || self.battery < (self.charging ? leave : low)))
        {
            return charge;
        }
        return best >= 0 ? best : stay >= 0 ? stay : charge;
    }

private:
    static bool is_before(const TaskView& a, const TaskView& b)
    {
        return (a.urgency == URGENT) != (b.urgency == URGENT) ? a.urgency == URGENT : a.time < b.time;
    }
};
} // namespace xju_scheduler
