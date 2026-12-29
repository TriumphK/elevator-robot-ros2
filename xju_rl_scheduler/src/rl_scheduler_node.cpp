#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "xju_rl_scheduler/rl_policy.hpp"
#include "xju_scheduler/task_scheduler.hpp"

using namespace xju_scheduler;
using xju_rl_scheduler::RlPolicy;

/*
    用强化学习派活的调度。收任务、列出能选的安排、盯着机器人做，都和 task_scheduler_node 一样，
    在 xju_scheduler 的 task_scheduler.hpp；不一样的只有选哪一种：由训练好的网络打分，选最高的
    ---机器人太多、网络文件读不了，就改用规则法
*/
static NamedPolicy make_rl_policy(rclcpp::Node& node, int robots)
{
    std::string file = node.declare_parameter("policy_file", std::string("rl_v1.txt"));
    if (robots > RlPolicy::TRAINED_ROBOTS)
    {
        RCLCPP_ERROR(node.get_logger(), "The network is trained for up to %d robots, use the rules instead.",
                     RlPolicy::TRAINED_ROBOTS);
        return make_rule_policy();
    }
    if (!file.empty() && file[0] != '/')
    {
        file = ament_index_cpp::get_package_share_directory("xju_rl_scheduler") + "/config/" + file;
    }
    auto net = std::make_shared<RlPolicy>();
    if (!net->load(file))
    {
        RCLCPP_ERROR(node.get_logger(), "Can not load %s, use the rules instead.", file.c_str());
        return make_rule_policy();
    }
    return {"rl", [net](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
            { return net->select(view, items, estimator); }};
}

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TaskScheduler>("rl_scheduler_node", make_rl_policy));
    rclcpp::shutdown();
    return 0;
}
