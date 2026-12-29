#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "xju_scheduler/task_scheduler.hpp"

/*
    按规则派活的调度。怎么收任务、怎么盯着机器人做，在 task_scheduler.hpp；规则在 rule_policy.hpp
*/
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<xju_scheduler::TaskScheduler>(
        "task_scheduler_node", [](rclcpp::Node&, int) { return xju_scheduler::make_rule_policy(); }));
    rclcpp::shutdown();
    return 0;
}
