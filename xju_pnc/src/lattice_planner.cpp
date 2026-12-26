#include "nav2_smac_planner/smac_planner_lattice.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "xju_pnc/densify_path.hpp"

namespace xju_pnc
{
/*
    Nav2 的状态格子规划器，加一步：把路径里缺的点补上
    ---规划器最后直接连到终点的那一段，如果经过已经走过的格子，那里的运动基元就只剩一个终点，路径上相邻两点隔 0.43 m
    ---控制器只在前面 0.3 m 的路径里找最近点。Nav2 1.3.14 的纯跟踪遇到更大的间距会越界访问，controller_server 直接崩溃
    ---检查路径有没有被挡住时只看路径上的点，间距大了也会漏掉障碍物
*/
class LatticePlanner: public nav2_smac_planner::SmacPlannerLattice
{
public:
    nav_msgs::msg::Path createPlan(const geometry_msgs::msg::PoseStamped& start,
                                   const geometry_msgs::msg::PoseStamped& goal,
                                   std::function<bool()> cancel_checker) override
    {
        auto path = SmacPlannerLattice::createPlan(start, goal, cancel_checker);
        densify_path(path, 0.1);
        return path;
    }
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::LatticePlanner, nav2_core::GlobalPlanner)
