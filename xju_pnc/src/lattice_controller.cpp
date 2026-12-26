#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace xju_pnc
{
/*
    Nav2 的纯跟踪，和状态格子规划器配套。只改一处：算转弯用的前视距离也随速度变化
    ---运动基元的弯很急（27° 只有 0.4 m 长），开得慢时要看得近，看远了会抄近路，停下来时车头差十几度
    ---开得快时要看得远，否则定位抖一点也当成要转弯，直路上也一直减速
    ---到了终点附近，要把路径沿最后的方向延长出去再算，车头才能转到位
       Nav2 里这一项（interpolate_curvature_after_goal）只能和固定的前视距离一起用，所以每次计算之前把它改成当前速度对应的值
*/
class LatticeController: public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
public:
    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                                             const geometry_msgs::msg::Twist& velocity,
                                                             nav2_core::GoalChecker* goal_checker) override
    {
        {
            std::lock_guard<std::mutex> lock(param_handler_->getMutex());
            params_->curvature_lookahead_dist = this->getLookAheadDistance(velocity);
        }
        return RegulatedPurePursuitController::computeVelocityCommands(pose, velocity, goal_checker);
    }
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::LatticeController, nav2_core::Controller)
