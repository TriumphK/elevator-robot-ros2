#include <cmath>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace xju_pnc
{
/*
    车头、车尾都能走：哪一头离路的方向近，就原地转到那一头对着路，再交给里面的控制器（比如 MPPI）走过去
    ---Nav2 的 RotationShimController 做的是同一件事，只是总转车头。参数和它一样，这里只改“要转多少”
    ---不能打开它的 use_path_orientations 来转车尾：Nav2 1.3.14 直接拿地图坐标系里路径的朝向和里程计坐标系里车的朝向比，
       两个坐标系差多少，就会转偏多少
*/
class EitherEndController: public nav2_rotation_shim_controller::RotationShimController
{
public:
    // 换了目标，哪一头朝前要重新挑。不然刚往里转就要退出去时，还照着往里的那条路转，会在门口掉一个头，再倒着出去
    void setPlan(const nav_msgs::msg::Path& path) override
    {
        if (!path.poses.empty() && !current_path_.poses.empty() &&
            path.poses.back().pose != current_path_.poses.back().pose)
        {
            in_rotation_ = false;
        }
        RotationShimController::setPlan(path);
    }

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                                             const geometry_msgs::msg::Twist& velocity,
                                                             nav2_core::GoalChecker* goal_checker) override
    {
        if (path_updated_)
        {
            std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> costmap_lock(*costmap_ros_->getCostmap()->getMutex());
            std::lock_guard<std::mutex> lock(mutex_);
            try
            {
                // 路上离起点 forward_sampling_distance 的那一点，在车的哪个方向
                const auto point = transformPoseToBaseFrame(getSampledPathPt()).position;
                const double head = std::atan2(point.y, point.x);
                if (!in_rotation_)
                {
                    tail_first_ = std::fabs(head) > M_PI / 2.0; // 转起来以后不换
                }
                const double angle = tail_first_ ? std::atan2(-point.y, -point.x) : head;
                if (std::fabs(angle) > (in_rotation_ ? angular_disengage_threshold_ : angular_dist_threshold_))
                {
                    in_rotation_ = true;
                    const auto turn = computeRotateToHeadingCommand(angle, pose, velocity);
                    last_angular_vel_ = turn.twist.angular.z;
                    return turn;
                }
            }
            catch (const std::runtime_error& e)
            {
                // 路太短，或者转起来会碰到东西，都交给里面的控制器
                RCLCPP_DEBUG(logger_, "Do not turn to the path, %s", e.what());
            }
            path_updated_ = false;
        }
        in_rotation_ = false;
        const auto command = primary_controller_->computeVelocityCommands(pose, velocity, goal_checker);
        last_angular_vel_ = command.twist.angular.z;
        return command;
    }

private:
    bool tail_first_ = false; // 倒着走
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::EitherEndController, nav2_core::Controller)
