#include <cmath>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_rotation_shim_controller/nav2_rotation_shim_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "xju_pnc/either_end.hpp"

namespace xju_pnc
{
/*
    车头、车尾都能走：挑一头，原地转到它对着路，再交给里面的控制器（比如 MPPI）走过去。挑哪一头见 is_tail_first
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
                const auto point = transformPoseToBaseFrame(getSampledPathPt());
                double angle = std::atan2(point.position.y, point.position.x);
                if (std::hypot(point.position.x, point.position.y) < 0.1)
                {
                    angle = tf2::getYaw(point.orientation); // 终点就在脚下，这时候路朝哪边没有意义，直接转到终点的朝向
                }
                else
                {
                    if (!in_rotation_) // 转起来以后不换
                    {
                        tail_first_ = is_tail_first(angle, get_final_turn(), is_near(), angular_dist_threshold_);
                    }
                    angle = tail_first_ ? std::atan2(-point.position.y, -point.position.x) : angle;
                }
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
    // 终点就在旁边，比如在轿厢里挪一下
    bool is_near() const
    {
        const auto& start = current_path_.poses.front().pose.position;
        const auto& goal = current_path_.poses.back().pose.position;
        return std::hypot(goal.x - start.x, goal.y - start.y) < 1.0;
    }

    // 车头朝前走到终点以后还要转多少：终点的朝向，减去路的最后 forward_sampling_distance 朝哪个方向
    double get_final_turn() const
    {
        const auto& goal = current_path_.poses.back().pose;
        double dx = 0.0;
        double dy = 0.0;
        for (auto it = current_path_.poses.rbegin(); it != current_path_.poses.rend(); ++it)
        {
            dx = goal.position.x - it->pose.position.x;
            dy = goal.position.y - it->pose.position.y;
            if (std::hypot(dx, dy) >= forward_sampling_distance_)
            {
                break;
            }
        }
        return tf2::getYaw(goal.orientation) - std::atan2(dy, dx);
    }

    bool tail_first_ = false; // 倒着走
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::EitherEndController, nav2_core::Controller)
