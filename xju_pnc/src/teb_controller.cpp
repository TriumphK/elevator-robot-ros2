#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace xju_pnc
{
/*
    TEB 局部规划器，改一处：这一下算不出来，就先停住，接着再算
    ---TEB 觉得过不去时，会把往前看多远缩短一半，从头再算，连着算几次才可能成。ROS 1 的 move_base 会给它时间一直试
    ---搬到 Nav2 以后，它报的是 ControllerException，controller_server 收到就马上放弃这次导航，一次都不再试
    ---换成 NoValidControl，就和 MPPI、纯跟踪一样：failure_tolerance（nav2.yaml 里是 1 s）以内停着接着算。有人从前面走过，等他过去就接着走
    参数都是 TEB 自己的，写在同一个名字下面
*/
class TebController: public nav2_core::Controller
{
public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                   std::shared_ptr<tf2_ros::Buffer> tf,
                   std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
    {
        teb_ = loader_.createUniqueInstance("teb_local_planner::TebLocalPlannerROS");
        teb_->configure(parent, name, tf, costmap_ros);
    }

    // 不调用 TEB 自己的 cleanup：没有用 costmap_converter 的时候，它会访问空指针，关机时整个 controller_server 崩溃
    void cleanup() override
    {
        teb_.reset();
    }

    void activate() override
    {
        teb_->activate();
    }

    void deactivate() override
    {
        teb_->deactivate();
    }

    void setPlan(const nav_msgs::msg::Path& path) override
    {
        teb_->setPlan(path);
    }

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                                             const geometry_msgs::msg::Twist& velocity,
                                                             nav2_core::GoalChecker* goal_checker) override
    {
        try
        {
            return teb_->computeVelocityCommands(pose, velocity, goal_checker);
        }
        catch (const nav2_core::ControllerException& e)
        {
            throw nav2_core::NoValidControl(e.what());
        }
    }

    bool cancel() override
    {
        return teb_->cancel();
    }

    void setSpeedLimit(const double& speed_limit, const bool& percentage) override
    {
        teb_->setSpeedLimit(speed_limit, percentage);
    }

    void reset() override
    {
        teb_->reset();
    }

private:
    pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
    pluginlib::UniquePtr<nav2_core::Controller> teb_; // 写在 loader_ 后面，先于它析构
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::TebController, nav2_core::Controller)
