#include <atomic>
#include <cmath>
#include <memory>
#include <string>

#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "pluginlib/class_loader.hpp"

namespace xju_pnc
{
/*
    TEB 局部规划器，改三处，参数都是 TEB 自己的，写在同一个名字下面
    1. 这一下算不出来，就先停住，接着再算
    ---TEB 觉得过不去时，会把往前看多远缩短一半，从头再算，连着算几次才可能成。ROS 1 的 move_base 会给它时间一直试
    ---搬到 Nav2 以后，它报的是 ControllerException，controller_server 收到就马上放弃这次导航，一次都不再试
    ---换成 NoValidControl，就和 MPPI、纯跟踪一样：failure_tolerance（nav2.yaml 里是 1 s）以内停着接着算。有人从前面走过，等他过去就接着走
    2. 地图和里程计之间的变换，一直用最新的
    ---TEB 按位姿、路径上写的时间去查，差几毫秒没到也不等，直接报错。Cartographer 的变换常常晚到一点，边建图边走时就会一顿一顿
    ---时间写成 0，查的就是最新的
    3. 限速自己来，超过了就把线速度、角速度按比例一起减，走的路线不变
    ---TEB 把原来的最高速度记成了默认的 0.4 m/s，不是参数里写的。收到一次“不限速”，以后就只走 0.4 m/s
*/
class TebController: public nav2_core::Controller
{
public:
    void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr& parent, std::string name,
                   std::shared_ptr<tf2_ros::Buffer> tf,
                   std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override
    {
        // 用 createUnmanagedInstance，动态库以后不再卸载。要是先卸载了 TEB，节点里还记着它的发布者，关机时会崩溃
        teb_.reset(loader_.createUnmanagedInstance("teb_local_planner::TebLocalPlannerROS"));
        teb_->configure(parent, name, tf, costmap_ros);
        node_ = parent;
        name_ = name;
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
        auto latest_path = path;
        latest_path.header.stamp = builtin_interfaces::msg::Time();
        teb_->setPlan(latest_path);
    }

    geometry_msgs::msg::TwistStamped computeVelocityCommands(const geometry_msgs::msg::PoseStamped& pose,
                                                             const geometry_msgs::msg::Twist& velocity,
                                                             nav2_core::GoalChecker* goal_checker) override
    {
        auto latest_pose = pose;
        latest_pose.header.stamp = builtin_interfaces::msg::Time();
        try
        {
            auto cmd = teb_->computeVelocityCommands(latest_pose, velocity, goal_checker);
            const double speed = std::fabs(cmd.twist.linear.x);
            if (speed_limit_ > 0.0 && speed > speed_limit_)
            {
                cmd.twist.linear.x *= speed_limit_ / speed;
                cmd.twist.angular.z *= speed_limit_ / speed;
            }
            return cmd;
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

    // 0 表示不限速
    void setSpeedLimit(const double& speed_limit, const bool& percentage) override
    {
        const double max_speed = node_.lock()->get_parameter(name_ + ".max_vel_x").as_double();
        speed_limit_ = percentage ? max_speed * speed_limit / 100.0 : speed_limit;
    }

    void reset() override
    {
        teb_->reset();
    }

private:
    pluginlib::ClassLoader<nav2_core::Controller> loader_{"nav2_core", "nav2_core::Controller"};
    std::unique_ptr<nav2_core::Controller> teb_; // 写在 loader_ 后面，先于它析构
    rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
    std::string name_;
    std::atomic<double> speed_limit_{0.0};
};
} // namespace xju_pnc

PLUGINLIB_EXPORT_CLASS(xju_pnc::TebController, nav2_core::Controller)
