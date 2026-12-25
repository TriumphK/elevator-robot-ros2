#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "xju_explore/frontier_search.hpp"
#include "xju_pnc/goal_tracker.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using std_srvs::srv::Trigger;
using xju_pnc::GoalStatus;

/*
    自主探索建图：先原地转一圈，再一个接一个地去地图边界，没有边界了就回到起点
    ---服务 ~/pause、~/resume、~/cancel 可以随时暂停、继续、结束
*/
class Explore: public rclcpp::Node
{
    enum class State
    {
        Wait,   // 等地图和导航启动
        Turn,   // 原地转一圈
        Choose, // 选下一个边界点
        Goto,   // 去边界点
        Home,   // 回起点
        Done
    };

public:
    Explore(const std::string& name): Node(name), goto_ctrl(this, "navigate_to_pose")
    {
        RCLCPP_INFO(this->get_logger(), "This is a Explore.");
        map_frame = this->declare_parameter("map_frame", "carto_map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        turn_speed = this->declare_parameter("turn_speed", 0.3);
        xju_explore::FrontierParam param;
        param.frontier_reso = this->declare_parameter("frontier_reso", param.frontier_reso);
        param.min_length = this->declare_parameter("min_length", param.min_length);
        param.nearest_first = this->declare_parameter("nearest_first", param.nearest_first);
        search = std::make_unique<xju_explore::FrontierSearch>(param);

        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
        map_pub_ =
            this->create_publisher<nav_msgs::msg::OccupancyGrid>("explore_map", rclcpp::QoS(1).transient_local());
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "carto_map", rclcpp::QoS(1).transient_local(), std::bind(&Explore::map_cb, this, std::placeholders::_1));
        pause_service_ = this->create_service<Trigger>(
            "~/pause", std::bind(&Explore::handle_pause, this, std::placeholders::_1, std::placeholders::_2));
        resume_service_ = this->create_service<Trigger>(
            "~/resume", std::bind(&Explore::handle_resume, this, std::placeholders::_1, std::placeholders::_2));
        cancel_service_ = this->create_service<Trigger>(
            "~/cancel", std::bind(&Explore::handle_cancel, this, std::placeholders::_1, std::placeholders::_2));
        timer_ = this->create_wall_timer(200ms, std::bind(&Explore::on_timer, this));
    }

    void stop()
    {
        goto_ctrl.cancel_goal();
        vel_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    void on_timer()
    {
        if (paused)
        {
            return;
        }
        switch (state)
        {
            case State::Wait:
                on_wait();
                break;
            case State::Turn:
                on_turn();
                break;
            case State::Choose:
                on_choose();
                break;
            case State::Goto:
                if (is_goal_done())
                {
                    map_update = false; // 等一张到达之后的新地图
                    state = State::Choose;
                }
                break;
            case State::Home:
                if (is_goal_done())
                {
                    RCLCPP_INFO(this->get_logger(), "Explore finished, total time is %.1f s.",
                                (this->now() - start_time).seconds());
                    state = State::Done;
                }
                break;
            case State::Done:
                break;
        }
    }

    // Nav2 的全局代价地图用 explore_map，所以要先发一张出去，它才能启动
    void on_wait()
    {
        if (!map_update)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Wait for map.");
            return;
        }
        update_map();
        if (!goto_ctrl.is_ready())
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Wait for Nav2.");
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Start turning around.");
        start_time = this->now();
        state = State::Turn;
    }

    void on_turn()
    {
        // 用里程累计转过的角度，拿不到位姿就按时间估计
        const auto pose = robot_pose();
        const double elapsed = (this->now() - start_time).seconds();
        if (pose)
        {
            const double yaw = tf2::getYaw(pose->orientation);
            turned += last_yaw ? std::abs(std::remainder(yaw - last_yaw.value(), 2.0 * M_PI)) : 0.0;
            last_yaw = yaw;
        }
        if (turned >= 2.0 * M_PI || elapsed > 1.5 * 2.0 * M_PI / turn_speed)
        {
            RCLCPP_INFO(this->get_logger(), "Stop turning.");
            vel_pub_->publish(geometry_msgs::msg::Twist());
            map_update = false;
            state = State::Choose;
            return;
        }
        geometry_msgs::msg::Twist twist;
        twist.angular.z = -turn_speed;
        vel_pub_->publish(twist);
    }

    void on_choose()
    {
        if (!map_update)
        {
            return;
        }
        update_map();
        const auto frontier = search->get_frontier_point(robot_pose());
        if (frontier)
        {
            RCLCPP_INFO(this->get_logger(), "Got a frontier [%.2f, %.2f, %.2f], %zu left.", frontier->x, frontier->y,
                        frontier->yaw, search->get_open_list().size());
            send_goal(frontier.value());
            state = State::Goto;
        }
        else
        {
            RCLCPP_INFO(this->get_logger(), "No frontier left, go back to the origin.");
            send_goal(xju_explore::Frontier{0.0, 0.0, 0.0, 0.0});
            state = State::Home;
        }
    }

    void update_map()
    {
        search->set_map(*map);
        map_pub_->publish(search->get_map());
        map_update = false;
    }

    void send_goal(const xju_explore::Frontier& frontier)
    {
        current = frontier;
        NavigateToPose::Goal goal;
        goal.pose.header.frame_id = map_frame;
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = frontier.x;
        goal.pose.pose.position.y = frontier.y;
        goal.pose.pose.orientation.z = std::sin(frontier.yaw / 2);
        goal.pose.pose.orientation.w = std::cos(frontier.yaw / 2);
        goto_ctrl.send_goal(goal);
    }

    bool is_goal_done()
    {
        const GoalStatus status = goto_ctrl.get_status();
        return status == GoalStatus::SUCCEEDED || status == GoalStatus::FAILED;
    }

    std::optional<geometry_msgs::msg::Pose> robot_pose()
    {
        try
        {
            const auto ts = buffer_->lookupTransform(map_frame, base_frame, tf2::TimePointZero);
            geometry_msgs::msg::Pose pose;
            pose.position.x = ts.transform.translation.x;
            pose.position.y = ts.transform.translation.y;
            pose.orientation = ts.transform.rotation;
            return pose;
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wrong: %s", e.what());
            return std::nullopt;
        }
    }

    void map_cb(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
    {
        map = msg;
        map_update = true;
    }

    void handle_pause(const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response)
    {
        (void)request;
        response->success = !paused && state != State::Done;
        response->message = response->success ? "Explore pause." : "Explore is not running.";
        if (response->success)
        {
            paused = true;
            stop();
        }
    }

    void handle_resume(const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response)
    {
        (void)request;
        response->success = paused;
        response->message = response->success ? "Explore resume." : "Explore is not paused.";
        if (response->success)
        {
            paused = false;
            last_yaw.reset();
            if (state == State::Goto || state == State::Home)
            {
                send_goal(current); // 接着去暂停前的目标
            }
        }
    }

    void handle_cancel(const Trigger::Request::SharedPtr request, Trigger::Response::SharedPtr response)
    {
        (void)request;
        response->success = state != State::Done;
        response->message = response->success ? "Explore cancel." : "Explore is already finished.";
        paused = false;
        state = State::Done;
        stop();
    }

    std::string map_frame, base_frame;
    double turn_speed;
    State state = State::Wait;
    bool paused = false;
    bool map_update = false;
    double turned = 0.0;
    std::optional<double> last_yaw;
    rclcpp::Time start_time{0, 0, RCL_ROS_TIME};
    xju_explore::Frontier current{0.0, 0.0, 0.0, 0.0};
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
    std::unique_ptr<xju_explore::FrontierSearch> search;
    xju_pnc::GoalTracker<NavigateToPose> goto_ctrl;

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Service<Trigger>::SharedPtr pause_service_;
    rclcpp::Service<Trigger>::SharedPtr resume_service_;
    rclcpp::Service<Trigger>::SharedPtr cancel_service_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Explore>("explore_node");
    // Ctrl+C 退出之前先停车
    rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([&node]() { node->stop(); });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
