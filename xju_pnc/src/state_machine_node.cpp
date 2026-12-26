#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav2_msgs/action/follow_path.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "xju_interfaces/srv/get_path_in_zone.hpp"
#include "xju_interfaces/srv/xju_task.hpp"

#include <ctime>
#include <filesystem>
#include <iomanip>
#include <list>
#include <optional>

#include "xju_pnc/costmap_view.hpp"
#include "xju_pnc/goal_tracker.hpp"
#include "xju_pnc/half_struct_planner.hpp"
#include "xju_pnc/path_segment.hpp"
#include "xju_pnc/route_file.hpp"

using namespace std::chrono_literals;
using FollowPath = nav2_msgs::action::FollowPath;
using GetPathInZone = xju_interfaces::srv::GetPathInZone;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using XjuTask = xju_interfaces::srv::XjuTask;
using xju_pnc::GoalStatus;

/*
    任务状态机：录制路径、执行路径、沿车道行驶、二维码停靠，都用服务 xju_task 控制
    ---执行路径时先导航到路径起点（NavigateToPose），再跟线（FollowPath）
    ---跟线时前方有障碍就停车等待，等不到就绕过去接着跟
*/
class StateMachine: public rclcpp::Node
{
    enum class State
    {
        Idle,
        Record,
        Run,
        Pause
    };

    enum class RunState
    {
        Goto,   // 导航到路径上的某一点
        Follow, // 跟线
        Wait,   // 前方有障碍，原地等待
        QrGoto, // 导航到二维码前方
        QrDock  // 慢速靠近二维码
    };

public:
    StateMachine(const std::string& name):
        Node(name),
        goto_ctrl(this, "navigate_to_pose"),
        follow_ctrl(this, "follow_path")
    {
        RCLCPP_INFO(this->get_logger(), "This is a StateMachine.");
        map_frame = this->declare_parameter("map_frame", "map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        controller_id = this->declare_parameter("controller_id", "");
        data_dir = this->declare_parameter("data_dir", "");
        default_dir = this->declare_parameter("default_dir", ament_index_cpp::get_package_share_directory("xju_slam"));
        free_cost = this->declare_parameter("free_cost", 66);
        safe_distance = this->declare_parameter("safe_distance", 1.3);
        wait_time = this->declare_parameter("wait_time", 5.0);
        qr_frame = this->declare_parameter("qr_frame", "ar_marker_8");
        qr_distance = this->declare_parameter("qr_distance", 1.0);
        ultra_distance = this->declare_parameter("ultra_distance", 0.1);
        dock_timeout = this->declare_parameter("dock_timeout", 30.0);
        if (data_dir.empty())
        {
            const char* home = std::getenv("HOME");
            data_dir = std::string(home ? home : "/tmp") + "/xju_data";
        }

        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);

        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
        record_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("record_path", rclcpp::QoS(1).transient_local());
        record_zone_pub_ = this->create_publisher<geometry_msgs::msg::PolygonStamped>("record_zone", 1);
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 1);
        current_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("current_pose", 1);
        status_pub_ =
            this->create_publisher<std_msgs::msg::String>("xju_task_status", rclcpp::QoS(10).transient_local());
        route_marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "traffic_route", rclcpp::QoS(1).transient_local());
        route_points_pub_ =
            this->create_publisher<nav_msgs::msg::Path>("traffic_route_points", rclcpp::QoS(1).transient_local());

        point_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
            "clicked_point", 10, std::bind(&StateMachine::point_cb, this, std::placeholders::_1));
        costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "global_costmap/costmap", rclcpp::QoS(1).transient_local(),
            std::bind(&StateMachine::costmap_cb, this, std::placeholders::_1));
        costmap_update_sub_ = this->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
            "global_costmap/costmap_updates", rclcpp::QoS(10).transient_local(),
            std::bind(&StateMachine::costmap_update_cb, this, std::placeholders::_1));
        traffic_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "traffic_goal", 1, std::bind(&StateMachine::traffic_goal_cb, this, std::placeholders::_1));
        ultra_left_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "ultra_left_front", rclcpp::SensorDataQoS(),
            std::bind(&StateMachine::ultra_left_cb, this, std::placeholders::_1));
        ultra_right_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
            "ultra_right_front", rclcpp::SensorDataQoS(),
            std::bind(&StateMachine::ultra_right_cb, this, std::placeholders::_1));

        task_service_ = this->create_service<XjuTask>(
            "xju_task", std::bind(&StateMachine::handle_task, this, std::placeholders::_1, std::placeholders::_2));
        // 处理 xju_task 时要等覆盖规划的结果，所以它的回复要放在单独的回调组里
        coverage_group_ = this->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        coverage_client_ = this->create_client<GetPathInZone>("xju_zone_path", rclcpp::ServicesQoS(), coverage_group_);
        timer_ = this->create_wall_timer(100ms, std::bind(&StateMachine::on_timer, this));
        publish_status("Idle");
    }

    // 停车，定时器会接着发 1 s 的零速度
    void stop()
    {
        goto_ctrl.cancel_goal();
        follow_ctrl.cancel_goal();
        vel_pub_->publish(geometry_msgs::msg::Twist());
        zero_vel_count = 10;
    }

private:
    // ==================== 状态机 ====================
    void on_timer()
    {
        if (zero_vel_count > 0)
        {
            --zero_vel_count;
            vel_pub_->publish(geometry_msgs::msg::Twist());
        }
        if (state == State::Record)
        {
            record_pose();
        }
        else if (state == State::Run)
        {
            switch (run_state)
            {
                case RunState::Goto:
                    on_goto();
                    break;
                case RunState::Follow:
                    on_follow();
                    break;
                case RunState::Wait:
                    on_wait();
                    break;
                case RunState::QrGoto:
                    on_qr_goto();
                    break;
                case RunState::QrDock:
                    on_qr_dock();
                    break;
            }
        }
    }

    void on_goto()
    {
        if (goto_ctrl.get_status() == GoalStatus::SUCCEEDED)
        {
            send_follow();
            return;
        }
        // 去不了，或者目标点被占了，就往前找一个安全的点
        const auto& pose = route.poses[cur_index];
        if (goto_ctrl.get_status() == GoalStatus::FAILED || !is_free(pose))
        {
            RCLCPP_WARN(this->get_logger(), "Target %zu is not reachable, look for another one.", cur_index);
            goto_free_point(advance(cur_index, 0.5));
        }
    }

    void on_follow()
    {
        if (follow_ctrl.get_status() == GoalStatus::SUCCEEDED)
        {
            // 这一段走完了，后面还有就接着走
            cur_index = follow_end;
            send_follow();
            return;
        }
        if (follow_ctrl.get_status() == GoalStatus::FAILED)
        {
            // 从前面一点的地方重新接上。还去 cur_index 的话，车就在那里，马上又会失败，一直循环下去
            RCLCPP_WARN(this->get_logger(), "Follow path failed, join it again further on.");
            goto_free_point(advance(cur_index, 0.5));
            return;
        }

        cur_index = nearest_index(cur_index, 20, true).first;
        current_pose_pub_->publish(route.poses[cur_index]);
        const size_t end = advance(cur_index, safe_distance);
        for (size_t i = cur_index; i < end; ++i)
        {
            if (is_danger(route.poses[i]))
            {
                RCLCPP_WARN(this->get_logger(), "Obstacle found at %.2f m ahead, wait.",
                            distance(route.poses[cur_index].pose, route.poses[i].pose));
                obs_index = i;
                stop();
                wait_start = this->now();
                set_run_state(RunState::Wait);
                return;
            }
        }
    }

    void on_wait()
    {
        bool still_danger = false;
        for (size_t i = obs_index; i < advance(obs_index, 0.5); ++i)
        {
            still_danger = still_danger || is_danger(route.poses[i]);
        }
        if (!still_danger)
        {
            RCLCPP_INFO(this->get_logger(), "Obstacle is gone, keep moving.");
            send_follow();
            return;
        }
        if ((this->now() - wait_start).seconds() > wait_time)
        {
            RCLCPP_INFO(this->get_logger(), "Waited too long, go around the obstacle.");
            goto_free_point(obs_index);
        }
    }

    void on_qr_goto()
    {
        if (goto_ctrl.get_status() == GoalStatus::FAILED)
        {
            finish("Go nearby QR code failed");
        }
        else if (goto_ctrl.get_status() == GoalStatus::SUCCEEDED)
        {
            goto_ctrl.cancel_goal();
            dock_start = this->now();
            set_run_state(RunState::QrDock);
        }
    }

    // 用左右两个超声波把车头对正、慢慢靠近
    void on_qr_dock()
    {
        const auto now = this->now();
        if ((now - dock_start).seconds() > dock_timeout)
        {
            finish("QR dock timeout");
            return;
        }
        if ((now - left_time).seconds() > 0.5 || (now - right_time).seconds() > 0.5)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "No ultrasonic data, stop.");
            vel_pub_->publish(geometry_msgs::msg::Twist());
            return;
        }

        const bool near = std::min(left_d, right_d) <= ultra_distance;
        const double diff = left_d - right_d;
        if (near && std::abs(diff) <= 0.05)
        {
            finish("Back to QR success");
            return;
        }
        geometry_msgs::msg::Twist twist;
        twist.linear.x = near ? 0.0 : 0.1; // 有一边已经到了，就只转不走
        if (std::abs(diff) > (near ? 0.05 : 0.2))
        {
            twist.angular.z = diff > 0 ? -0.1 : 0.1;
        }
        vel_pub_->publish(twist);
    }

    void send_goto()
    {
        zero_vel_count = 0;
        follow_ctrl.cancel_goal();
        NavigateToPose::Goal goal;
        goal.pose = route.poses[cur_index];
        goal.pose.header.stamp = this->now();
        goto_ctrl.send_goal(goal);
        current_pose_pub_->publish(goal.pose);
        RCLCPP_INFO(this->get_logger(), "Go to point %zu / %zu.", cur_index, route.poses.size());
        set_run_state(RunState::Goto);
    }

    void send_follow()
    {
        zero_vel_count = 0;
        goto_ctrl.cancel_goal();
        // 已经在最后一个点上了
        if (cur_index + 1 >= route.poses.size())
        {
            next_route(true);
            return;
        }
        // 路径会回到自己附近时分段走，见 path_segment.hpp
        follow_end = xju_pnc::segment_end(route.poses, cur_index, robot_pose().value_or(route.poses[cur_index].pose));
        FollowPath::Goal goal;
        goal.path.header.frame_id = map_frame;
        goal.path.header.stamp = this->now();
        goal.path.poses.assign(route.poses.begin() + cur_index, route.poses.begin() + follow_end + 1);
        goal.controller_id = controller_id;
        follow_ctrl.send_goal(goal);
        RCLCPP_INFO(this->get_logger(), "Follow path from point %zu to %zu / %zu.", cur_index, follow_end,
                    route.poses.size());
        set_run_state(RunState::Follow);
    }

    // 从 index 往后找第一个能走的点去，一个都没有就放弃这条路径
    void goto_free_point(size_t index)
    {
        while (index < route.poses.size() && !is_free(route.poses[index]))
        {
            ++index;
        }
        if (index >= route.poses.size())
        {
            RCLCPP_WARN(this->get_logger(), "No free point left on this path.");
            next_route(false);
            return;
        }
        cur_index = index;
        send_goto();
    }

    // 切换到下一条路径，都走完了任务就结束
    void next_route(bool success)
    {
        if (routes.empty())
        {
            finish(success ? "Task success" : "Task failed");
            return;
        }
        route = routes.front();
        routes.pop_front();
        cur_index = 0;
        send_goto();
    }

    void start_routes(const std::list<nav_msgs::msg::Path>& new_routes)
    {
        routes = new_routes;
        state = State::Run;
        next_route(true);
    }

    void finish(const std::string& result)
    {
        RCLCPP_INFO(this->get_logger(), "%s.", result.c_str());
        reset();
        publish_status(result);
    }

    void reset()
    {
        state = State::Idle;
        run_state = RunState::Goto;
        cur_index = 0;
        follow_end = 0;
        obs_index = 0;
        route.poses.clear();
        routes.clear();
        stop();
    }

    void set_run_state(RunState new_state)
    {
        const char* names[] = {"Goto", "Follow", "Wait", "QrGoto", "QrDock"};
        run_state = new_state;
        publish_status(std::string("Run: ") + names[static_cast<int>(new_state)]);
    }

    void publish_status(const std::string& text)
    {
        std_msgs::msg::String msg;
        msg.data = text;
        status_pub_->publish(msg);
    }

    // ==================== 位置和代价 ====================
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

    static double distance(const geometry_msgs::msg::Pose& a, const geometry_msgs::msg::Pose& b)
    {
        return std::hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    }

    static double angle(const geometry_msgs::msg::Pose& a, const geometry_msgs::msg::Pose& b)
    {
        return std::abs(std::remainder(tf2::getYaw(a.orientation) - tf2::getYaw(b.orientation), 2.0 * M_PI));
    }

    // 沿路径从 index 往前走 length 米，返回到达的序号，可能等于路径长度
    size_t advance(size_t index, double length) const
    {
        size_t i = index + 1;
        for (double sum = 0.0; i < route.poses.size(); ++i)
        {
            sum += distance(route.poses[i - 1].pose, route.poses[i].pose);
            if (sum >= length)
            {
                break;
            }
        }
        return i;
    }

    // 机器人在 index 之后 number 个点里离哪个点最近，返回序号和距离
    std::pair<size_t, double> nearest_index(size_t index, size_t number, bool following)
    {
        const auto pose = robot_pose();
        if (!pose)
        {
            return {index, 0.0};
        }
        size_t end = std::min(index + number, route.poses.size());
        if (following && distance(pose.value(), route.poses[index].pose) > 1.0)
        {
            end = route.poses.size(); // 离得太远，后面的点都看一遍
        }
        std::pair<size_t, double> nearest{index, std::numeric_limits<double>::max()};
        for (size_t i = index; i < end; ++i)
        {
            const double dist = distance(pose.value(), route.poses[i].pose);
            // 不在跟线时，朝向差得多的点不算
            if (dist < nearest.second && (following || angle(pose.value(), route.poses[i].pose) < M_PI / 6))
            {
                nearest = {i, dist};
            }
        }
        return nearest;
    }

    bool is_free(const geometry_msgs::msg::PoseStamped& pose) const
    {
        return costmap.empty() || costmap.cost(pose.pose.position.x, pose.pose.position.y) < free_cost;
    }

    bool is_danger(const geometry_msgs::msg::PoseStamped& pose) const
    {
        return !costmap.empty() &&
               costmap.cost(pose.pose.position.x, pose.pose.position.y) >= xju_pnc::CostmapView::INSCRIBED;
    }

    // ==================== 话题 ====================
    void costmap_cb(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
    {
        costmap.set_map(*msg);
    }

    void costmap_update_cb(const map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg)
    {
        costmap.update_map(*msg);
    }

    void ultra_left_cb(const sensor_msgs::msg::Range::ConstSharedPtr msg)
    {
        left_d = std::isfinite(msg->range) ? msg->range : msg->max_range;
        left_time = this->now();
    }

    void ultra_right_cb(const sensor_msgs::msg::Range::ConstSharedPtr msg)
    {
        right_d = std::isfinite(msg->range) ? msg->range : msg->max_range;
        right_time = this->now();
    }

    // 录制时 RViz 的 Publish Point 点选的点，用来圈区域或者画车道
    void point_cb(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
    {
        if (state != State::Record)
        {
            return;
        }
        record_points.push_back(*msg);
        geometry_msgs::msg::PolygonStamped polygon;
        polygon.header.frame_id = map_frame;
        polygon.header.stamp = this->now();
        for (const auto& point : record_points)
        {
            geometry_msgs::msg::Point32 p;
            p.x = static_cast<float>(point.point.x);
            p.y = static_cast<float>(point.point.y);
            polygon.polygon.points.push_back(p);
        }
        record_zone_pub_->publish(polygon);
    }

    // 加载过车道就沿车道走，否则当普通导航目标转发
    void traffic_goal_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
        if (state == State::Record)
        {
            RCLCPP_WARN(this->get_logger(), "Recording now, ignore traffic goal.");
            return;
        }
        if (!planner.is_traffic_plan())
        {
            goal_pub_->publish(*msg);
            return;
        }
        const auto pose = robot_pose();
        if (!pose)
        {
            return;
        }
        geometry_msgs::msg::PoseStamped start;
        start.pose = pose.value();
        const auto points = planner.get_path(
            start, *msg, [this](double x, double y) { return costmap.empty() || costmap.cost(x, y) < free_cost; });
        if (points.empty())
        {
            RCLCPP_ERROR(this->get_logger(), "Traffic path not found! The lanes are blocked or not connected.");
            return;
        }

        nav_msgs::msg::Path all;
        all.header.frame_id = map_frame;
        all.header.stamp = this->now();
        all.poses = points;
        all.poses.insert(all.poses.begin(), start);
        route_points_pub_->publish(all);
        // 每个点当成一条只有一个点的路径，依次走过去
        std::list<nav_msgs::msg::Path> new_routes;
        for (const auto& point : points)
        {
            nav_msgs::msg::Path path;
            path.header.frame_id = map_frame;
            path.poses.push_back(point);
            path.poses.front().header.frame_id = map_frame;
            new_routes.push_back(path);
        }
        reset();
        start_routes(new_routes);
    }

    // ==================== 服务 ====================
    void handle_task(const XjuTask::Request::SharedPtr request, XjuTask::Response::SharedPtr response)
    {
        response->success = false;
        switch (request->type)
        {
            case XjuTask::Request::EXECUTE:
                handle_execute(*request, *response);
                break;
            case XjuTask::Request::RECORD:
                handle_record(*request, *response);
                break;
            case XjuTask::Request::LOAD_TRAFFIC_ROUTE:
                handle_load_route(*request, *response);
                break;
            case XjuTask::Request::QR_NAV:
                handle_qr_nav(*response);
                break;
            default:
                response->message = "Illegal service type.";
                break;
        }
        RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
    }

    void handle_execute(const XjuTask::Request& request, XjuTask::Response& response)
    {
        if (state == State::Record)
        {
            response.message = "Recording path now, ignore execute command.";
            return;
        }
        switch (request.command)
        {
            case XjuTask::Request::PAUSE:
                if (state != State::Run || run_state == RunState::QrGoto || run_state == RunState::QrDock)
                {
                    response.message = "Not running a path, ignore pause command.";
                    return;
                }
                state = State::Pause;
                stop();
                publish_status("Pause");
                response.success = true;
                response.message = "Task pause.";
                break;
            case XjuTask::Request::STOP:
                if (state == State::Idle)
                {
                    response.message = "Not running, ignore stop command.";
                    return;
                }
                finish("Task stop");
                response.success = true;
                response.message = "Task stop.";
                break;
            case XjuTask::Request::START:
                handle_start(request, response);
                break;
            default:
                response.message = "Illegal execute command.";
                break;
        }
    }

    void handle_start(const XjuTask::Request& request, XjuTask::Response& response)
    {
        if (!goto_ctrl.is_ready() || !follow_ctrl.is_ready())
        {
            response.message = "Nav2 is not ready, ignore start command.";
            return;
        }
        if (state == State::Pause)
        {
            // 从停下的地方接着走
            const auto nearest = nearest_index(cur_index, 20, false);
            cur_index = nearest.second < 0.1 ? nearest.first : cur_index;
            state = State::Run;
            send_goto();
            response.success = true;
            response.message = "Task resume.";
            return;
        }

        const std::string file = find_file(request.dir, "path", request.path_name);
        const auto new_routes =
            file.empty() ? std::list<nav_msgs::msg::Path>() : xju_pnc::read_path_file(file, map_frame);
        if (new_routes.empty())
        {
            response.message = "Path " + request.path_name + " not exist or empty, ignore start command.";
            return;
        }
        nav_msgs::msg::Path all;
        all.header = new_routes.front().header;
        for (const auto& path : new_routes)
        {
            all.poses.insert(all.poses.end(), path.poses.begin(), path.poses.end());
        }
        record_path_pub_->publish(all); // 给 RViz 看
        reset();
        start_routes(new_routes);
        response.success = true;
        response.message = "Start new task, " + std::to_string(new_routes.size()) + " paths in " + file + ".";
    }

    void handle_record(const XjuTask::Request& request, XjuTask::Response& response)
    {
        if (request.command == XjuTask::Request::START)
        {
            if (state != State::Idle)
            {
                response.message = "Not in IDLE status, ignore record command.";
                return;
            }
            const std::string name = request.path_name.empty() ? default_name() : request.path_name;
            record_file = (request.dir.empty() ? data_dir + "/path/" : request.dir + "/") + name;
            if (std::filesystem::exists(record_file))
            {
                response.message = record_file + " already exist, ignore record command.";
                return;
            }
            record_path.poses.clear();
            record_points.clear();
            state = State::Record;
            publish_status("Record");
            response.success = true;
            response.message = "Start recording path, save to " + record_file + ".";
            return;
        }

        if (state != State::Record)
        {
            response.message = "Not in RECORD status, ignore record stop command.";
            return;
        }
        switch (request.command)
        {
            case XjuTask::Request::DISCARD:
                response.success = true;
                response.message = "Discard recorded data.";
                break;
            case XjuTask::Request::KEEP_TEACH:
                response.success = !record_path.poses.empty() && xju_pnc::write_path_file(record_file, {record_path});
                response.message = response.success ? "Save teach path to " + record_file + "." : "Write file failed.";
                break;
            case XjuTask::Request::KEEP_COVER_ZZ:
            case XjuTask::Request::KEEP_COVER_BS:
                keep_coverage_path(request.command == XjuTask::Request::KEEP_COVER_ZZ
                                       ? GetPathInZone::Request::ZIGZAG
                                       : GetPathInZone::Request::BACKSHAPED,
                                   response);
                break;
            case XjuTask::Request::KEEP_TRAFFIC_ROUTE:
            {
                const std::string file = data_dir + "/map/" + request.map + "_traffic_route.txt";
                response.success = xju_pnc::append_traffic_route(file, record_points);
                response.message = response.success ? "Save traffic route to " + file + "."
                                                    : "Need an even number of points, or write file failed.";
                break;
            }
            default:
                response.message = "Illegal record command.";
                return; // 命令不对，接着录
        }
        record_path.poses.clear();
        record_points.clear();
        state = State::Idle;
        publish_status("Idle");
    }

    // 点选过区域就用点选的点，否则用录下来的路径当边界
    void keep_coverage_path(uint8_t type, XjuTask::Response& response)
    {
        auto request = std::make_shared<GetPathInZone::Request>();
        request->type = type;
        request->zone.header.frame_id = map_frame;
        request->zone.poses = record_path.poses;
        if (!record_points.empty())
        {
            request->zone.poses.clear();
            for (const auto& point : record_points)
            {
                geometry_msgs::msg::PoseStamped pose;
                pose.pose.position = point.point;
                request->zone.poses.push_back(pose);
            }
        }
        if (!coverage_client_->service_is_ready())
        {
            response.message = "Coverage planner is not running.";
            return;
        }
        auto future = coverage_client_->async_send_request(request);
        if (future.wait_for(20s) != std::future_status::ready)
        {
            coverage_client_->remove_pending_request(future);
            response.message = "Coverage planner timeout.";
            return;
        }
        const auto result = future.get();
        if (!result->success)
        {
            response.message = "Coverage planner failed.";
            return;
        }
        nav_msgs::msg::Path all;
        all.header.frame_id = map_frame;
        for (const auto& path : result->coverage_paths)
        {
            all.poses.insert(all.poses.end(), path.poses.begin(), path.poses.end());
        }
        record_path_pub_->publish(all);
        response.success = xju_pnc::write_path_file(record_file, result->coverage_paths);
        response.message = response.success ? "Save coverage path to " + record_file + "." : "Write file failed.";
    }

    void handle_load_route(const XjuTask::Request& request, XjuTask::Response& response)
    {
        const std::string file = find_file("", "map", request.map + "_traffic_route.txt");
        const auto lines = file.empty() ? std::vector<xju_pnc::Line>() : xju_pnc::read_traffic_route(file);
        planner.set_traffic_route(lines);
        route_marker_pub_->publish(planner.make_markers(map_frame));
        response.success = !lines.empty();
        response.message = response.success ? "Load " + std::to_string(lines.size()) + " lines from " + file + "."
                                            : "Traffic route of map " + request.map + " not found.";
    }

    // 导航到二维码正前方，再用超声波靠近
    void handle_qr_nav(XjuTask::Response& response)
    {
        if (state != State::Idle)
        {
            response.message = "Not in IDLE status, ignore QR command.";
            return;
        }
        const auto robot = robot_pose();
        geometry_msgs::msg::TransformStamped ts;
        try
        {
            ts = buffer_->lookupTransform(map_frame, qr_frame, tf2::TimePointZero);
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN(this->get_logger(), "Wrong: %s", e.what());
            response.message = "Cannot find QR code.";
            return;
        }
        // 二维码坐标系的 z 轴垂直于码面，取朝向机器人的那一侧当正前方
        tf2::Quaternion qtn;
        tf2::fromMsg(ts.transform.rotation, qtn);
        const tf2::Vector3 z_axis = tf2::quatRotate(qtn, tf2::Vector3(0, 0, 1));
        const double length = std::hypot(z_axis.x(), z_axis.y());
        if (!robot || length < 0.5)
        {
            response.message = "Robot pose is unknown or QR code is not on a wall.";
            return;
        }
        double nx = z_axis.x() / length;
        double ny = z_axis.y() / length;
        const auto& marker = ts.transform.translation;
        if (nx * (robot->position.x - marker.x) + ny * (robot->position.y - marker.y) < 0)
        {
            nx = -nx;
            ny = -ny;
        }

        reset();
        NavigateToPose::Goal goal;
        goal.pose.header.frame_id = map_frame;
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = marker.x + qr_distance * nx;
        goal.pose.pose.position.y = marker.y + qr_distance * ny;
        qtn.setRPY(0, 0, std::atan2(-ny, -nx));
        goal.pose.pose.orientation = tf2::toMsg(qtn);
        current_pose_pub_->publish(goal.pose);
        zero_vel_count = 0;
        goto_ctrl.send_goal(goal);
        state = State::Run;
        set_run_state(RunState::QrGoto);
        response.success = true;
        response.message = "Start docking to QR code, see topic xju_task_status for the result.";
    }

    // ==================== 录制和文件 ====================
    void record_pose()
    {
        const auto pose = robot_pose();
        if (!pose)
        {
            return;
        }
        if (record_path.poses.empty() || distance(record_path.poses.back().pose, pose.value()) >= 0.05 ||
            angle(record_path.poses.back().pose, pose.value()) >= M_PI / 18)
        {
            geometry_msgs::msg::PoseStamped ps;
            ps.header.frame_id = map_frame;
            ps.pose = pose.value();
            record_path.poses.push_back(ps);
        }
        record_path.header.frame_id = map_frame;
        record_path.header.stamp = this->now();
        record_path_pub_->publish(record_path);
    }

    static std::string default_name()
    {
        const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
        std::stringstream ss;
        ss << "path_" << std::put_time(std::localtime(&now), "%Y%m%d_%H%M%S");
        return ss.str();
    }

    // 先找指定目录，再找自己的数据目录，最后找 xju_slam 自带的；找不到返回空
    std::string find_file(const std::string& dir, const std::string& sub_dir, const std::string& name) const
    {
        if (name.empty())
        {
            return "";
        }
        const std::vector<std::string> dirs =
            dir.empty() ? std::vector<std::string>{data_dir + "/" + sub_dir, default_dir + "/" + sub_dir}
                        : std::vector<std::string>{dir};
        for (const auto& folder : dirs)
        {
            const std::string file = folder + "/" + name;
            if (std::filesystem::is_regular_file(file))
            {
                return file;
            }
        }
        return "";
    }

    // 参数
    std::string map_frame, base_frame, controller_id, data_dir, default_dir, qr_frame;
    int free_cost;
    double safe_distance, wait_time, qr_distance, ultra_distance, dock_timeout;

    // 状态
    State state = State::Idle;
    RunState run_state = RunState::Goto;
    nav_msgs::msg::Path route;             // 正在走的路径
    std::list<nav_msgs::msg::Path> routes; // 后面还要走的路径
    size_t cur_index = 0;
    size_t follow_end = 0; // 这一次跟线跟到哪个点
    size_t obs_index = 0;
    int zero_vel_count = 0;
    rclcpp::Time wait_start{0, 0, RCL_ROS_TIME};
    rclcpp::Time dock_start{0, 0, RCL_ROS_TIME};
    double left_d = 0.0;
    double right_d = 0.0;
    rclcpp::Time left_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time right_time{0, 0, RCL_ROS_TIME};

    // 录制
    std::string record_file;
    nav_msgs::msg::Path record_path;
    std::vector<geometry_msgs::msg::PointStamped> record_points;

    xju_pnc::CostmapView costmap;
    xju_pnc::HalfStructPlanner planner;
    xju_pnc::GoalTracker<NavigateToPose> goto_ctrl;
    xju_pnc::GoalTracker<FollowPath> follow_ctrl;

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr record_path_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PolygonStamped>::SharedPtr record_zone_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr current_pose_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr route_marker_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr route_points_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr point_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr costmap_update_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr traffic_goal_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ultra_left_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr ultra_right_sub_;
    rclcpp::Service<XjuTask>::SharedPtr task_service_;
    rclcpp::CallbackGroup::SharedPtr coverage_group_;
    rclcpp::Client<GetPathInZone>::SharedPtr coverage_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<StateMachine>("state_machine_node");
    // Ctrl+C 退出之前先停车
    rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([&node]() { node->stop(); });
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
