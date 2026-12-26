#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "xju_elevator/doorway_monitor.hpp"
#include "xju_elevator/floor_table.hpp"
#include "xju_elevator/ride_coordinator.hpp"
#include "xju_interfaces/action/go_to_floor.hpp"
#include "xju_interfaces/msg/elevator_prompt.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/ride_state.hpp"
#include "xju_interfaces/msg/sensor_health.hpp"
#include "xju_pnc/goal_tracker.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using ElevatorPrompt = xju_interfaces::msg::ElevatorPrompt;
using FloorState = xju_interfaces::msg::FloorState;
using GoToFloor = xju_interfaces::action::GoToFloor;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoToFloor>;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using RideState = xju_interfaces::msg::RideState;
using SensorHealth = xju_interfaces::msg::SensorHealth;

/*
    跨楼层任务：动作 go_to_floor，去某一层的某个位置
    ---不在同一层就先乘电梯：去候梯点、请人叫电梯、让人先出、进去、请人按楼层、到站出来，再去目标位置
    ---用激光看门开没开、有没有人、路通不通，走路交给 Nav2
    ---提示发到 elevator/prompt，text 接语音播报
*/
class ElevatorCoordinator: public rclcpp::Node
{
    enum class Stage
    {
        IDLE,
        RIDE,   // 乘电梯
        GO_GOAL // 去目标位置
    };

public:
    ElevatorCoordinator(const std::string& name): Node(name), navigator(this, "navigate_to_pose")
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorCoordinator.");
        size = load_elevator_size(*this);
        floors = load_floors(*this);
        global_frame = this->declare_parameter("global_frame", "map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        inside_margin = this->declare_parameter("inside_margin", 0.25);
        move_timeout = this->declare_parameter("move_timeout", 90.0);
        goal_timeout = this->declare_parameter("goal_timeout", 300.0);
        goal_retries = this->declare_parameter("goal_retries", 3);
        park = get_pose_parameter(*this, "park_pose", {-0.15, 0.0, 0.0});

        RideCoordinator::Params params;
        params.yield_time = this->declare_parameter("yield_time", params.yield_time);
        params.person_delay = this->declare_parameter("person_delay", params.person_delay);
        params.ask_open_time = this->declare_parameter("ask_open_time", params.ask_open_time);
        params.prompt_period = this->declare_parameter("prompt_period", params.prompt_period);
        params.call_timeout = this->declare_parameter("call_timeout", params.call_timeout);
        params.ride_timeout = this->declare_parameter("ride_timeout", params.ride_timeout);
        params.help_timeout = this->declare_parameter("help_timeout", params.help_timeout);
        params.max_retries = this->declare_parameter("max_retries", params.max_retries);
        help_timeout = params.help_timeout;
        coordinator = RideCoordinator(params);
        doorway = DoorwayMonitor(size, DoorwayMonitor::Params(), park);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        const auto latched = rclcpp::QoS(1).transient_local();
        prompt_pub_ = this->create_publisher<ElevatorPrompt>("elevator/prompt", 10);
        stage_pub_ = this->create_publisher<std_msgs::msg::String>("elevator/stage", latched);
        door_pub_ = this->create_publisher<std_msgs::msg::String>("elevator/door", latched);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("elevator/markers", latched);
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), std::bind(&ElevatorCoordinator::scan_cb, this, std::placeholders::_1));
        floor_sub_ = this->create_subscription<FloorState>(
            "elevator/floor_state", latched, [this](const FloorState::ConstSharedPtr msg) { floor = *msg; });
        ride_sub_ = this->create_subscription<RideState>("elevator/ride_state", latched,
                                                         [this](const RideState::ConstSharedPtr msg) { ride = *msg; });
        health_sub_ = this->create_subscription<SensorHealth>(
            "sensor_health", latched, [this](const SensorHealth::ConstSharedPtr msg) { health = *msg; });
        server_ = rclcpp_action::create_server<GoToFloor>(
            this, "go_to_floor",
            std::bind(&ElevatorCoordinator::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
            std::bind(&ElevatorCoordinator::handle_accepted, this, std::placeholders::_1));
        timer_ = rclcpp::create_timer(this, this->get_clock(), 100ms, std::bind(&ElevatorCoordinator::on_timer, this));
        marker_timer_ = rclcpp::create_timer(this, this->get_clock(), 500ms,
                                             std::bind(&ElevatorCoordinator::publish_markers, this));
    }

private:
    // ---------- 动作服务 ----------
    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID&, std::shared_ptr<const GoToFloor::Goal> goal)
    {
        std::string reason;
        if (find_floor(floors, goal->floor) < 0)
        {
            reason = "unknown floor " + goal->floor;
        }
        else if (stage != Stage::IDLE)
        {
            reason = "busy";
        }
        else if (floor.name.empty())
        {
            reason = "floor_manager is not ready";
        }
        if (!reason.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Reject the goal, %s.", reason.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void handle_accepted(const std::shared_ptr<GoalHandle> handle)
    {
        goal_handle = handle;
        const auto goal = handle->get_goal();
        target = find_floor(floors, goal->floor);
        goal_tries = 0;
        RCLCPP_INFO(this->get_logger(), "Go to floor %s from %s.", goal->floor.c_str(), floor.name.c_str());
        if (target == floor.index && !floor.in_cabin)
        {
            go_goal();
            return;
        }
        // 在轿厢里的话，哪怕就是这一层，也要先出来
        doorway.reset();
        coordinator.start(target, floor.in_cabin);
        stage = Stage::RIDE;
    }

    void finish(bool success, const std::string& message)
    {
        navigator.cancel_goal();
        stage = Stage::IDLE;
        auto result = std::make_shared<GoToFloor::Result>();
        result->success = success;
        result->message = message;
        if (goal_handle->is_canceling())
        {
            goal_handle->canceled(result);
        }
        else if (success)
        {
            goal_handle->succeed(result);
        }
        else
        {
            goal_handle->abort(result);
        }
        goal_handle.reset();
        RCLCPP_INFO(this->get_logger(), "Finished, %s", message.c_str());
    }

    // ---------- 看门、看人 ----------
    bool get_pose(const std::string& frame, Pose2D& pose)
    {
        try
        {
            const auto t = tf_buffer_->lookupTransform(global_frame, frame, tf2::TimePointZero).transform;
            pose = {t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
            return true;
        }
        catch (const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "%s", e.what());
            return false;
        }
    }

    void scan_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        Pose2D laser;
        Pose2D base;
        if (floor.name.empty() || !get_pose(msg->header.frame_id, laser) || !get_pose(base_frame, base))
        {
            return;
        }
        // 换地图期间位姿和地图对不上，不看
        if (floor.status == FloorState::SWITCHING || floor.index != seen_floor)
        {
            seen_floor = floor.index;
            return;
        }
        const Pose2D& elevator = floors[floor.index].elevator;
        robot = relative_to(elevator, base);
        if (std::fabs(robot.x) > 4.0 || std::fabs(robot.y) > 3.0)
        {
            doorway.reset(); // 离得远或者角度太偏，看不准门
            return;
        }
        doorway.update(*msg, relative_to(elevator, laser), robot, this->now().seconds());
        scan_time = this->now().seconds();
    }

    // ---------- 主循环 ----------
    void on_timer()
    {
        const double time = this->now().seconds();
        const double dt = std::clamp(time - last_time, 0.0, 0.5);
        last_time = time;
        publish_door(time);
        if (stage == Stage::IDLE)
        {
            publish_stage("IDLE");
            return;
        }
        if (goal_handle->is_canceling())
        {
            coordinator.cancel();
            finish(false, "canceled");
            return;
        }
        stage == Stage::RIDE ? update_ride(time, dt) : update_goal(time, dt);
        if (stage != Stage::IDLE)
        {
            publish_stage(stage == Stage::RIDE ? RideCoordinator::get_state_name(coordinator.get_state()) : "GO_GOAL");
        }
    }

    void update_ride(double time, double dt)
    {
        // 靠近门时才看得清门，看不到就当作没有开
        const bool seeing = time - scan_time < 1.0;
        RideCoordinator::Input in;
        in.dt = dt;
        in.floor = floor.index;
        in.floor_known = floor.status == FloorState::OK;
        in.floor_busy = floor.status == FloorState::SWITCHING;
        in.floor_ask = floor.status == FloorState::ASK_PERSON;
        in.can_feel = ride.state != RideState::UNKNOWN;
        in.riding = ride.state == RideState::RIDING;
        in.in_cabin = floor.in_cabin;
        in.out_of_door = robot.x > size.get_door_x() + size.door_outer + size.robot_radius;
        in.facing_door = std::fabs(robot.yaw) < 0.6;
        in.can_move = health.can_move;
        in.door = seeing ? doorway.get_door() : DoorState::UNKNOWN;
        in.people_present = !seeing || doorway.is_people_present();
        in.people_moving = !seeing || doorway.is_people_moving();
        in.enter_clear = seeing && doorway.is_enter_clear();
        in.exit_clear = seeing && doorway.is_exit_clear();
        in.move_result = get_move_result(time);
        const auto out = coordinator.update(in);

        switch (out.move)
        {
            case RideCoordinator::Move::TO_WAITING:
                send_goal(floors[floor.index].waiting, move_timeout);
                break;
            case RideCoordinator::Move::TO_CABIN:
                send_goal(compose(floors[floor.index].elevator, park), move_timeout);
                break;
            case RideCoordinator::Move::TO_EXIT:
                send_goal(floors[floor.index].exit, move_timeout);
                break;
            case RideCoordinator::Move::CANCEL:
                stop_moving();
                break;
            default:
                break;
        }
        if (out.prompt != RideCoordinator::Prompt::NONE)
        {
            say(out.prompt);
        }
        if (coordinator.get_state() == RideCoordinator::State::DONE)
        {
            go_goal();
        }
        else if (coordinator.get_state() == RideCoordinator::State::FAILED)
        {
            say(RideCoordinator::Prompt::HELP);
            finish(false, coordinator.get_reason());
        }
        else if (floor.status == FloorState::ERROR)
        {
            say(RideCoordinator::Prompt::HELP);
            coordinator.cancel();
            finish(false, "cannot change the map, " + floor.detail);
        }
    }

    // ---------- 去目标位置 ----------
    void go_goal()
    {
        const auto goal = goal_handle->get_goal();
        if (!goal->use_pose)
        {
            finish(true, "arrived at floor " + goal->floor);
            return;
        }
        stage = Stage::GO_GOAL;
        paused = false;
        send_goal({goal->pose.x, goal->pose.y, goal->pose.yaw}, goal_timeout);
    }

    void update_goal(double time, double dt)
    {
        if (!health.can_move)
        {
            // 传感器坏到不能走了，停下求助，恢复以后重新出发
            pause_time = paused ? pause_time + dt : 0.0;
            help_time = paused ? help_time + dt : 0.0;
            if (!paused || help_time > 8.0)
            {
                stop_moving();
                say(RideCoordinator::Prompt::HELP);
                help_time = 0.0;
            }
            paused = true;
            if (pause_time > help_timeout)
            {
                finish(false, "sensors do not recover");
            }
            return;
        }
        if (paused)
        {
            go_goal();
            return;
        }
        const auto result = get_move_result(time);
        if (result == RideCoordinator::MoveResult::SUCCEEDED)
        {
            finish(true, "arrived");
        }
        else if (result == RideCoordinator::MoveResult::FAILED)
        {
            if (++goal_tries > goal_retries)
            {
                finish(false, "cannot reach the goal");
            }
            else
            {
                go_goal();
            }
        }
    }

    // ---------- 导航 ----------
    void send_goal(const Pose2D& pose, double timeout)
    {
        NavigateToPose::Goal goal;
        goal.pose.header.frame_id = global_frame;
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = pose.x;
        goal.pose.pose.position.y = pose.y;
        goal.pose.pose.orientation.z = std::sin(pose.yaw / 2.0);
        goal.pose.pose.orientation.w = std::cos(pose.yaw / 2.0);
        navigator.send_goal(goal);
        navigating = true;
        move_goal = pose;
        move_deadline = this->now().seconds() + timeout;
        RCLCPP_INFO(this->get_logger(), "Navigate to %.2f %.2f %.2f.", pose.x, pose.y, pose.yaw);
    }

    void stop_moving()
    {
        navigator.cancel_goal();
        navigating = false;
    }

    // 每个目标的结果只报一次
    RideCoordinator::MoveResult get_move_result(double time)
    {
        if (!navigating)
        {
            return RideCoordinator::MoveResult::NONE;
        }
        const auto status = navigator.get_status();
        if (status == xju_pnc::GoalStatus::ACTIVE && time < move_deadline)
        {
            return RideCoordinator::MoveResult::NONE;
        }
        if (status == xju_pnc::GoalStatus::ACTIVE)
        {
            RCLCPP_WARN(this->get_logger(), "Navigation is timeout.");
            navigator.cancel_goal();
        }
        navigating = false;
        if (status != xju_pnc::GoalStatus::SUCCEEDED)
        {
            return RideCoordinator::MoveResult::FAILED;
        }
        // Nav2 换目标时，偶尔会把上一个目标的“到了”当成这一个的，所以看一下是不是真的到了
        Pose2D base;
        if (get_pose(base_frame, base) && std::hypot(base.x - move_goal.x, base.y - move_goal.y) > 0.6)
        {
            RCLCPP_WARN(this->get_logger(), "Navigation says it arrived, but it is %.2f m away.",
                        std::hypot(base.x - move_goal.x, base.y - move_goal.y));
            return RideCoordinator::MoveResult::FAILED;
        }
        return RideCoordinator::MoveResult::SUCCEEDED;
    }

    // ---------- 提示 ----------
    void say(RideCoordinator::Prompt prompt)
    {
        using Prompt = RideCoordinator::Prompt;
        ElevatorPrompt msg;
        msg.header.stamp = this->now();
        msg.floor = floors[target].name;
        switch (prompt)
        {
            case Prompt::CALL:
                msg.type = ElevatorPrompt::CALL;
                msg.text = "您好，我要去 " + msg.floor + "，请帮我按一下电梯，谢谢。";
                break;
            case Prompt::GO_FIRST:
                msg.type = ElevatorPrompt::GO_FIRST;
                msg.text = "您先请。";
                break;
            case Prompt::ENTERING:
                msg.type = ElevatorPrompt::HOLD_DOOR;
                msg.text = "我要进电梯了，请帮我挡一下门。";
                break;
            case Prompt::CABIN_FULL:
                msg.type = ElevatorPrompt::CABIN_FULL;
                msg.text = "电梯里位置不够，麻烦给我留个位置，或者我等下一趟。";
                break;
            case Prompt::SELECT_FLOOR:
                msg.type = ElevatorPrompt::SELECT_FLOOR;
                msg.text = "请帮我按一下 " + msg.floor + "，谢谢。";
                break;
            case Prompt::NOT_MY_FLOOR:
                msg.type = ElevatorPrompt::SELECT_FLOOR;
                msg.text = "我还没到，我要去 " + msg.floor + "。";
                break;
            case Prompt::OPEN_DOOR:
                msg.type = ElevatorPrompt::OPEN_DOOR;
                msg.text = "请帮我按一下开门键，谢谢。";
                break;
            case Prompt::TELL_FLOOR:
                msg.type = ElevatorPrompt::TELL_FLOOR;
                msg.text = "我不确定现在是几楼，请告诉我一下，再帮我按住开门键，谢谢。";
                break;
            case Prompt::EXITING:
                msg.type = ElevatorPrompt::HOLD_DOOR;
                msg.text = "我要出电梯了，请帮我挡一下门。";
                break;
            case Prompt::MAKE_WAY:
                msg.type = ElevatorPrompt::MAKE_WAY;
                msg.text = "不好意思，我要出电梯，麻烦让一下。";
                break;
            case Prompt::HELP:
                msg.type = ElevatorPrompt::HELP;
                msg.text = get_help_text();
                break;
            case Prompt::THANKS:
                msg.type = ElevatorPrompt::THANKS;
                msg.text = "我出来了，谢谢您的帮助。";
                break;
            default:
                return;
        }
        prompt_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Say: %s", msg.text.c_str());
    }

    std::string get_help_text() const
    {
        std::string sensors;
        for (size_t i = 0; i < health.names.size(); ++i)
        {
            if (health.states[i] != SensorHealth::OK)
            {
                sensors += (sensors.empty() ? "" : "、") + health.names[i];
            }
        }
        std::string text = "我走不了了，请联系工作人员。";
        if (!sensors.empty())
        {
            text += "出问题的传感器：" + sensors + "。";
        }
        const double door_x = size.get_door_x();
        if (!floor.in_cabin && std::fabs(robot.x - door_x) < 0.8 && std::fabs(robot.y) < 0.6)
        {
            text += "我挡住了电梯门，请帮忙把我推开。";
        }
        return text;
    }

    void publish_stage(const std::string& name)
    {
        if (name != last_stage)
        {
            last_stage = name;
            std_msgs::msg::String msg;
            msg.data = name;
            stage_pub_->publish(msg);
            RCLCPP_INFO(this->get_logger(), "Stage %s.", name.c_str());
            if (goal_handle && goal_handle->is_active())
            {
                auto feedback = std::make_shared<GoToFloor::Feedback>();
                feedback->stage = name;
                feedback->floor = floor.name;
                goal_handle->publish_feedback(feedback);
            }
        }
    }

    // 门的状态也给楼层管理和升降检测用。持续 0.5 s 才算变了
    void publish_door(double time)
    {
        const DoorState state = time - scan_time < 1.0 ? doorway.get_door() : DoorState::UNKNOWN;
        const std::string name = state == DoorState::OPEN ? "open" : state == DoorState::CLOSED ? "closed" : "unknown";
        if (name != new_door)
        {
            new_door = name;
            new_door_time = time;
        }
        if (name != last_door && time - new_door_time >= 0.5)
        {
            last_door = name;
            std_msgs::msg::String msg;
            msg.data = name;
            door_pub_->publish(msg);
        }
    }

    // 在 RViz 里画出轿厢、门、几个停车点，以及楼层和现在的阶段
    void publish_markers()
    {
        if (floor.name.empty() || marker_pub_->get_subscription_count() == 0)
        {
            return;
        }
        const Floor& f = floors[floor.index];
        const double x = size.get_door_x();
        const double y = size.cabin_width / 2.0;
        const double half_door = size.door_width / 2.0;
        visualization_msgs::msg::MarkerArray array;
        const auto add_line = [&](const std::vector<Point2D>& line, double width, double r, double g, double b)
        {
            auto& marker = add_marker(array, visualization_msgs::msg::Marker::LINE_STRIP, r, g, b);
            marker.scale.x = width;
            for (const auto& p : line)
            {
                const Point2D q = transform(f.elevator, p);
                geometry_msgs::msg::Point point;
                point.x = q.x;
                point.y = q.y;
                point.z = 0.05;
                marker.points.push_back(point);
            }
        };
        add_line({{x, half_door}, {x, y}, {-x, y}, {-x, -y}, {x, -y}, {x, -half_door}}, 0.05, 0.2, 0.5, 1.0);
        // 门：绿色开着，红色关着，灰色看不清
        const bool open = last_door == "open";
        const bool closed = last_door == "closed";
        add_line({{x, half_door}, {x, -half_door}}, 0.08,
                 closed ? 1.0
                 : open ? 0.1
                        : 0.5,
                 open     ? 0.9
                 : closed ? 0.1
                          : 0.5,
                 closed || open ? 0.1 : 0.5);
        for (const auto& pose : {f.waiting, compose(f.elevator, park), f.exit})
        {
            auto& marker = add_marker(array, visualization_msgs::msg::Marker::ARROW, 1.0, 0.7, 0.1);
            marker.pose.position.x = pose.x;
            marker.pose.position.y = pose.y;
            marker.pose.orientation.z = std::sin(pose.yaw / 2.0);
            marker.pose.orientation.w = std::cos(pose.yaw / 2.0);
            marker.scale.x = 0.3;
            marker.scale.y = marker.scale.z = 0.05;
        }
        auto& text = add_marker(array, visualization_msgs::msg::Marker::TEXT_VIEW_FACING, 0.1, 0.1, 0.1);
        const Point2D place = transform(f.elevator, {-1.7, 0.0});
        text.pose.position.x = place.x;
        text.pose.position.y = place.y;
        text.pose.position.z = 1.0;
        text.scale.z = 0.35;
        text.text = f.name + "\n" + last_stage; // RViz 的字体里没有中文，不显示说的话
        marker_pub_->publish(array);
    }

    visualization_msgs::msg::Marker& add_marker(visualization_msgs::msg::MarkerArray& array, int type, double r,
                                                double g, double b) const
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = global_frame;
        marker.ns = "elevator";
        marker.id = static_cast<int>(array.markers.size());
        marker.type = type;
        marker.pose.orientation.w = 1.0;
        marker.color.r = static_cast<float>(r);
        marker.color.g = static_cast<float>(g);
        marker.color.b = static_cast<float>(b);
        marker.color.a = 1.0F;
        array.markers.push_back(marker);
        return array.markers.back();
    }

    // 参数
    ElevatorSize size;
    std::vector<Floor> floors;
    Pose2D park; // 在轿厢里停在哪里，电梯坐标系，车头朝门
    std::string global_frame;
    std::string base_frame;
    double inside_margin;
    double move_timeout;
    double goal_timeout;
    double help_timeout;
    int goal_retries;

    // 任务
    Stage stage = Stage::IDLE;
    int target = 0;
    int goal_tries = 0;
    bool paused = false;
    double pause_time = 0.0;
    double help_time = 0.0;
    RideCoordinator coordinator;
    DoorwayMonitor doorway;
    std::shared_ptr<GoalHandle> goal_handle;
    xju_pnc::GoalTracker<NavigateToPose> navigator;
    bool navigating = false;
    double move_deadline = 0.0;
    Pose2D move_goal;

    // 输入
    FloorState floor;
    RideState ride;
    SensorHealth health;
    int seen_floor = -1;
    Pose2D robot; // 机器人在电梯坐标系里的位姿
    double scan_time = -1e9;
    double last_time = 0.0;
    std::string last_stage;
    std::string last_door; // 发布出去的
    std::string new_door;  // 刚看到的
    double new_door_time = 0.0;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<ElevatorPrompt>::SharedPtr prompt_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stage_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr door_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<FloorState>::SharedPtr floor_sub_;
    rclcpp::Subscription<RideState>::SharedPtr ride_sub_;
    rclcpp::Subscription<SensorHealth>::SharedPtr health_sub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
    rclcpp_action::Server<GoToFloor>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr marker_timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ElevatorCoordinator>("elevator_coordinator"));
    rclcpp::shutdown();
    return 0;
}
