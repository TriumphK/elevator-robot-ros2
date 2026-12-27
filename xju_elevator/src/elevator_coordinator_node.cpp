#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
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
#include "xju_interfaces/action/press_button.hpp"
#include "xju_interfaces/msg/elevator_car.hpp"
#include "xju_interfaces/msg/elevator_command.hpp"
#include "xju_interfaces/msg/elevator_prompt.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/ride_state.hpp"
#include "xju_interfaces/msg/sensor_health.hpp"
#include "xju_pnc/goal_tracker.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using Control = RideCoordinator::Control;
using ElevatorCar = xju_interfaces::msg::ElevatorCar;
using ElevatorCommand = xju_interfaces::msg::ElevatorCommand;
using ElevatorPrompt = xju_interfaces::msg::ElevatorPrompt;
using FloorState = xju_interfaces::msg::FloorState;
using GoToFloor = xju_interfaces::action::GoToFloor;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoToFloor>;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using PressButton = xju_interfaces::action::PressButton;
using RideState = xju_interfaces::msg::RideState;
using SensorHealth = xju_interfaces::msg::SensorHealth;

/*
    跨楼层任务：动作 go_to_floor，去某一层的某个位置
    ---不在同一层就先乘电梯：去候梯点、叫电梯、让人先出、找空位置进去、选楼层、到站出来，再去目标位置
    ---叫电梯、选楼层、按住门都由机器人自己做：和电梯通信，或者用机械臂按按钮
    ---用激光看门开没开、有没有人、哪里有位置、路通不通，走路交给 Nav2
    ---说的话发到 elevator/prompt，text 接语音播报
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
    ElevatorCoordinator(const std::string& name):
        Node(name),
        navigator(this, "navigate_to_pose"),
        arm(this, "press_button")
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorCoordinator.");
        size = load_elevator_size(*this);
        floors = load_floors(*this);
        global_frame = this->declare_parameter("global_frame", "map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        move_timeout = this->declare_parameter("move_timeout", 90.0);
        goal_timeout = this->declare_parameter("goal_timeout", 300.0);
        goal_retries = this->declare_parameter("goal_retries", 3);
        controls = this->declare_parameter("controls", std::vector<std::string>{"link", "arm"});
        person_margin = this->declare_parameter("person_margin", 0.3);
        cabin_panel = get_pose_parameter(*this, "cabin_panel_pose", {0.15, -0.32, -1.5708});
        const auto values = this->declare_parameter(
            "park_spots", std::vector<double>{-0.25, -0.32, -0.25, 0.32, 0.1, -0.32, 0.1, 0.32, 0.15, 0.0});
        for (size_t i = 0; i + 1 < values.size(); i += 2)
        {
            spots.push_back({values[i], values[i + 1], 0.0});
        }

        RideCoordinator::Params params;
        params.yield_time = this->declare_parameter("yield_time", params.yield_time);
        params.person_delay = this->declare_parameter("person_delay", params.person_delay);
        params.ask_open_time = this->declare_parameter("ask_open_time", params.ask_open_time);
        params.prompt_period = this->declare_parameter("prompt_period", params.prompt_period);
        params.hold_timeout = this->declare_parameter("hold_timeout", params.hold_timeout);
        params.let_go_time = this->declare_parameter("let_go_time", params.let_go_time);
        params.call_timeout = this->declare_parameter("call_timeout", params.call_timeout);
        params.ride_timeout = this->declare_parameter("ride_timeout", params.ride_timeout);
        params.help_timeout = this->declare_parameter("help_timeout", params.help_timeout);
        params.max_retries = this->declare_parameter("max_retries", params.max_retries);
        help_timeout = params.help_timeout;
        coordinator = RideCoordinator(params);
        doorway = DoorwayMonitor(size, DoorwayMonitor::Params(), spots);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        const auto latched = rclcpp::QoS(1).transient_local();
        prompt_pub_ = this->create_publisher<ElevatorPrompt>("elevator/prompt", 10);
        stage_pub_ = this->create_publisher<std_msgs::msg::String>("elevator/stage", latched);
        door_pub_ = this->create_publisher<std_msgs::msg::String>("elevator/door", latched);
        command_pub_ = this->create_publisher<ElevatorCommand>("elevator/command", latched);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("elevator/markers", latched);
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), std::bind(&ElevatorCoordinator::scan_cb, this, std::placeholders::_1));
        floor_sub_ = this->create_subscription<FloorState>(
            "elevator/floor_state", latched, [this](const FloorState::ConstSharedPtr msg) { floor = *msg; });
        ride_sub_ = this->create_subscription<RideState>("elevator/ride_state", latched,
                                                         [this](const RideState::ConstSharedPtr msg) { ride = *msg; });
        car_sub_ = this->create_subscription<ElevatorCar>(
            "elevator/car_state", latched, [this](const ElevatorCar::ConstSharedPtr msg) { car = *msg; });
        correction_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 5, [this](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr)
            { correction_time = this->now().seconds(); });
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
        arm.cancel_goal();
        pressing = false;
        send_command(RideCoordinator::Command()); // 不用电梯了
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
        check_places(*msg, relative_to(elevator, laser));
        if (std::fabs(robot.x) > 4.0 || std::fabs(robot.y) > 3.0)
        {
            doorway.reset(); // 离得远或者角度太偏，看不准门
            return;
        }
        const double time = this->now().seconds();
        if (time - correction_time < 0.5)
        {
            doorway.rebase();
        }
        doorway.update(*msg, relative_to(elevator, laser), robot, time);
        scan_time = time;
    }

    // 要去的地方有没有站着人
    void check_places(const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser)
    {
        const Floor& here = floors[floor.index];
        const auto is_taken = [&](const Pose2D& place, double radius)
        { return doorway.is_place_taken(scan, laser, robot, place, radius); };
        waiting_taken.resize(here.waiting.size());
        for (size_t i = 0; i < here.waiting.size(); ++i)
        {
            waiting_taken[i] = is_taken(relative_to(here.elevator, here.waiting[i]), size.robot_radius + person_margin);
        }
        const Pose2D panel = floor.in_cabin ? cabin_panel : relative_to(here.elevator, here.panel);
        panel_taken = is_taken(panel, size.robot_radius + 0.1);
        goal_taken = is_taken(relative_to(here.elevator, move_goal), size.robot_radius + 0.1);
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
        // 靠近门时才看得清门，看不到就用电梯报告的
        const bool seeing = time - scan_time < 1.0;
        const bool car_here = car.connected && car.floor == floor.index && !car.moving;
        RideCoordinator::Input in;
        in.dt = dt;
        in.control = get_control();
        in.floor = floor.index;
        in.floor_known = floor.status == FloorState::OK;
        in.floor_busy = floor.status == FloorState::SWITCHING;
        in.floor_lost = floor.status == FloorState::UNKNOWN;
        in.can_feel = ride.state != RideState::UNKNOWN || car.connected;
        in.riding = ride.state == RideState::RIDING || (car.connected && car.moving && floor.in_cabin);
        in.accepted = car.connected && car.destination == floors[target].name;
        in.car_away = car.connected && !car_here;
        in.car_ready = car_here && car.door == ElevatorCar::DOOR_OPEN;
        in.in_cabin = floor.in_cabin;
        in.out_of_door = robot.x > size.get_door_x() + size.door_outer + size.robot_radius;
        in.facing_door =
            std::fabs(robot.yaw) < 0.6 || std::fabs(normalize_angle(robot.yaw - face_door(robot).yaw)) < 0.6;
        in.near_door = robot.x > -0.1;
        in.in_the_way = in.near_door && std::fabs(robot.y) < 0.25;
        in.in_front = !floor.in_cabin && robot.x < size.get_door_x() + size.lobby_depth &&
                      std::fabs(robot.y) < size.door_width / 2.0 + size.robot_width / 2.0;
        in.can_move = health.can_move;
        in.door = seeing ? doorway.get_door() : DoorState::UNKNOWN;
        if (in.door == DoorState::UNKNOWN && car.connected && (car_here || floor.in_cabin))
        {
            in.door = car.door == ElevatorCar::DOOR_OPEN     ? DoorState::OPEN
                      : car.door == ElevatorCar::DOOR_CLOSED ? DoorState::CLOSED
                                                             : DoorState::UNKNOWN;
        }
        in.people_present = !seeing || doorway.is_people_present();
        in.people_moving = !seeing || doorway.is_people_moving();
        in.people_leaving = seeing && doorway.is_people_leaving();
        in.spot = seeing ? doorway.get_free_spot() : -1;
        in.possible_spot = seeing ? doorway.get_possible_spot() : 0;
        in.spot_taken = seeing && doorway.get_spot(coordinator.get_spot()) == SpotState::TAKEN;
        in.front_spot = seeing && floor.in_cabin ? doorway.get_front_spot(robot) : -1;
        in.exit_clear = seeing && doorway.is_exit_clear();
        in.waiting_taken = waiting_taken;
        in.waiting_taken.resize(floors[floor.index].waiting.size());
        in.goal_taken = goal_taken;
        in.panel_taken = panel_taken;
        in.move_result = get_move_result(time);
        in.press_result = get_press_result();
        if (in.control != last_control)
        {
            static const char* names[] = {"nothing", "link", "arm", "person"};
            RCLCPP_INFO(this->get_logger(), "Operate the elevator by %s.", names[static_cast<int>(in.control)]);
            last_control = in.control;
        }
        const auto out = coordinator.update(in);

        switch (out.move)
        {
            case RideCoordinator::Move::TO_WAITING:
                send_goal(floors[floor.index].waiting[out.option], move_timeout);
                break;
            case RideCoordinator::Move::TO_LOOK:
                send_goal(floors[floor.index].look, move_timeout);
                break;
            case RideCoordinator::Move::TO_CABIN:
                send_goal(compose(floors[floor.index].elevator, get_park_pose(out.option)), move_timeout);
                break;
            case RideCoordinator::Move::TO_DOOR_SIDE:
                send_goal(compose(floors[floor.index].elevator, face_door(spots[out.option])), move_timeout);
                break;
            case RideCoordinator::Move::TO_EXIT:
                send_goal(floors[floor.index].exit, move_timeout);
                break;
            case RideCoordinator::Move::TO_HALL_PANEL:
                send_goal(floors[floor.index].panel, move_timeout);
                break;
            case RideCoordinator::Move::TO_CABIN_PANEL:
                send_goal(compose(floors[floor.index].elevator, cabin_panel), move_timeout);
                break;
            case RideCoordinator::Move::CANCEL:
                stop_moving();
                break;
            default:
                break;
        }
        if (out.press != RideCoordinator::Press::NONE)
        {
            press(out.press);
        }
        send_command(out.command);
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

    // ---------- 操作电梯 ----------
    // 按配置里的顺序，用第一个现在能用的办法
    Control get_control()
    {
        for (const auto& name : controls)
        {
            if (name == "link" && car.connected)
            {
                return Control::LINK;
            }
            if (name == "arm" && arm.is_ready())
            {
                return Control::ARM;
            }
            if (name == "person")
            {
                return Control::PERSON;
            }
        }
        return Control::NONE;
    }

    void send_command(const RideCoordinator::Command& value)
    {
        ElevatorCommand msg;
        msg.active = value.active;
        if (value.active)
        {
            // 不确定在哪一层时，以电梯报告的为准
            const int here =
                floor.status != FloorState::OK && car.connected && car.floor >= 0 ? car.floor : floor.index;
            msg.floor = floors[value.to_target ? target : here].name;
            msg.hold_door = value.hold_door;
        }
        if (msg.active != command.active || msg.floor != command.floor || msg.hold_door != command.hold_door)
        {
            msg.header.stamp = this->now();
            command_pub_->publish(msg);
            command = msg;
        }
    }

    // 在轿厢里的某个位置，车头朝着门的中间，电梯坐标系
    Pose2D face_door(const Pose2D& pose) const
    {
        return {pose.x, pose.y, std::atan2(-pose.y, std::max(size.get_door_x() - pose.x, 0.3))};
    }

    // 第几个停车位，-1 是就在原地，车头转到朝着门
    Pose2D get_park_pose(int index) const
    {
        if (index >= 0 && index < static_cast<int>(spots.size()))
        {
            return spots[index];
        }
        // 离壁太近转不开，往里收一点
        const double x = size.cabin_length / 2.0 - size.spot_radius;
        const double y = size.cabin_width / 2.0 - size.spot_radius;
        return face_door({std::clamp(robot.x, -x, x), std::clamp(robot.y, -y, y), 0.0});
    }

    void press(RideCoordinator::Press what)
    {
        PressButton::Goal goal;
        goal.button = what == RideCoordinator::Press::TARGET ? floors[target].name
                      : target > floor.index                 ? "up"
                                                             : "down";
        RCLCPP_INFO(this->get_logger(), "Press the button %s.", goal.button.c_str());
        arm.send_goal(goal);
        pressing = true;
    }

    RideCoordinator::MoveResult get_press_result()
    {
        if (!pressing || arm.get_status() == xju_pnc::GoalStatus::ACTIVE)
        {
            return RideCoordinator::MoveResult::NONE;
        }
        pressing = false;
        return arm.get_status() == xju_pnc::GoalStatus::SUCCEEDED ? RideCoordinator::MoveResult::SUCCEEDED
                                                                  : RideCoordinator::MoveResult::FAILED;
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
    // 上一个目标还没走完，就先取消，过一会儿再发新的。直接换的话，Nav2 要等下一次规划才换路，最多晚 1 s，
    // 还可能把上一个目标的“到了”当成新目标的
    void send_goal(const Pose2D& pose, double timeout)
    {
        const double time = this->now().seconds();
        move_goal = pose;
        move_deadline = time + timeout;
        resends = 0;
        navigating = true;
        canceling = navigator.get_status() == xju_pnc::GoalStatus::ACTIVE;
        if (canceling)
        {
            navigator.cancel_goal();
            cancel_time = time;
        }
        else
        {
            start_navigation();
        }
    }

    void start_navigation()
    {
        const Pose2D& pose = move_goal;
        NavigateToPose::Goal goal;
        goal.pose.header.frame_id = global_frame;
        goal.pose.header.stamp = this->now();
        goal.pose.pose.position.x = pose.x;
        goal.pose.pose.position.y = pose.y;
        goal.pose.pose.orientation.z = std::sin(pose.yaw / 2.0);
        goal.pose.pose.orientation.w = std::cos(pose.yaw / 2.0);
        navigator.send_goal(goal);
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
        if (canceling)
        {
            if (time - cancel_time >= 0.2)
            {
                canceling = false;
                start_navigation();
            }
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
        // Nav2 换目标时，偶尔会把上一个目标的“到了”当成这一个的，所以看一下是不是真的到了，不是就再发一次
        Pose2D base;
        if (!get_pose(base_frame, base))
        {
            return RideCoordinator::MoveResult::SUCCEEDED;
        }
        const double distance = std::hypot(base.x - move_goal.x, base.y - move_goal.y);
        const double turn = std::fabs(normalize_angle(base.yaw - move_goal.yaw));
        if (distance > 0.6 || turn > 0.6)
        {
            RCLCPP_WARN(this->get_logger(), "Navigation says it arrived, but it is %.2f m and %.2f rad away.", distance,
                        turn);
            if (++resends > 3)
            {
                return RideCoordinator::MoveResult::FAILED;
            }
            navigating = true;
            start_navigation();
            return RideCoordinator::MoveResult::NONE;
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
        const bool by_person = last_control == Control::PERSON;
        switch (prompt)
        {
            case Prompt::GO_FIRST:
                msg.type = ElevatorPrompt::GO_FIRST;
                msg.text = "您先请。";
                break;
            case Prompt::ENTERING:
                msg.type = by_person ? ElevatorPrompt::HOLD_DOOR : ElevatorPrompt::PASSING;
                msg.text = by_person ? "我要进电梯了，请帮我挡一下门。" : "我要进电梯了，请注意。";
                break;
            case Prompt::WAIT_NEXT:
                msg.type = ElevatorPrompt::WAIT_NEXT;
                msg.text = "您先走，我等下一趟。";
                break;
            case Prompt::STEP_OUT:
                msg.type = ElevatorPrompt::GO_FIRST;
                msg.text = "我挡着您了，我先出去，您先请。";
                break;
            case Prompt::EXITING:
                msg.type = by_person ? ElevatorPrompt::HOLD_DOOR : ElevatorPrompt::PASSING;
                msg.text = by_person ? "我要出电梯了，请帮我挡一下门。" : "我要出电梯了，请注意。";
                break;
            case Prompt::MAKE_WAY:
                msg.type = ElevatorPrompt::MAKE_WAY;
                msg.text = "不好意思，我要出电梯，麻烦让一下。";
                break;
            case Prompt::STAY_IN:
                msg.type = ElevatorPrompt::WAIT_NEXT;
                msg.text = "您先走，我等会儿再出去。";
                break;
            case Prompt::HELP:
                msg.type = ElevatorPrompt::HELP;
                msg.text = get_help_text();
                break;
            case Prompt::THANKS:
                msg.type = ElevatorPrompt::THANKS;
                msg.text = "我出来了，谢谢您。";
                break;
            // 下面几句只有请人代按时才说
            case Prompt::CALL:
                msg.type = ElevatorPrompt::CALL;
                msg.text = "您好，我要去 " + msg.floor + "，请帮我按一下电梯，谢谢。";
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
        if (last_control == Control::NONE)
        {
            text += "和电梯的通信断了。";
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
        std::vector<Pose2D> poses{f.waiting.front(), f.exit};
        for (const auto& spot : spots)
        {
            poses.push_back(compose(f.elevator, spot));
        }
        for (const auto& pose : poses)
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
    std::vector<Pose2D> spots;         // 轿厢里可以停车的地方，电梯坐标系，车头朝门，按喜好排
    Pose2D cabin_panel;                // 在轿厢里用机械臂按按钮时停在哪里
    double person_margin;              // 候梯时离别人至少多远
    std::vector<std::string> controls; // 操作电梯的办法，按喜好排
    std::string global_frame;
    std::string base_frame;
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
    xju_pnc::GoalTracker<PressButton> arm;
    bool pressing = false;
    Control last_control = Control::NONE;
    ElevatorCommand command; // 最近一次发给电梯的
    bool navigating = false;
    bool canceling = false; // 上一个目标刚取消，新的还没有发
    double cancel_time = 0.0;
    double move_deadline = 0.0;
    Pose2D move_goal;
    int resends = 0;                 // 同一个目标重发了几次
    std::vector<bool> waiting_taken; // 每个候梯点有没有站着人
    bool goal_taken = false;         // 要去的地方有没有站着人
    bool panel_taken = false;        // 按钮面板前面有没有站着人

    // 输入
    FloorState floor;
    RideState ride;
    SensorHealth health;
    ElevatorCar car; // 电梯自己报告的状态
    int seen_floor = -1;
    Pose2D robot; // 机器人在电梯坐标系里的位姿
    double scan_time = -1e9;
    double correction_time = -1e9; // 上次修正定位的时间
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
    rclcpp::Subscription<ElevatorCar>::SharedPtr car_sub_;
    rclcpp::Subscription<SensorHealth>::SharedPtr health_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr correction_sub_;
    rclcpp::Publisher<ElevatorCommand>::SharedPtr command_pub_;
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
