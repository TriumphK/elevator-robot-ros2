#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"
#include "xju_elevator/doorway_monitor.hpp"
#include "xju_elevator/floor_table.hpp"
#include "xju_elevator/prompt_texts.hpp"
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
    ---停靠时用三维激光看身后有没有人想出去，被自己挡住了就让
    ---门口的人是在往外走、还是在往里走，也用它看。用机械臂时门开几秒就关，要紧跟着前面的人进出
    ---enter_backward 打开时，等电梯就转过身背对着门，用后相机和三维激光看门、看人，倒着进轿厢
    ---进出电梯、中途停靠、快到的时候都说一声，发到 elevator/prompt，由 voice_node 念出来
*/
class ElevatorCoordinator: public rclcpp::Node
{
    enum class Stage
    {
        IDLE,
        RIDE,   // 乘电梯
        GO_GOAL // 去目标位置
    };

    // 一个往后看的传感器最近看到的，laser 是那时候它在里程计坐标系里的位姿。用的时候再按现在的定位换算，
    // 不然定位一修正，几个传感器看到的就对不上了
    struct Sight
    {
        sensor_msgs::msg::LaserScan::ConstSharedPtr scan;
        Pose2D laser;
        double time = -1e9;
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
        texts.load(*this);
        global_frame = this->declare_parameter("global_frame", "map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        odom_frame = this->declare_parameter("odom_frame", "odom");
        move_timeout = this->declare_parameter("move_timeout", 90.0);
        goal_timeout = this->declare_parameter("goal_timeout", 300.0);
        goal_retries = this->declare_parameter("goal_retries", 3);
        controls = this->declare_parameter("controls", std::vector<std::string>{"link", "arm"});
        person_margin = this->declare_parameter("person_margin", 0.3);
        // 在轿厢里按按钮可以停的地方，前面的先用。最后一个在门的正前方，会挡着别人，没有别人时却最快
        panels = {get_pose_parameter(*this, "cabin_panel_pose", {0.15, -0.32, -1.5708})};
        for (const Pose2D& pose : get_poses_parameter(*this, "spare_panel_poses", {{0.3, -0.3, -1.5708}}))
        {
            panels.push_back(pose);
        }
        panels.push_back(get_pose_parameter(*this, "alone_panel_pose", {0.2, -0.05, -1.5708}));
        const auto values = this->declare_parameter(
            "park_spots",
            std::vector<double>{-0.25, -0.32, -0.25, 0.32, 0.1,  -0.32, 0.1,  0.32, 0.15, 0.0, -0.25, 0.0,
                                -0.05, -0.2,  -0.05, 0.2,  0.15, -0.18, 0.15, 0.18, -0.1, 0.0, 0.28,  0.0});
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
        params.stuck_time = this->declare_parameter("stuck_time", params.stuck_time);
        params.front_time = this->declare_parameter("front_time", params.front_time);
        params.open_timeout = this->declare_parameter("open_timeout", params.open_timeout);
        params.squeeze_time = this->declare_parameter("squeeze_time", params.squeeze_time);
        params.step_out_time = this->declare_parameter("step_out_time", params.step_out_time);
        params.let_go_time = this->declare_parameter("let_go_time", params.let_go_time);
        params.call_timeout = this->declare_parameter("call_timeout", params.call_timeout);
        params.ride_timeout = this->declare_parameter("ride_timeout", params.ride_timeout);
        params.help_timeout = this->declare_parameter("help_timeout", params.help_timeout);
        params.max_yields = this->declare_parameter("max_yields", params.max_yields);
        params.max_retries = this->declare_parameter("max_retries", params.max_retries);
        enter_backward = this->declare_parameter("enter_backward", params.enter_backward);
        params.enter_backward = enter_backward;
        params.enter_to_panel = this->declare_parameter("enter_to_panel", params.enter_to_panel);
        params.follow_people = this->declare_parameter("follow_people", params.follow_people);
        params.alone_panel = static_cast<int>(panels.size()) - 1;
        hall_controller = this->declare_parameter("hall_controller", "FollowPath");
        cabin_controller = this->declare_parameter("cabin_controller", "CabinPath");
        help_timeout = params.help_timeout;
        coordinator = RideCoordinator(params);
        doorway = DoorwayMonitor(size, DoorwayMonitor::Params(), spots, panels);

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
        around_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_around", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
            {
                around_time = this->now().seconds();
                track_people(*msg);
                watch_people(*msg);
                look(msg, around);
            });
        if (enter_backward)
        {
            back_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "scan_back", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
                {
                    if (this->now().seconds() - around_time > 0.5 && is_facing_away())
                    {
                        watch_people(*msg);
                    }
                    look(msg, back);
                });
            look_back_pub_ = this->create_publisher<std_msgs::msg::Bool>("look_back", latched);
        }
        controller_pub_ = this->create_publisher<std_msgs::msg::String>("controller_selector", latched);
        floor_sub_ = this->create_subscription<FloorState>(
            "elevator/floor_state", latched, [this](const FloorState::ConstSharedPtr msg) { floor = *msg; });
        ride_sub_ = this->create_subscription<RideState>("elevator/ride_state", latched,
                                                         [this](const RideState::ConstSharedPtr msg) { ride = *msg; });
        car_sub_ = this->create_subscription<ElevatorCar>(
            "elevator/car_state", latched, [this](const ElevatorCar::ConstSharedPtr msg) { car = *msg; });
        correction_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 5, [this](const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr)
            { correction_time = align_time = this->now().seconds(); });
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
        back_lost = false; // 上一趟看不到身后，这一趟重新看
        stage = Stage::RIDE;
    }

    void finish(bool success, const std::string& message)
    {
        navigator.cancel_goal();
        use_controller(hall_controller); // 不乘电梯了，别的导航还用平时的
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
    // frame 在 parent 里的位姿
    bool get_pose(const std::string& parent, const std::string& frame, Pose2D& pose)
    {
        try
        {
            const auto t = tf_buffer_->lookupTransform(parent, frame, tf2::TimePointZero).transform;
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
        if (this->now().seconds() - around_time > 0.5)
        {
            track_people(*msg); // 三维激光坏了，只看得到前面和两边
            if (!is_facing_away())
            {
                watch_people(*msg);
            }
        }
        if (floor.name.empty() || !get_pose(global_frame, msg->header.frame_id, laser) ||
            !get_pose(global_frame, base_frame, base))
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
        const double time = this->now().seconds();
        Pose2D odom;
        const bool has_odom = get_pose(global_frame, odom_frame, odom);
        const bool corrected = has_odom && is_changed(last_odom, odom, 0.01, 0.005);
        if (corrected)
        {
            last_odom = odom;
            correction_time = time;
        }
        // 自己动没动只看里程计，定位修正也会让位姿变
        const Pose2D here = relative_to(odom, base);
        const bool moving = has_odom && is_changed(last_here, here, 0.01, 0.01);
        move_time = moving ? time : move_time;
        if (has_odom && std::hypot(here.x - last_here.x, here.y - last_here.y) > 0.05 * (time - scan_time))
        {
            roll_time = time;
        }
        last_here = here;
        std::vector<DoorwayMonitor::View> views{{msg.get(), relative_to(elevator, laser)}};
        std::vector<DoorwayMonitor::View> behind; // 看得到身后的
        for (const Sight* sight : {&back, &around})
        {
            // 二维激光坏了时，scan 就是三维激光切出来的那一圈，不用再看一遍
            if (has_odom && time - sight->time < 0.5 && sight->scan->header.frame_id != msg->header.frame_id)
            {
                behind.push_back({sight->scan.get(), relative_to(elevator, compose(odom, sight->laser))});
            }
        }
        if (is_facing_away())
        {
            views.insert(views.end(), behind.begin(), behind.end());
        }
        check_places(views);
        if (std::fabs(robot.x) > 4.0 || std::fabs(robot.y) > 3.0)
        {
            doorway.reset(); // 离得远或者角度太偏，看不准门
            return;
        }
        if (moving || time - correction_time < 0.5)
        {
            doorway.rebase();
        }
        // 在轿厢里，前面的激光看不到的地方也要看：身后哪里空着，转身会不会碰到旁边的人
        const bool looking = floor.in_cabin && !behind.empty();
        doorway.update(views, robot, time, is_facing_away(), looking ? &behind.back() : nullptr);
        scan_time = time;
    }

    static bool is_changed(const Pose2D& last, const Pose2D& now, double distance, double angle)
    {
        const Pose2D step = relative_to(last, now);
        return std::hypot(step.x, step.y) > distance || std::fabs(step.yaw) > angle;
    }

    // 记下往后看的传感器看到的，和那时候它在哪里。全是 nan 就是什么都没有看到
    void look(const sensor_msgs::msg::LaserScan::ConstSharedPtr& scan, Sight& sight)
    {
        Pose2D laser;
        const bool blank = std::all_of(scan->ranges.begin(), scan->ranges.end(), [](float r) { return std::isnan(r); });
        if (blank || !get_pose(odom_frame, scan->header.frame_id, laser))
        {
            return;
        }
        sight.scan = scan;
        sight.laser = laser;
        sight.time = this->now().seconds();
    }

    // 在厅外或者门中间，背对着电梯。正往外走的时候要看的是前面，不算
    bool is_facing_away() const
    {
        const auto state = coordinator.get_state();
        const bool leaving = state == RideCoordinator::State::EXITING || state == RideCoordinator::State::STEP_OUT;
        return enter_backward && !floor.in_cabin && std::fabs(robot.yaw) < M_PI / 2.0 &&
               !(leaving && !is_out_of_door());
    }

    bool is_out_of_door() const
    {
        return size.is_out_of_door(robot);
    }

    // 看得清门和人。背对着电梯的话，要有往后看的传感器
    bool is_seeing(double time) const
    {
        return time - scan_time < 1.0 && (!is_facing_away() || time - std::max(back.time, around.time) < 1.0);
    }

    // 看不看得到身后。后相机刚打开时要等一会儿；在轿厢里它是关着的，先当作看得到，出去以后再看
    bool can_see_back(double time)
    {
        if (time - std::max(back.time, around.time) < 1.0)
        {
            back_lost = false;
        }
        else if (looking_back && time - look_back_time > 5.0)
        {
            back_lost = true;
        }
        return enter_backward && !back_lost;
    }

    // 只有在厅外乘电梯时才用后相机
    void switch_back_camera(bool on, double time)
    {
        if (enter_backward && on != looking_back)
        {
            looking_back = on;
            look_back_time = time;
            std_msgs::msg::Bool msg;
            msg.data = on;
            look_back_pub_->publish(msg);
        }
    }

    // 停靠时跟着轿厢里的人，看有没有想出去的。换地图的时候机器人停着，按刚才的位置接着看
    void track_people(const sensor_msgs::msg::LaserScan& scan)
    {
        Pose2D laser;
        Pose2D odom;
        if (!floor.in_cabin || !get_pose(base_frame, scan.header.frame_id, laser) ||
            !get_pose(odom_frame, base_frame, odom))
        {
            return;
        }
        // 感觉不到升降时，门关着就当作在走
        const bool moving = is_riding() || (!can_feel() && doorway.get_door() == DoorState::CLOSED);
        track_time = this->now().seconds();
        // 定位刚重新对准过，或者自己刚转完身、还在修正，就换成新的位姿。站久了再变，多半是定位自己在漂，不管它
        const bool corrected =
            track_time - align_time < 1.0 || (track_time - correction_time < 1.0 && track_time - move_time < 4.0);
        doorway.track(scan, laser, robot, odom, moving, track_time, corrected);
    }

    // 看门口的人往哪边走。换地图的时候位姿对不上，先不看
    void watch_people(const sensor_msgs::msg::LaserScan& scan)
    {
        Pose2D laser;
        Pose2D base;
        if (stage != Stage::RIDE || floor.name.empty() || floor.status == FloorState::SWITCHING ||
            !get_pose(global_frame, scan.header.frame_id, laser) || !get_pose(global_frame, base_frame, base))
        {
            return;
        }
        const Pose2D& elevator = floors[floor.index].elevator;
        const Pose2D here = relative_to(elevator, base);
        if (std::fabs(here.x) < 4.0 && std::fabs(here.y) < 3.0)
        {
            watch_time = this->now().seconds();
            doorway.watch(scan, relative_to(elevator, laser), here, watch_time);
        }
    }

    // 门口的人往哪边走。没有传感器看得到时，按激光点有没有动来猜：里面在动就当作有人要出来
    DoorwayMonitor::Traffic get_traffic(double time, bool seeing) const
    {
        if (time - watch_time < 1.0)
        {
            return doorway.get_traffic();
        }
        DoorwayMonitor::Traffic traffic;
        traffic.near = seeing && doorway.is_people_present();
        traffic.leaving = !seeing || doorway.is_cabin_moving();
        traffic.going_in = !seeing || doorway.is_people_moving();
        return traffic;
    }

    // 要去的地方有没有站着人
    void check_places(const std::vector<DoorwayMonitor::View>& views)
    {
        const Floor& here = floors[floor.index];
        const auto is_taken = [&](const Pose2D& place, double radius)
        { return doorway.is_place_taken(views, robot, place, radius); };
        waiting_taken.resize(here.waiting.size());
        for (size_t i = 0; i < here.waiting.size(); ++i)
        {
            waiting_taken[i] = is_taken(relative_to(here.elevator, here.waiting[i]), size.robot_radius + person_margin);
        }
        beside_taken.resize(here.beside.size());
        for (size_t i = 0; i < here.beside.size(); ++i)
        {
            beside_taken[i] = is_taken(relative_to(here.elevator, here.beside[i]), size.robot_radius + 0.15);
        }
        panel_taken = !floor.in_cabin && is_taken(relative_to(here.elevator, here.panel), size.robot_radius + 0.1);
        goal_taken = is_taken(relative_to(here.elevator, move_goal), size.robot_radius + 0.1);
    }

    // ---------- 主循环 ----------
    void on_timer()
    {
        const double time = this->now().seconds();
        const double dt = std::clamp(time - last_time, 0.0, 0.5);
        last_time = time;
        publish_door(time);
        switch_back_camera(stage == Stage::RIDE && !floor.in_cabin, time);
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

    // 能不能知道电梯在不在走
    bool can_feel() const
    {
        return ride.state != RideState::UNKNOWN || car.connected;
    }

    bool is_riding() const
    {
        return ride.state == RideState::RIDING || (car.connected && car.moving && floor.in_cabin);
    }

    // 离门近，里面的人要从旁边过
    static bool is_near_door(const Pose2D& pose)
    {
        return pose.x > -0.1;
    }

    // 轿厢里按得到按钮的地方，现在用第几个。没有返回 -1
    // 在厅外找第一个空着、走得过去的；在轿厢里，正要去的还站得下就不换，看不到时当作都站得下
    int find_panel(bool seeing) const
    {
        if (!floor.in_cabin)
        {
            return seeing ? doorway.get_free_panel() : -1;
        }
        const int now = coordinator.get_panel_spot();
        return seeing ? doorway.choose_panel(now) : std::max(now, 0);
    }

    // 要让开门口的话挪到哪里：空着、又不在门正前方的停车位里，离自己最近的。没有，或者就在自己这里，返回 -1
    // 不从门前面横穿到另一边去，上来的人正往那边走。电梯走着的时候大家都站着，才可以
    int find_aside_spot() const
    {
        int best = -1;
        double shortest = 1e9;
        for (size_t i = 0; i < spots.size(); ++i)
        {
            const double distance = std::hypot(spots[i].x - robot.x, spots[i].y - robot.y);
            const bool crossing = std::fabs(robot.y) > 0.1 && spots[i].y * robot.y < 0.0 && !is_riding();
            if (doorway.get_spot(static_cast<int>(i)) == SpotState::FREE && !is_in_the_way(spots[i]) && !crossing &&
                distance < shortest)
            {
                best = static_cast<int>(i);
                shortest = distance;
            }
        }
        return shortest > 0.2 ? best : -1;
    }

    // 正好在门前面，别人不好进出
    static bool is_in_the_way(const Pose2D& pose)
    {
        return is_near_door(pose) && std::fabs(pose.y) < 0.25;
    }

    // 车身的轴线和门中间差多少，车头、车尾哪一头对着门都算
    double get_door_angle(const Pose2D& pose) const
    {
        const double angle = std::fabs(normalize_angle(aim_at_door(pose) - pose.yaw));
        return std::min(angle, M_PI - angle);
    }

    void update_ride(double time, double dt)
    {
        // 靠近门时才看得清门，看不到就用电梯报告的
        const bool seeing = is_seeing(time);
        const bool car_here = car.connected && car.floor == floor.index && !car.moving;
        RideCoordinator::Input in;
        in.dt = dt;
        in.control = get_control();
        in.floor = floor.index;
        in.floor_known = floor.status == FloorState::OK;
        in.floor_busy = floor.status == FloorState::SWITCHING;
        in.floor_lost = floor.status == FloorState::UNKNOWN;
        in.can_feel = can_feel();
        in.riding = is_riding();
        in.arriving = is_arriving(dt);
        in.accepted = car.connected && car.destination == floors[target].name;
        in.car_away = car.connected && !car_here;
        in.car_ready = car_here && car.door == ElevatorCar::DOOR_OPEN;
        in.in_cabin = floor.in_cabin;
        in.clear_of_door = floor.in_cabin && size.is_clear_of_door(robot);
        in.out_of_door = is_out_of_door();
        in.in_doorway = size.is_in_doorway(robot);
        in.facing_door = doorway.is_facing_door(robot);
        in.turn_clear = !floor.in_cabin || doorway.can_turn_to_door(robot);
        in.turn_tight = in.turn_clear || doorway.can_turn_to_door(robot, true);
        in.near_door = is_near_door(robot);
        in.in_the_way = is_in_the_way(robot);
        in.in_front = !floor.in_cabin && robot.x < size.get_door_x() + size.lobby_depth &&
                      std::fabs(robot.y) < size.door_width / 2.0 + size.robot_width / 2.0;
        in.at_door =
            !floor.in_cabin && robot.x < size.get_door_x() + 0.7 && std::fabs(robot.y) < size.door_width / 2.0 + 0.1;
        in.beside_door = !floor.in_cabin && !in.at_door && get_door_angle(robot) < 0.45 &&
                         std::hypot(robot.x - size.get_door_x(), robot.y) < 1.3;
        in.back_to_door = !floor.in_cabin && std::fabs(robot.yaw) < M_PI / 2.0;
        in.near_goal = navigating && is_near(move_goal, 0.35);
        in.rolling = time - roll_time < 0.2;
        in.can_move = health.can_move;
        in.can_see_back = can_see_back(time);
        in.door = seeing ? doorway.get_door() : DoorState::UNKNOWN;
        if (in.door == DoorState::UNKNOWN && car.connected && (car_here || floor.in_cabin))
        {
            in.door = car.door == ElevatorCar::DOOR_OPEN     ? DoorState::OPEN
                      : car.door == ElevatorCar::DOOR_CLOSED ? DoorState::CLOSED
                                                             : DoorState::UNKNOWN;
        }
        in.people_present = !seeing || doorway.is_people_present();
        in.people_moving = !seeing || doorway.is_people_moving();
        in.cabin_moving = !seeing || doorway.is_cabin_moving();
        in.doorway_busy = !seeing || doorway.is_doorway_busy();
        in.cabin_occupied = !seeing || doorway.is_cabin_occupied();
        in.traffic = get_traffic(time, seeing);
        in.others_inside = time - around_time > 1.0 || doorway.is_anyone_inside();
        in.stuck_time = time - track_time < 1.0 ? doorway.get_stuck_time() : 0.0;
        in.spot = seeing ? doorway.get_free_spot() : -1;
        in.spot_in_the_way = in.spot >= 0 && is_in_the_way(spots[in.spot]);
        in.possible_spot = seeing ? doorway.get_possible_spot() : 0;
        in.spot_taken = seeing && (coordinator.is_to_panel() ? doorway.is_panel_lost(coordinator.get_panel_spot())
                                                             : doorway.is_spot_lost(coordinator.get_spot()));
        in.front_spot = seeing && floor.in_cabin ? doorway.get_front_spot(robot) : -1;
        in.aside_spot = seeing && floor.in_cabin ? find_aside_spot() : -1;
        in.exit_clear = seeing && doorway.is_exit_clear();
        in.exit_tight = seeing && doorway.is_exit_tight();
        in.door_clear = seeing && doorway.is_door_clear();
        in.waiting_taken = waiting_taken;
        in.waiting_taken.resize(floors[floor.index].waiting.size());
        in.beside_taken = beside_taken;
        in.beside_taken.resize(floors[floor.index].beside.size());
        in.goal_taken = goal_taken;
        const int panel = find_panel(seeing);
        in.panel_taken = floor.in_cabin ? panel < 0 : panel_taken;
        in.panel_free = !floor.in_cabin && panel >= 0;
        in.panel_spot = std::max(panel, 0);
        in.panel_in_the_way = is_in_the_way(panels[in.panel_spot]);
        in.facing_panel = floor.in_cabin && std::any_of(panels.begin(), panels.end(),
                                                        [this](const Pose2D& place) { return is_lined_up(place); });
        in.move_result = get_move_result(time);
        in.press_result = get_press_result();
        if (in.control != last_control)
        {
            static const char* names[] = {"nothing", "link", "arm", "person"};
            RCLCPP_INFO(this->get_logger(), "Operate the elevator by %s.", names[static_cast<int>(in.control)]);
            last_control = in.control;
        }
        const bool was_stepping_out = coordinator.get_state() == RideCoordinator::State::STEP_OUT;
        const auto out = coordinator.update(in);
        const bool stepping_out = coordinator.get_state() == RideCoordinator::State::STEP_OUT;
        if (stepping_out && !was_stepping_out)
        {
            parked = robot; // 没有出去成的话，还倒回这里
        }

        switch (out.move)
        {
            case RideCoordinator::Move::TO_WAITING:
                send_goal(turn(floors[floor.index].waiting[out.option], out.backward), move_timeout,
                          in.facing_door && stepping_out);
                break;
            case RideCoordinator::Move::TO_LOOK:
                // 已经背对着电梯的话，倒着挪过去，少转半圈
                send_goal(turn(floors[floor.index].look, out.backward), move_timeout, out.backward && in.back_to_door);
                break;
            case RideCoordinator::Move::TO_BESIDE:
                send_goal(get_beside(out.option, out.backward), move_timeout,
                          stepping_out ? in.facing_door : out.backward && in.back_to_door);
                break;
            case RideCoordinator::Move::TO_CABIN:
                send_goal(compose(floors[floor.index].elevator, get_park_pose(out.option, out.backward)), move_timeout,
                          out.backward);
                break;
            case RideCoordinator::Move::TO_DOOR_SIDE:
                send_goal(compose(floors[floor.index].elevator, face_door(spots[out.option])), move_timeout);
                break;
            case RideCoordinator::Move::BACK_IN:
                send_goal(compose(floors[floor.index].elevator, parked), move_timeout, true);
                break;
            case RideCoordinator::Move::TO_EXIT:
                send_goal(floors[floor.index].exit, move_timeout, in.facing_door);
                break;
            case RideCoordinator::Move::TO_HALL_PANEL:
                send_goal(line_up(floors[floor.index].panel, out.option == 1), move_timeout);
                break;
            case RideCoordinator::Move::TO_CABIN_PANEL:
                send_goal(line_up(compose(floors[floor.index].elevator, panels[out.option])), move_timeout,
                          out.backward);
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
        // 通信好着却没有用它，是配置里别的办法排在前面：不发要求，免得自己按着按钮，又请电梯一直等着。
        // 断了的照样发，一恢复就有效
        const bool use_link = in.control == Control::LINK || !car.connected;
        send_command(use_link ? out.command : RideCoordinator::Command());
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

    // 过了前一层，再停就是目标楼层
    bool is_arriving(double dt)
    {
        const bool feeling = ride.state == RideState::RIDING;
        ride_height = feeling && std::isfinite(ride.velocity) ? ride_height + ride.velocity * dt : 0.0;
        if (target == floor.index || floor.status != FloorState::OK)
        {
            return false;
        }
        // 电梯报告的楼层，在两层中间就会变。它说还有两层以上，就是自己算多了，比如气压计在漂
        const int reported = car.connected && car.moving ? car.floor : -1;
        if (reported >= 0 && std::abs(target - reported) > 1)
        {
            return false;
        }
        const int step = target > floor.index ? 1 : -1;
        if (feeling)
        {
            const double gap = std::fabs(floors[target].height - floors[target - step].height);
            const double left = (floors[target].height - floors[floor.index].height - ride_height) * step;
            // 前一层刚停的时候，剩下的正好是 gap，高度又有误差，所以再过去一些才算
            return left < 0.75 * gap && left > -0.5 * gap;
        }
        return reported == target; // 自己感觉不到升降，只能看电梯报告的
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
        return {pose.x, pose.y, doorway.aim_at_door(pose)};
    }

    // 从这里看，门中间在哪个方向，电梯坐标系
    double aim_at_door(const Pose2D& pose) const
    {
        return std::atan2(-pose.y, size.get_door_x() + size.hall_door - pose.x);
    }

    // 门边的位置。差不多已经在那里了，就在原地转到对着门，不用为几厘米来回挪
    Pose2D get_beside(int index, bool backward) const
    {
        const Pose2D& place = floors[floor.index].beside[index];
        const Pose2D here{robot.x, robot.y, aim_at_door(robot)};
        return turn(is_near(place, 0.25) ? compose(floors[floor.index].elevator, here) : place, backward);
    }

    // 掉过头来，背对着门
    static Pose2D turn(const Pose2D& pose, bool backward)
    {
        return {pose.x, pose.y, normalize_angle(pose.yaw + (backward ? M_PI : 0.0))};
    }

    // 第几个停车位，-1 是就在原地，车头转到朝着门
    Pose2D get_park_pose(int index, bool backward) const
    {
        if (index >= 0 && index < static_cast<int>(spots.size()))
        {
            // 倒着进来时车头正好对着门的中间，停在里面就不用再转。靠近门的位置要停正，车头歪着会挡住后上来的人
            return backward && !is_near_door(spots[index]) ? face_door(spots[index]) : spots[index];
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
            say(RideCoordinator::Prompt::RECOVERED);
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
    // in_out 是进出轿厢：倒着进，或者车头朝着门往外走
    void send_goal(const Pose2D& pose, double timeout, bool in_out = false)
    {
        const double time = this->now().seconds();
        move_goal = pose;
        move_in_out = in_out;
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
        // 倒着进、往前出用 cabin_controller，它能倒着走。在轿厢里挪动、就在原地转的也用它，往近的那边转：
        // FollowPath 要先转到对着路，终点就在脚下时路朝哪边是乱的，有时多转大半圈，从旁边的人跟前扫过去
        const Pose2D place = relative_to(floors[floor.index].elevator, pose);
        const bool nearby = is_near(pose, 0.1) || (floor.in_cabin && size.is_inside(place, 0.0));
        const std::string& controller = nearby || (enter_backward && move_in_out) ? cabin_controller : hall_controller;
        use_controller(controller);
        navigator.send_goal(goal);
        RCLCPP_INFO(this->get_logger(), "Navigate to %.2f %.2f %.2f by %s.", pose.x, pose.y, pose.yaw,
                    controller.c_str());
    }

    // 行为树里的 ControllerSelector 按它换控制器
    void use_controller(const std::string& name)
    {
        std_msgs::msg::String msg;
        msg.data = name;
        controller_pub_->publish(msg);
    }

    // 离这个位置多近，地图坐标
    bool is_near(const Pose2D& pose, double distance) const
    {
        const Pose2D place = relative_to(floors[floor.index].elevator, pose);
        return std::hypot(robot.x - place.x, robot.y - place.y) < distance;
    }

    // 去按按钮的位置。已经在那里了，只是朝向没有对准，就在原地转正，不用为几厘米来回挪
    // missed 是刚才没有按到。导航离目标 0.2 m 就算走到了，停得离按钮远，机械臂够不着，在原地再按多少次也没有用，
    // 往按钮那边挪一点。目标离得不到 0.2 m 导航不会动，所以至少指到 0.25 m 外；也不多挪，那边可能站着人
    Pose2D line_up(const Pose2D& pose, bool missed = false) const
    {
        const Pose2D here = compose(floors[floor.index].elevator, robot);
        const Pose2D stop = relative_to(floors[floor.index].elevator, pose);
        const double side = stop.y < 0.0 ? -1.0 : 1.0;     // 按钮在门的旁边，从门往这边是朝着按钮
        const double short_by = (stop.y - robot.y) * side; // 离按钮远了多少
        const double dx = stop.x - robot.x;
        if (missed && short_by > 0.03 && std::hypot(dx, short_by) < 0.4)
        {
            const double along = std::max(short_by + 0.05, std::sqrt(std::max(0.0, 0.0625 - dx * dx)));
            return compose(floors[floor.index].elevator, {stop.x, robot.y + side * along, stop.yaw});
        }
        return std::hypot(dx, short_by) < 0.2 ? Pose2D{here.x, here.y, pose.yaw} : pose;
    }

    // 已经停在轿厢里的这个位置，朝向也差不多，机械臂按得到。电梯坐标
    bool is_lined_up(const Pose2D& pose) const
    {
        return std::hypot(robot.x - pose.x, robot.y - pose.y) < 0.2 &&
               std::fabs(normalize_angle(robot.yaw - pose.yaw)) < 0.35;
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
        if (!get_pose(global_frame, base_frame, base))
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

    // ---------- 说话 ----------
    void say(RideCoordinator::Prompt prompt)
    {
        const bool help = prompt == RideCoordinator::Prompt::HELP;
        const std::string name = help ? get_help_name() : RideCoordinator::get_prompt_name(prompt);
        const Sentence sentence = texts.get(name, floors[target], last_control == Control::PERSON);
        if (sentence.text.empty())
        {
            return; // 配置里写成空的，就是不说
        }
        ElevatorPrompt msg;
        msg.header.stamp = this->now();
        msg.type = sentence.type;
        msg.floor = floors[target].name;
        msg.text = sentence.text;
        msg.detail = help ? get_help_detail() : "";
        prompt_pub_->publish(msg);
        RCLCPP_INFO(this->get_logger(), "Say: %s%s", msg.text.c_str(), msg.detail.c_str());
    }

    // 求助的话按情况分：堵着门，要先把它推开；传感器都好，只是出不去；别的
    std::string get_help_name() const
    {
        if (!floor.in_cabin && std::fabs(robot.x - size.get_door_x()) < 0.8 && std::fabs(robot.y) < 0.6)
        {
            return "help_door";
        }
        return floor.in_cabin && health.can_move ? "help_cabin" : "help";
    }

    // 给工作人员看的，念出来路过的人也听不懂
    std::string get_help_detail() const
    {
        static const std::map<std::string, std::string> names{
            {"laser", "二维激光"},     {"lidar3d", "三维激光"}, {"depth", "深度相机"},   {"camera", "相机"},
            {"back_camera", "后相机"}, {"imu", "IMU"},          {"barometer", "气压计"}, {"odom", "里程计"}};
        std::string sensors;
        for (size_t i = 0; i < health.names.size(); ++i)
        {
            if (health.states[i] != SensorHealth::OK)
            {
                const auto name = names.find(health.names[i]);
                sensors += (sensors.empty() ? "" : "、") + (name == names.end() ? health.names[i] : name->second);
            }
        }
        std::string text = sensors.empty() ? "" : "出问题的传感器：" + sensors + "。";
        if (stage == Stage::RIDE && last_control == Control::NONE)
        {
            text += "和电梯的通信断了。";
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

    // 门的状态也给楼层管理和升降检测用。持续 0.5 s 才算变了，看不到了马上说
    void publish_door(double time)
    {
        const DoorState state = is_seeing(time) ? doorway.get_door() : DoorState::UNKNOWN;
        const std::string name = state == DoorState::OPEN ? "open" : state == DoorState::CLOSED ? "closed" : "unknown";
        if (name != new_door)
        {
            new_door = name;
            new_door_time = time;
        }
        if (name != last_door && (state == DoorState::UNKNOWN || time - new_door_time >= 0.5))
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
    PromptTexts texts;
    std::vector<Pose2D> spots;         // 轿厢里可以停车的地方，电梯坐标系，车头朝门，按喜好排
    std::vector<Pose2D> panels;        // 在轿厢里用机械臂按按钮时可以停在哪里，前面的先用
    double person_margin;              // 候梯时离别人至少多远
    std::vector<std::string> controls; // 操作电梯的办法，按喜好排
    std::string global_frame;
    std::string base_frame;
    std::string odom_frame;
    double move_timeout;
    double goal_timeout;
    double help_timeout;
    int goal_retries;
    bool enter_backward;         // 等电梯时背对着门，倒着进轿厢
    std::string hall_controller; // 平时用哪个控制器
    std::string cabin_controller;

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
    bool move_in_out = false;        // 倒着进或者往前出，正对着门走
    int resends = 0;                 // 同一个目标重发了几次
    std::vector<bool> waiting_taken; // 每个候梯点有没有站着人
    std::vector<bool> beside_taken;  // 门边的每个位置有没有站着人
    bool goal_taken = false;         // 要去的地方有没有站着人
    bool panel_taken = false;        // 按钮面板前面有没有站着人

    // 输入
    FloorState floor;
    RideState ride;
    double ride_height = 0.0; // 电梯正在走的这一趟，到现在升了多少 m
    SensorHealth health;
    ElevatorCar car; // 电梯自己报告的状态
    int seen_floor = -1;
    Pose2D robot;  // 机器人在电梯坐标系里的位姿
    Pose2D parked; // 出去让人之前停在哪里，电梯坐标系
    double scan_time = -1e9;
    double around_time = -1e9;     // 上次收到三维激光那一圈的时间
    Sight back;                    // 后相机看到的
    Sight around;                  // 三维激光那一圈
    bool looking_back = false;     // 后相机开着
    double look_back_time = 0.0;   // 什么时候开的
    bool back_lost = false;        // 开了好一会儿，还是看不到身后
    double track_time = -1e9;      // 上次看轿厢里的人想不想出去的时间
    double watch_time = -1e9;      // 上次看门口的人往哪边走的时间
    double correction_time = -1e9; // 上次修正定位的时间
    double align_time = -1e9;      // 上次用激光重新对准定位的时间
    double move_time = -1e9;       // 上次自己在动的时间，转身也算
    Pose2D last_odom;              // 那时候里程计坐标系在地图里的位姿
    Pose2D last_here;              // 上一帧激光时，机器人在里程计坐标系里的位姿
    double roll_time = -1e9;       // 上次看到自己走得比 0.05 m/s 快是什么时候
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
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr around_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr back_sub_;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr look_back_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr controller_pub_;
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
