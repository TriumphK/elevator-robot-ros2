#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iterator>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "ament_index_cpp/get_package_share_directory.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "xju_interfaces/action/go_to_floor.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/scheduler_state.hpp"
#include "xju_interfaces/srv/add_task.hpp"
#include "xju_interfaces/srv/cancel_task.hpp"
#include "xju_pnc/goal_tracker.hpp"
#include "xju_scheduler/fleet_scheduler.hpp"
#include "xju_scheduler/policy_net.hpp"
#include "xju_scheduler/rule_policy.hpp"
#include "xju_scheduler/scheduler_config.hpp"

using namespace std::chrono_literals;
using namespace xju_scheduler;
using std_srvs::srv::Trigger;
using xju_interfaces::action::GoToFloor;
using xju_interfaces::msg::FloorState;
using xju_interfaces::msg::ScheduledRobot;
using xju_interfaces::msg::ScheduledTask;
using xju_interfaces::msg::SchedulerState;
using xju_interfaces::srv::AddTask;
using xju_interfaces::srv::CancelTask;

/*
    给几台机器人派活、安排充电
    ---收任务：服务 scheduler/add_task；取消：scheduler/cancel_task；进度和电量：话题 scheduler/state
    ---每台机器人要有动作 go_to_floor 和话题 elevator/floor_state（都由 xju_elevator 提供），还有话题 battery_state
    ---派活的办法由参数 policy 选：rule 是规则，net 是训练出来的网络。电量底线两种都一样，越不过去
*/
class TaskScheduler: public rclcpp::Node
{
public:
    TaskScheduler(): Node("task_scheduler_node")
    {
        table = load_floor_table(*this);
        const LiftParams lift = load_lift(*this, table);
        RobotParams robot_params = load_robot(*this);
        const auto names = this->declare_parameter("robots", std::vector<std::string>{"robot"});
        if (names.empty() || names.size() > static_cast<size_t>(MAX_ROBOTS))
        {
            throw std::runtime_error("Parameter robots must have 1 to " + std::to_string(MAX_ROBOTS) + " names.");
        }
        const std::string charger_floor = this->declare_parameter("charger_floor", table.names[0]);
        robot_params.charger_floor = table.find(charger_floor);
        if (robot_params.charger_floor < 0)
        {
            throw std::runtime_error("Unknown charger_floor " + charger_floor + ".");
        }
        const auto chargers = get_numbers(*this, "charger_poses", {0.0, 0.0, 0.0}, 3);
        for (size_t i = 0; i < chargers.size(); i += 3)
        {
            charger_poses.push_back({chargers[i], chargers[i + 1], chargers[i + 2]});
        }
        const auto parking = get_numbers(*this, "parking_pose", {0.0, 0.0, 0.0}, 3);
        parking_pose = {parking[0], parking[1], parking[2]};
        robot_params.robots = static_cast<int>(names.size());
        robot_params.chargers = static_cast<int>(charger_poses.size());
        robot_params.charger_walk = table.get_walk(robot_params.charger_floor, charger_poses[0].x, charger_poses[0].y);

        load_time = this->declare_parameter("load_time", 30.0);
        unload_time = this->declare_parameter("unload_time", 40.0);
        due = get_numbers(*this, "due", {600.0, 1800.0, 10800.0}, 3);
        clock_start = this->declare_parameter("clock_start", -1.0);
        midnight = get_midnight();
        profile_file = this->declare_parameter("profile_file", std::string());
        battery_timeout = this->declare_parameter("battery_timeout", 30.0);
        scheduler = std::make_unique<FleetScheduler>(lift, robot_params, load_profile(*this, profile_file), names,
                                                     make_policy(static_cast<int>(names.size())));

        const auto latched = rclcpp::QoS(1).transient_local();
        for (size_t i = 0; i < names.size(); ++i)
        {
            // 只有一台时，话题和动作不带名字，正好接上 xju_elevator
            const std::string prefix = names.size() == 1 ? "" : names[i] + "/";
            auto link = std::make_unique<Link>(this, prefix + "go_to_floor");
            Link* robot = link.get();
            link->battery_sub = this->create_subscription<sensor_msgs::msg::BatteryState>(
                prefix + "battery_state", 5,
                [this, robot](const sensor_msgs::msg::BatteryState::ConstSharedPtr msg)
                {
                    if (std::isfinite(msg->percentage))
                    {
                        robot->battery = msg->percentage;
                        robot->battery_time = this->now().seconds();
                    }
                });
            link->floor_sub = this->create_subscription<FloorState>(prefix + "elevator/floor_state", latched,
                                                                    [this, robot](const FloorState::ConstSharedPtr msg)
                                                                    {
                                                                        if (msg->status == FloorState::OK)
                                                                        {
                                                                            robot->floor = table.find(msg->name);
                                                                        }
                                                                    });
            link->stage_sub = this->create_subscription<std_msgs::msg::String>(
                prefix + "elevator/stage", latched,
                [this, robot](const std_msgs::msg::String::ConstSharedPtr msg) { on_stage(*robot, msg->data); });
            links.push_back(std::move(link));
        }
        state_pub_ = this->create_publisher<SchedulerState>("scheduler/state", latched);
        add_service_ = this->create_service<AddTask>(
            "scheduler/add_task", [this](const AddTask::Request::SharedPtr request,
                                         AddTask::Response::SharedPtr response) { on_add_task(*request, *response); });
        cancel_service_ = this->create_service<CancelTask>(
            "scheduler/cancel_task",
            [this](const CancelTask::Request::SharedPtr request, CancelTask::Response::SharedPtr response)
            {
                response->success = scheduler->cancel_task(request->id);
                response->message = response->success ? "" : "unknown, or already started";
            });
        resume_service_ = this->create_service<Trigger>(
            "scheduler/resume",
            [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr response)
            {
                for (auto& robot : links)
                {
                    robot->broken = false;
                }
                response->success = true;
            });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 200ms, std::bind(&TaskScheduler::on_timer, this));
        state_timer_ =
            rclcpp::create_timer(this, this->get_clock(), 1s, std::bind(&TaskScheduler::publish_state, this));
        RCLCPP_INFO(this->get_logger(), "Schedule %zu robots on %zu floors with policy %s.", names.size(),
                    table.names.size(), policy_name.c_str());
    }

private:
    // 一件事分几步走
    enum class Phase
    {
        NONE,
        TO_PICKUP,
        LOADING,
        TO_DROP,
        UNLOADING,
        TO_CHARGER,
        LEAVING
    };

    struct Link
    {
        Link(rclcpp::Node* node, const std::string& action): go(node, action)
        {
        }

        xju_pnc::GoalTracker<GoToFloor> go;
        Phase phase = Phase::NONE;
        GoToFloor::Goal goal;
        int tries = 0;
        double until = 0.0; // 装卸到什么时候，或者什么时候再试一次
        bool retrying = false;
        double battery = 1.0;
        double battery_time = -1e9; // 上次收到电量的时间
        bool broken = false;        // 试了几次都走不了，等人处理
        int floor = -1;             // 它自己说在哪一层
        std::string stage;
        double call_time = -1.0; // 什么时候开始等电梯
        double call_day_time = 0.0;
        rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub;
        rclcpp::Subscription<FloorState>::SharedPtr floor_sub;
        rclcpp::Subscription<std_msgs::msg::String>::SharedPtr stage_sub;
    };

    struct Place
    {
        GoToFloor::Goal from;
        GoToFloor::Goal to;
        bool single = false; // 只在一个地方干活
    };

    FleetScheduler::Policy make_policy(int robots)
    {
        policy_name = this->declare_parameter("policy", std::string("rule"));
        std::string file = this->declare_parameter("policy_file", std::string("policy.txt"));
        if (policy_name == "net" && robots > PolicyNet::TRAINED_ROBOTS)
        {
            RCLCPP_ERROR(this->get_logger(), "The network is trained for up to %d robots, use the rules instead.",
                         PolicyNet::TRAINED_ROBOTS);
        }
        else if (policy_name == "net")
        {
            if (!file.empty() && file[0] != '/')
            {
                file = ament_index_cpp::get_package_share_directory("xju_scheduler") + "/config/" + file;
            }
            auto net = std::make_shared<PolicyNet>();
            if (net->load(file))
            {
                return [net](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
                { return net->select(view, items, estimator); };
            }
            RCLCPP_ERROR(this->get_logger(), "Can not load %s, use the rules instead.", file.c_str());
        }
        else if (policy_name != "rule")
        {
            RCLCPP_ERROR(this->get_logger(), "Unknown policy %s, use the rules instead.", policy_name.c_str());
        }
        policy_name = "rule";
        const RulePolicy rule(RuleParams(), DayParams().weight);
        return [rule](const FleetView& view, const std::vector<Candidate>& items, const Estimator& estimator)
        { return rule.select(view, items, estimator); };
    }

    // 从启动那天的零点算起，过了多少秒。过了半夜接着往上加，不回到 0
    double get_day_time()
    {
        return this->now().seconds() - midnight;
    }

    // 启动那天的零点。clock_start 不小于 0 时，把时刻 0 当作那一天的几点，仿真用
    double get_midnight()
    {
        if (clock_start >= 0.0)
        {
            return -clock_start * HOUR;
        }
        const std::time_t seconds = std::time(nullptr);
        std::tm local{};
        localtime_r(&seconds, &local);
        return this->now().seconds() - (local.tm_hour * HOUR + local.tm_min * 60.0 + local.tm_sec);
    }

    void on_stage(Link& robot, const std::string& stage)
    {
        const double now = this->now().seconds();
        if (stage == "WAIT_CALL" && robot.stage != stage && robot.call_time < 0.0)
        {
            robot.call_time = now;
            robot.call_day_time = get_day_time();
        }
        else if (stage == "ENTERING" && robot.call_time >= 0.0)
        {
            scheduler->add_wait(robot.call_day_time, now - robot.call_time);
            robot.call_time = -1.0;
            // 每坐一趟就存一次，突然断电也不会丢
            if (!profile_file.empty())
            {
                save_profile(scheduler->get_profile(), profile_file);
            }
        }
        else if (stage == "IDLE" || stage == "GO_GOAL")
        {
            robot.call_time = -1.0;
        }
        robot.stage = stage;
    }

    void on_add_task(const AddTask::Request& request, AddTask::Response& response)
    {
        TaskView view;
        Place place;
        place.single = request.to_floor.empty();
        view.urgency = request.urgency;
        view.from = table.find(request.from_floor);
        view.to = place.single ? view.from : table.find(request.to_floor);
        response.success = false;
        response.id = -1;
        if (view.from < 0 || view.to < 0 || request.urgency > ScheduledTask::FLEXIBLE)
        {
            response.message = view.from < 0 || view.to < 0 ? "unknown floor" : "unknown urgency";
            RCLCPP_WARN(this->get_logger(), "Refuse task %s, %s.", request.name.c_str(), response.message.c_str());
            return;
        }
        place.from.floor = request.from_floor;
        place.from.use_pose = true;
        place.from.pose = request.from_pose;
        place.to.floor = place.single ? request.from_floor : request.to_floor;
        place.to.use_pose = true;
        place.to.pose = place.single ? request.from_pose : request.to_pose;
        view.from_walk = table.get_walk(view.from, place.from.pose.x, place.from.pose.y);
        view.to_walk = table.get_walk(view.to, place.to.pose.x, place.to.pose.y);
        view.load_work = request.load_time > 0.0f ? request.load_time : load_time;
        view.unload_work = place.single ? 0.0 : request.unload_time > 0.0f ? request.unload_time : unload_time;
        const double time = get_day_time();
        view.due = time + (request.due > 0.0f ? request.due : due[request.urgency]);
        response.id = scheduler->add_task(time, request.name, view);
        response.success = true;
        places[response.id] = place;
        RCLCPP_INFO(this->get_logger(), "Task %d %s: %s to %s, %.0f min.", response.id, request.name.c_str(),
                    place.from.floor.c_str(), place.to.floor.c_str(), (view.due - time) / 60.0);
    }

    void on_timer()
    {
        const double now = this->now().seconds();
        const double time = get_day_time();
        for (int i = 0; i < static_cast<int>(links.size()); ++i)
        {
            follow(i, now, time);
            check_online(i, now, time);
        }
        FleetScheduler::Order order;
        while (scheduler->update(time, order))
        {
            start(order);
        }
    }

    // 电量一直有、知道在哪一层、动作准备好了，才给它派活
    void check_online(int id, double now, double time)
    {
        Link& robot = *links[id];
        const bool offline = scheduler->get_robots()[id].state == FleetScheduler::State::OFFLINE;
        const bool alive = now - robot.battery_time < battery_timeout && robot.go.is_ready();
        if (alive && robot.floor >= 0 && !robot.broken)
        {
            if (offline)
            {
                scheduler->set_place(id, robot.floor, 15.0);
                RCLCPP_INFO(this->get_logger(), "%s is ready at %s, battery %.0f%%.", get_name(id),
                            table.names[robot.floor].c_str(), 100.0 * robot.battery);
            }
            scheduler->set_battery(id, time, robot.battery);
        }
        else if (!offline && robot.phase == Phase::NONE)
        {
            RCLCPP_WARN(this->get_logger(), "%s has no battery state or no go_to_floor, stop giving it tasks.",
                        get_name(id));
            scheduler->set_offline(id);
        }
    }

    const char* get_name(int id) const
    {
        return scheduler->get_robots()[id].name.c_str();
    }

    void start(const FleetScheduler::Order& order)
    {
        Link& robot = *links[order.robot];
        robot.tries = 0;
        if (order.kind == FleetScheduler::Order::Kind::DO_TASK)
        {
            RCLCPP_INFO(this->get_logger(), "%s: do task %d %s.", get_name(order.robot), order.task,
                        scheduler->get_tasks().at(order.task).name.c_str());
            robot.goal = places[order.task].from;
            robot.phase = Phase::TO_PICKUP;
        }
        else
        {
            const bool charge = order.kind == FleetScheduler::Order::Kind::GO_CHARGE;
            const Pose& pose = charge ? charger_poses[order.charger] : parking_pose;
            RCLCPP_INFO(this->get_logger(), "%s: %s, battery %.0f%%.", get_name(order.robot),
                        charge ? "go to charge" : "leave the charger",
                        100.0 * scheduler->get_robots()[order.robot].battery);
            robot.goal.floor = table.names[scheduler->get_robots()[order.robot].floor];
            robot.goal.use_pose = true;
            robot.goal.pose.x = static_cast<float>(pose.x);
            robot.goal.pose.y = static_cast<float>(pose.y);
            robot.goal.pose.yaw = static_cast<float>(pose.yaw);
            robot.phase = charge ? Phase::TO_CHARGER : Phase::LEAVING;
        }
        robot.go.send_goal(robot.goal);
    }

    // 盯着一台机器人把手头的事一步一步做完
    void follow(int id, double now, double time)
    {
        Link& robot = *links[id];
        if (robot.phase == Phase::NONE)
        {
            return;
        }
        if (robot.phase == Phase::LOADING || robot.phase == Phase::UNLOADING)
        {
            if (now < robot.until)
            {
                return;
            }
            const int task = scheduler->get_robots()[id].task;
            if (robot.phase == Phase::LOADING && !places[task].single)
            {
                robot.goal = places[task].to;
                robot.phase = Phase::TO_DROP;
                robot.tries = 0;
                robot.go.send_goal(robot.goal);
                return;
            }
            const auto& view = scheduler->get_tasks().at(task).view;
            RCLCPP_INFO(this->get_logger(), "%s: task %d is done, %s.", get_name(id), task,
                        time <= view.due ? "on time" : "late");
            robot.phase = Phase::NONE;
            scheduler->finish_task(id, time);
            return;
        }
        if (robot.retrying)
        {
            if (now >= robot.until)
            {
                robot.retrying = false;
                robot.go.send_goal(robot.goal);
            }
            return;
        }
        const auto status = robot.go.get_status();
        if (status == xju_pnc::GoalStatus::ACTIVE)
        {
            return;
        }
        if (status != xju_pnc::GoalStatus::SUCCEEDED)
        {
            on_failure(id, now, time);
            return;
        }
        robot.tries = 0;
        const int task = scheduler->get_robots()[id].task;
        switch (robot.phase)
        {
            case Phase::TO_PICKUP:
                robot.phase = Phase::LOADING;
                robot.until = now + scheduler->get_tasks().at(task).view.load_work;
                break;
            case Phase::TO_DROP:
                robot.phase = Phase::UNLOADING;
                robot.until = now + scheduler->get_tasks().at(task).view.unload_work;
                break;
            case Phase::TO_CHARGER:
                robot.phase = Phase::NONE;
                scheduler->arrive_charger(id, time);
                break;
            default:
                robot.phase = Phase::NONE;
                scheduler->set_idle(id, time);
                break;
        }
    }

    // 走不过去：隔 5 s 再试，三次都不行就停用它，手头的任务还没取到东西的话交给别人
    void on_failure(int id, double now, double time)
    {
        Link& robot = *links[id];
        if (++robot.tries < 3)
        {
            robot.retrying = true;
            robot.until = now + 5.0;
            return;
        }
        RCLCPP_ERROR(this->get_logger(), "%s can not get to %s, please check it and call scheduler/resume.",
                     get_name(id), robot.goal.floor.c_str());
        scheduler->fail_task(id, time, robot.phase == Phase::TO_DROP);
        scheduler->set_offline(id);
        robot.phase = Phase::NONE;
        robot.broken = true;
    }

    builtin_interfaces::msg::Time to_stamp(double day_time)
    {
        // 今天的几点几分换成 ROS 时间
        return this->now() + rclcpp::Duration::from_seconds(day_time - get_day_time());
    }

    void publish_state()
    {
        SchedulerState msg;
        msg.header.stamp = this->now();
        msg.policy = policy_name;
        msg.lift_wait = static_cast<float>(scheduler->get_profile().get(get_day_time()) * scheduler->get_wait_ratio());
        const auto& robots = scheduler->get_robots();
        for (size_t i = 0; i < robots.size(); ++i)
        {
            ScheduledRobot robot;
            robot.name = robots[i].name;
            robot.status = static_cast<uint8_t>(robots[i].state);
            robot.floor = table.names[robots[i].floor];
            robot.battery = static_cast<float>(robots[i].battery);
            robot.task = robots[i].task;
            robot.stage = links[i]->phase == Phase::LOADING     ? "LOADING"
                          : links[i]->phase == Phase::UNLOADING ? "UNLOADING"
                                                                : links[i]->stage;
            msg.robots.push_back(robot);
        }
        std::vector<int> recent = scheduler->get_finished();
        recent.resize(std::min<size_t>(recent.size(), 20));
        const auto& tasks = scheduler->get_tasks();
        for (auto it = tasks.rbegin(); it != tasks.rend(); ++it)
        {
            const FleetScheduler::Task& item = it->second;
            const bool over =
                item.status == FleetScheduler::TaskStatus::DONE || item.status == FleetScheduler::TaskStatus::FAILED;
            if (over && std::find(recent.begin(), recent.end(), it->first) == recent.end())
            {
                continue;
            }
            ScheduledTask task;
            task.id = it->first;
            task.name = item.name;
            task.urgency = static_cast<uint8_t>(item.view.urgency);
            task.status = static_cast<uint8_t>(item.status);
            task.from_floor = table.names[item.view.from];
            task.to_floor = table.names[item.view.to];
            task.robot = item.robot >= 0 ? robots[item.robot].name : "";
            task.created = to_stamp(item.view.time);
            task.due = to_stamp(item.view.due);
            if (over)
            {
                task.finished = to_stamp(item.finish_time);
            }
            msg.tasks.push_back(task);
        }
        state_pub_->publish(msg);
        scheduler->forget(200);
        for (auto it = places.begin(); it != places.end();)
        {
            it = tasks.count(it->first) > 0 ? std::next(it) : places.erase(it);
        }
    }

    FloorTable table;
    std::vector<Pose> charger_poses;
    Pose parking_pose;
    double load_time;
    double unload_time;
    std::vector<double> due;
    double clock_start;
    double midnight = 0.0;
    double battery_timeout;
    std::string profile_file;
    std::string policy_name;
    std::unique_ptr<FleetScheduler> scheduler;
    std::vector<std::unique_ptr<Link>> links;
    std::map<int, Place> places;

    rclcpp::Publisher<SchedulerState>::SharedPtr state_pub_;
    rclcpp::Service<AddTask>::SharedPtr add_service_;
    rclcpp::Service<CancelTask>::SharedPtr cancel_service_;
    rclcpp::Service<Trigger>::SharedPtr resume_service_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr state_timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TaskScheduler>());
    rclcpp::shutdown();
    return 0;
}
