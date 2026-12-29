#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "std_msgs/msg/string.hpp"
#include "xju_interfaces/action/go_to_floor.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/scheduler_state.hpp"
#include "xju_interfaces/srv/add_task.hpp"
#include "xju_scheduler/day_scenario.hpp"
#include "xju_scheduler/lift_model.hpp"
#include "xju_scheduler/fleet_view.hpp"
#include "xju_scheduler/scheduler_config.hpp"

using namespace std::chrono_literals;
using namespace xju_scheduler;
using xju_interfaces::action::GoToFloor;
using xju_interfaces::msg::FloorState;
using xju_interfaces::msg::ScheduledTask;
using xju_interfaces::msg::SchedulerState;
using xju_interfaces::srv::AddTask;
using GoalHandle = rclcpp_action::ServerGoalHandle<GoToFloor>;

/*
    代替几台真的机器人，不用 Gazebo 就能试 task_scheduler_node，一天几分钟跑完
    ---每台机器人有动作 go_to_floor，话题 battery_state、elevator/floor_state、elevator/stage，和真的一样；
       走路、坐电梯按时间算
    ---一部电梯，人和机器人一起用。人什么时候来、来什么任务，按 seed 随机生成，任务自动交给调度
    ---时间由它发布到 /clock，speed 是比真的快多少倍。一天结束后打印做得怎么样
*/
class FleetSim: public rclcpp::Node
{
public:
    FleetSim(): Node("fleet_sim_node")
    {
        table = load_floor_table(*this);
        const LiftParams lift_params = load_lift(*this, table);
        lift = LiftModel(lift_params);
        alone = LiftModel(lift_params);
        params = load_robot(*this);
        names = this->declare_parameter("robots", std::vector<std::string>{"robot"});
        params.charger_floor = table.find(this->declare_parameter("charger_floor", table.names[0]));
        const auto chargers = get_numbers(*this, "charger_poses", {0.0, 0.0, 0.0}, 3);
        for (size_t i = 0; i < chargers.size(); i += 3)
        {
            charger_poses.push_back({chargers[i], chargers[i + 1], chargers[i + 2]});
        }
        speed = this->declare_parameter("speed", 60.0);
        DayParams day;
        day.tasks = this->declare_parameter("tasks", day.tasks);
        day.population = this->declare_parameter("population", day.population);
        start = day.start;
        finish = day.end;
        const auto seed = this->declare_parameter("seed", 1);
        Random random(static_cast<uint64_t>(seed));
        scenario = DayGenerator(day, static_cast<int>(table.names.size())).generate(random);

        clock_pub_ = this->create_publisher<rosgraph_msgs::msg::Clock>("/clock", 10);
        const auto latched = rclcpp::QoS(1).transient_local();
        for (size_t i = 0; i < names.size(); ++i)
        {
            const std::string prefix = names.size() == 1 ? "" : names[i] + "/";
            auto robot = std::make_unique<Robot>();
            robot->floor = params.charger_floor;
            robot->walk = table.get_walk(robot->floor, charger_poses[0].x, charger_poses[0].y);
            robot->pose = charger_poses[std::min(i, charger_poses.size() - 1)];
            robot->battery_pub = this->create_publisher<sensor_msgs::msg::BatteryState>(prefix + "battery_state", 5);
            robot->stage_pub = this->create_publisher<std_msgs::msg::String>(prefix + "elevator/stage", latched);
            robot->floor_pub = this->create_publisher<FloorState>(prefix + "elevator/floor_state", latched);
            publish_floor(*robot);
            Robot* self = robot.get();
            robot->server = rclcpp_action::create_server<GoToFloor>(
                this, prefix + "go_to_floor",
                [this, self](const rclcpp_action::GoalUUID&, std::shared_ptr<const GoToFloor::Goal> goal)
                {
                    const bool accept = table.find(goal->floor) >= 0 && !self->handle;
                    return accept ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                                  : rclcpp_action::GoalResponse::REJECT;
                },
                [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::REJECT; },
                [this, i](const std::shared_ptr<GoalHandle> handle) { on_goal(static_cast<int>(i), handle); });
            robots.push_back(std::move(robot));
        }
        client_ = this->create_client<AddTask>("scheduler/add_task");
        state_sub_ = this->create_subscription<SchedulerState>(
            "scheduler/state", latched, [this](const SchedulerState::ConstSharedPtr msg) { on_state(*msg); });
        // /clock 就是自己发的，所以按真的时间走
        timer_ = this->create_wall_timer(5ms, std::bind(&FleetSim::on_timer, this));
        RCLCPP_INFO(this->get_logger(), "%zu robots, %zu tasks, %zu lift passengers, %.0f times faster.", names.size(),
                    scenario.tasks.size(), scenario.people.size(), speed);
    }

private:
    enum class Step
    {
        NONE,
        TO_LIFT,
        IN_LIFT,
        TO_GOAL
    };

    struct Robot
    {
        int floor = 0;
        double walk = 20.0;
        Pose pose;
        double battery = 1.0;
        double updated = 0.0;
        Step step = Step::NONE;
        double next = LiftModel::NEVER;
        int target = 0;
        double target_walk = 0.0;
        std::shared_ptr<GoalHandle> handle;
        rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub;
        rclcpp::Publisher<std_msgs::msg::String>::SharedPtr stage_pub;
        rclcpp::Publisher<FloorState>::SharedPtr floor_pub;
        rclcpp_action::Server<GoToFloor>::SharedPtr server;
    };

    void set_stage(Robot& robot, const std::string& stage)
    {
        std_msgs::msg::String msg;
        msg.data = stage;
        robot.stage_pub->publish(msg);
    }

    void publish_floor(const Robot& robot)
    {
        FloorState msg;
        msg.index = robot.floor;
        msg.name = table.names[robot.floor];
        msg.status = FloorState::OK;
        robot.floor_pub->publish(msg);
    }

    void on_goal(int id, const std::shared_ptr<GoalHandle> handle)
    {
        Robot& robot = *robots[id];
        const auto goal = handle->get_goal();
        robot.handle = handle;
        robot.target = table.find(goal->floor);
        robot.pose = {goal->pose.x, goal->pose.y, goal->pose.yaw};
        robot.target_walk = table.get_walk(robot.target, goal->pose.x, goal->pose.y);
        update_battery(robot);
        if (robot.target == robot.floor)
        {
            robot.step = Step::TO_GOAL;
            robot.next = now + Estimator::walk_between(robot.walk, robot.target_walk);
            set_stage(robot, "GO_GOAL");
        }
        else
        {
            robot.step = Step::TO_LIFT;
            robot.next = now + robot.walk;
            set_stage(robot, "GO_WAITING");
        }
    }

    void finish_step(int id)
    {
        Robot& robot = *robots[id];
        update_battery(robot);
        robot.next = LiftModel::NEVER;
        if (robot.step == Step::TO_LIFT)
        {
            robot.step = Step::IN_LIFT;
            ++rides;
            set_stage(robot, "WAIT_CALL");
            lift.call(now, id, robot.floor, robot.target);
        }
        else if (robot.step == Step::IN_LIFT)
        {
            robot.step = Step::TO_GOAL;
            robot.floor = robot.target;
            publish_floor(robot);
            robot.next = now + robot.target_walk;
            set_stage(robot, "GO_GOAL");
        }
        else
        {
            robot.step = Step::NONE;
            robot.walk = robot.target_walk;
            auto result = std::make_shared<GoToFloor::Result>();
            result->success = true;
            const auto handle = robot.handle;
            robot.handle.reset();
            set_stage(robot, "IDLE");
            handle->succeed(result);
        }
    }

    bool is_charging(const Robot& robot) const
    {
        if (robot.step != Step::NONE || robot.floor != params.charger_floor)
        {
            return false;
        }
        return std::any_of(charger_poses.begin(), charger_poses.end(), [&robot](const Pose& pose)
                           { return std::hypot(pose.x - robot.pose.x, pose.y - robot.pose.y) < 0.2; });
    }

    void update_battery(Robot& robot)
    {
        const double seconds = now - robot.updated;
        robot.updated = now;
        if (is_charging(robot))
        {
            robot.battery = params.charge(robot.battery, seconds);
            return;
        }
        const bool moving = robot.step == Step::TO_LIFT || robot.step == Step::TO_GOAL;
        robot.battery -= (moving ? params.moving_power : params.standing_power) * seconds / HOUR / params.capacity;
        lowest = std::min(lowest, robot.battery);
    }

    void on_timer()
    {
        const auto wall = std::chrono::steady_clock::now();
        if (!client_->service_is_ready() || !started)
        {
            // 等调度起来了再开始
            last_wall = wall;
            started = client_->service_is_ready();
            now = start;
            publish_clock();
            for (auto& robot : robots)
            {
                robot->updated = now;
            }
            publish_battery();
            return;
        }
        const double target = now + speed * std::chrono::duration<double>(wall - last_wall).count();
        last_wall = wall;
        while (true)
        {
            const double person =
                next_person < scenario.people.size() ? scenario.people[next_person].time : LiftModel::NEVER;
            const double task = next_task < scenario.tasks.size() ? scenario.tasks[next_task].time : LiftModel::NEVER;
            int first = -1;
            double robot_time = LiftModel::NEVER;
            for (size_t i = 0; i < robots.size(); ++i)
            {
                if (robots[i]->next < robot_time)
                {
                    robot_time = robots[i]->next;
                    first = static_cast<int>(i);
                }
            }
            const double time = std::min({person, task, robot_time, lift.get_next()});
            run_alone(std::min(time, target));
            if (time > target)
            {
                break;
            }
            now = std::max(now, time);
            if (person <= time)
            {
                lift.add_person(scenario.people[next_person++]);
            }
            else if (lift.get_next() <= time)
            {
                double leave = 0.0;
                const int arrived = lift.process(leave);
                for (size_t i = 0; i < robots.size(); ++i)
                {
                    // 刚刚进了轿厢
                    if (robots[i]->step == Step::IN_LIFT && lift.is_riding(static_cast<int>(i)) && !riding[i])
                    {
                        riding[i] = true;
                        set_stage(*robots[i], "ENTERING");
                    }
                }
                if (arrived >= 0)
                {
                    riding[arrived] = false;
                    robots[arrived]->next = leave;
                }
            }
            else if (task <= time)
            {
                send_task(scenario.tasks[next_task++]);
            }
            else
            {
                finish_step(first);
            }
        }
        now = target;
        publish_clock();
        if (now - battery_time > 5.0)
        {
            battery_time = now;
            publish_battery();
        }
        if (now > finish && next_task >= scenario.tasks.size() && !reported &&
            (done.size() >= scenario.tasks.size() || now > finish + 4.0 * HOUR))
        {
            report();
        }
    }

    // 同一天、没有机器人的电梯，用来算机器人让人多等了多久
    void run_alone(double time)
    {
        double leave = 0.0;
        while (true)
        {
            const double person =
                alone_person < scenario.people.size() ? scenario.people[alone_person].time : LiftModel::NEVER;
            if (std::min(person, alone.get_next()) > time)
            {
                return;
            }
            if (person <= alone.get_next())
            {
                alone.add_person(scenario.people[alone_person++]);
            }
            else
            {
                alone.process(leave);
            }
        }
    }

    void publish_clock()
    {
        // 调度那边 clock_start 填 0，时刻就是今天过了多少秒
        rosgraph_msgs::msg::Clock msg;
        msg.clock = rclcpp::Time(static_cast<int64_t>(now * 1e9));
        clock_pub_->publish(msg);
    }

    void publish_battery()
    {
        for (auto& robot : robots)
        {
            update_battery(*robot);
            sensor_msgs::msg::BatteryState msg;
            msg.header.stamp = rclcpp::Time(static_cast<int64_t>(now * 1e9));
            msg.percentage = static_cast<float>(std::max(0.0, robot->battery));
            msg.voltage = 25.9f;
            msg.present = true;
            msg.power_supply_status = is_charging(*robot)
                                          ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING
                                          : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
            robot->battery_pub->publish(msg);
        }
    }

    void send_task(const Task& task)
    {
        auto request = std::make_shared<AddTask::Request>();
        request->name = task.urgency == URGENT ? "urgent" : task.urgency == NORMAL ? "delivery" : "patrol";
        request->urgency = static_cast<uint8_t>(task.urgency);
        request->from_floor = table.names[task.from];
        request->from_pose.x = static_cast<float>(table.elevators[task.from].x + task.from_walk * table.walk_speed);
        request->from_pose.y = static_cast<float>(table.elevators[task.from].y);
        request->load_time = static_cast<float>(task.load_work);
        if (task.from != task.to || task.unload_work > 0.0)
        {
            request->to_floor = table.names[task.to];
            request->to_pose.x = static_cast<float>(table.elevators[task.to].x + task.to_walk * table.walk_speed);
            request->to_pose.y = static_cast<float>(table.elevators[task.to].y);
            request->unload_time = static_cast<float>(task.unload_work);
        }
        request->due = static_cast<float>(task.due - task.time);
        client_->async_send_request(request);
    }

    void on_state(const SchedulerState& msg)
    {
        for (const auto& task : msg.tasks)
        {
            if (task.status == ScheduledTask::DONE || task.status == ScheduledTask::FAILED)
            {
                done[task.id] = task;
            }
        }
    }

    void report()
    {
        reported = true;
        std::array<int, 3> count{};
        std::array<int, 3> on_time{};
        std::array<double, 3> late{};
        for (const auto& item : done)
        {
            const ScheduledTask& task = item.second;
            const double seconds = (rclcpp::Time(task.finished) - rclcpp::Time(task.due)).seconds();
            ++count[task.urgency];
            on_time[task.urgency] += seconds <= 0.0 && task.status == ScheduledTask::DONE ? 1 : 0;
            late[task.urgency] += std::max(0.0, seconds) / 60.0;
        }
        static const std::array<const char*, 3> kinds = {"urgent", "normal", "flexible"};
        for (int k = 0; k < 3; ++k)
        {
            RCLCPP_INFO(this->get_logger(), "%s: %d tasks, %.1f%% on time, %.2f min late on average.", kinds[k],
                        count[k], 100.0 * on_time[k] / std::max(1, count[k]), late[k] / std::max(1, count[k]));
        }
        RCLCPP_INFO(this->get_logger(),
                    "%zu of %zu tasks finished, %d rides, passengers spent %.0f more minutes, lowest battery %.0f%%.",
                    done.size(), scenario.tasks.size(), rides,
                    (lift.get_people_time(now) - alone.get_people_time(now)) / 60.0, 100.0 * lowest);
        RCLCPP_INFO(this->get_logger(), "The day is over.");
    }

    FloorTable table;
    LiftModel lift;
    LiftModel alone;
    RobotParams params;
    std::vector<std::string> names;
    std::vector<Pose> charger_poses;
    std::vector<std::unique_ptr<Robot>> robots;
    std::array<bool, MAX_ROBOTS> riding{};
    DayScenario scenario;
    double speed;
    double start;
    double finish;
    double now = 0.0;
    double battery_time = 0.0;
    double lowest = 1.0;
    int rides = 0;
    bool started = false;
    bool reported = false;
    size_t next_person = 0;
    size_t alone_person = 0;
    size_t next_task = 0;
    std::map<int, ScheduledTask> done;
    std::chrono::steady_clock::time_point last_wall;

    rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub_;
    rclcpp::Client<AddTask>::SharedPtr client_;
    rclcpp::Subscription<SchedulerState>::SharedPtr state_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FleetSim>());
    rclcpp::shutdown();
    return 0;
}
