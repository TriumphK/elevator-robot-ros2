#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "ros_gz_interfaces/srv/set_entity_pose.hpp"
#include "std_msgs/msg/int32.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;
using SetEntityPose = ros_gz_interfaces::srv::SetEntityPose;

/*
    仿真里的乘客，用来检查机器人会不会避让
    ---每个人怎么走写在 elevator_passengers.yaml 里，有很多个场面，用话题 elevator_sim/scene 随时更换
    ---他们和真的乘客一样：自己呼梯、选层，等门开了才走，门关着不会穿过去
    ---走路时绕开机器人，实在绕不过去就停下，等它让开
*/
class ElevatorPassenger: public rclcpp::Node
{
    struct Point
    {
        double x;
        double y;
    };

    enum class Action
    {
        WALK,  // 沿着几个点走
        CALL,  // 按厅外的呼梯键
        PRESS, // 按轿厢里的楼层键
        DOOR,  // 等电梯在某一层开门
        ROBOT, // 等机器人进了轿厢
        WAIT   // 原地等
    };

    struct Step
    {
        Action action;
        int floor = -1; // PRESS 按哪一层；DOOR 等哪一层，-1 是下一次开门
        double duration = 0.0;
        double distance = 0.0; // ROBOT 等机器人走到离轿厢中心这么近，0 是进了轿厢
        std::vector<Point> path;
    };

    struct Passenger
    {
        std::string model;
        Point position{-4.0, 0.0}; // 电梯坐标系
        int floor = 0;
        bool loop = false;
        std::vector<Step> steps;
        int side = 1; // 绕开机器人时先试哪一边，1 是左边
        size_t step = 0;
        size_t point = 0;
        double step_time = 0.0;
        bool door_closed = false; // 等“下一次开门”时，门已经关过了
        Point sent{1e9, 1e9};
        double sent_z = -1.0;
    };

public:
    ElevatorPassenger(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorPassenger.");
        floors = this->declare_parameter("floors", std::vector<std::string>{"F1", "F2", "F3", "F4", "F5"});
        heights = this->declare_parameter("floor_heights", std::vector<double>{0.0, 4.5, 8.1, 11.7, 15.3});
        elevator_pose = this->declare_parameter("elevator_pose", std::vector<double>{8.0, 0.0, 3.1416});
        cabin_size = this->declare_parameter("cabin_size", 1.6);
        speed = this->declare_parameter("speed", 0.8);
        keep_distance = this->declare_parameter("keep_distance", 0.12);
        config = YAML::LoadFile(this->declare_parameter("config_file", ""));
        const auto count = this->declare_parameter("count", 4);
        for (int i = 0; i < count; ++i)
        {
            passengers.emplace_back();
            passengers.back().model = "passenger_" + std::to_string(i + 1);
        }

        press_pub_ = this->create_publisher<std_msgs::msg::Int32>("elevator_sim/press", 10);
        people_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("elevator_sim/people", 10);
        elevator_sub_ = this->create_subscription<ros_gz_interfaces::msg::Float32Array>(
            "elevator_sim/state", 10, std::bind(&ElevatorPassenger::elevator_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "sim/odom", 10, std::bind(&ElevatorPassenger::odom_cb, this, std::placeholders::_1));
        scene_sub_ = this->create_subscription<std_msgs::msg::String>(
            "elevator_sim/scene", 10,
            [this](const std_msgs::msg::String::ConstSharedPtr msg) { set_scene(msg->data); });
        pose_client_ =
            this->create_client<SetEntityPose>("/world/" + this->declare_parameter("world", "default") + "/set_pose");
        set_scene(this->declare_parameter("scene", "everyday"));
        timer_ = this->create_wall_timer(50ms, std::bind(&ElevatorPassenger::on_timer, this));
    }

private:
    // ---------- 场面 ----------
    // text 是“场面 [出发楼层 [途经楼层 [目标楼层]]]”，后面三个替换场面里写的 from、via、to
    void set_scene(const std::string& text)
    {
        std::istringstream words(text);
        std::string scene;
        std::string from = floors.front();
        std::string via = floors[floors.size() / 2];
        std::string to = floors.back();
        words >> scene >> from >> via >> to;
        try
        {
            const auto people = config["scenes"][scene];
            if (!people)
            {
                throw std::runtime_error("no such scene");
            }
            std::vector<Passenger> next(passengers.size());
            for (size_t i = 0; i < next.size(); ++i)
            {
                next[i].model = passengers[i].model;
                next[i].position = {-4.0, 0.8 * static_cast<double>(i) - 1.2}; // 没有出场，站在楼外面
                if (i < people.size())
                {
                    load_passenger(people[i], {{"from", from}, {"via", via}, {"to", to}}, next[i]);
                }
            }
            passengers = next;
            RCLCPP_INFO(this->get_logger(), "Scene %s, %zu passengers.", text.c_str(), people.size());
        }
        catch (const std::exception& e)
        {
            RCLCPP_ERROR(this->get_logger(), "Cannot load scene %s, %s.", text.c_str(), e.what());
        }
    }

    using Names = std::vector<std::pair<std::string, std::string>>;

    int find_floor(const YAML::Node& node, const Names& names) const
    {
        std::string name = node.as<std::string>();
        for (const auto& [alias, floor] : names)
        {
            name = name == alias ? floor : name;
        }
        const auto it = std::find(floors.begin(), floors.end(), name);
        if (it == floors.end())
        {
            throw std::runtime_error("unknown floor " + name);
        }
        return static_cast<int>(it - floors.begin());
    }

    void load_passenger(const YAML::Node& node, const Names& names, Passenger& passenger) const
    {
        const auto start = node["start"];
        passenger.position = {start[0].as<double>(), start[1].as<double>()};
        // 写了楼层就在那一层，没有写就是在轿厢里，楼层跟着电梯
        passenger.floor = node["floor"] ? find_floor(node["floor"], names) : elevator_floor;
        passenger.loop = node["loop"] && node["loop"].as<bool>();
        for (const auto& item : node["steps"])
        {
            const std::string name = item.begin()->first.as<std::string>();
            const YAML::Node value = item.begin()->second;
            Step step;
            if (name == "walk")
            {
                step.action = Action::WALK;
                for (const auto& point : value)
                {
                    step.path.push_back({point[0].as<double>(), point[1].as<double>()});
                }
            }
            else if (name == "call")
            {
                step.action = Action::CALL;
            }
            else if (name == "press")
            {
                step.action = Action::PRESS;
                step.floor = find_floor(value, names);
            }
            else if (name == "door")
            {
                step.action = Action::DOOR;
                step.floor = value.as<std::string>() == "next" ? -1 : find_floor(value, names);
            }
            else if (name == "robot")
            {
                step.action = Action::ROBOT;
                step.distance = value.as<std::string>() == "true" ? 0.0 : value.as<double>();
            }
            else if (name == "wait")
            {
                step.action = Action::WAIT;
                step.duration = value.as<double>();
            }
            else
            {
                throw std::runtime_error("unknown step " + name);
            }
            passenger.steps.push_back(step);
        }
    }

    // ---------- 输入 ----------
    void elevator_cb(const ros_gz_interfaces::msg::Float32Array::ConstSharedPtr msg)
    {
        if (msg->data.size() >= 4)
        {
            cabin_height = msg->data[0];
            door = msg->data[2];
            elevator_floor = static_cast<int>(std::lround(msg->data[3]));
            has_state = true;
        }
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        // 换到电梯坐标系
        const double dx = msg->pose.pose.position.x - elevator_pose[0];
        const double dy = msg->pose.pose.position.y - elevator_pose[1];
        const double c = std::cos(elevator_pose[2]);
        const double s = std::sin(elevator_pose[2]);
        robot = {c * dx + s * dy, -s * dx + c * dy};
        robot_yaw = 2.0 * std::atan2(msg->pose.pose.orientation.z, msg->pose.pose.orientation.w) - elevator_pose[2];
        if (is_in_cabin(robot))
        {
            robot_floor = elevator_floor; // 出去以后不变
        }
    }

    bool is_in_cabin(const Point& p) const
    {
        return std::max(std::fabs(p.x), std::fabs(p.y)) < cabin_size / 2.0 + 0.02;
    }

    // ---------- 走路 ----------
    // 机器人的车体，base_link 坐标系
    static constexpr double BODY_REAR = -0.1;
    static constexpr double BODY_FRONT = 0.3;
    static constexpr double BODY_SIDE = 0.2;
    static constexpr double PERSON_RADIUS = 0.18;

    void on_timer()
    {
        const auto now = this->now();
        const double dt = last_time.nanoseconds() == 0 ? 0.0 : std::clamp((now - last_time).seconds(), 0.0, 0.2);
        last_time = now;
        if (!has_state || !pose_client_->service_is_ready())
        {
            return;
        }
        geometry_msgs::msg::PoseArray people;
        people.header.stamp = now;
        people.header.frame_id = "world";
        for (auto& passenger : passengers)
        {
            if (is_in_cabin(passenger.position))
            {
                passenger.floor = elevator_floor;
            }
            act(passenger, dt);
            const double z = is_in_cabin(passenger.position) ? cabin_height : heights[passenger.floor];
            geometry_msgs::msg::Pose pose;
            const double c = std::cos(elevator_pose[2]);
            const double s = std::sin(elevator_pose[2]);
            pose.position.x = elevator_pose[0] + c * passenger.position.x - s * passenger.position.y;
            pose.position.y = elevator_pose[1] + s * passenger.position.x + c * passenger.position.y;
            pose.position.z = z;
            pose.orientation.w = 1.0;
            people.poses.push_back(pose);
            send_pose(passenger, pose);
        }
        people_pub_->publish(people);
    }

    void act(Passenger& passenger, double dt)
    {
        if (passenger.step >= passenger.steps.size())
        {
            if (!passenger.loop || passenger.steps.empty())
            {
                return;
            }
            passenger.step = 0;
        }
        const Step& step = passenger.steps[passenger.step];
        passenger.step_time += dt;
        bool done = false;
        switch (step.action)
        {
            case Action::WALK:
                done = walk(passenger, step, dt);
                break;
            case Action::CALL:
                press(passenger.floor);
                done = true;
                break;
            case Action::PRESS:
                press(step.floor);
                done = true;
                break;
            case Action::DOOR:
                passenger.door_closed = passenger.door_closed || door < 0.05;
                done = door > 0.95 && (step.floor >= 0 ? elevator_floor == step.floor : passenger.door_closed);
                break;
            case Action::ROBOT:
                done = step.distance > 0.0 ? robot_floor == passenger.floor && door > 0.95 && robot.x < step.distance
                                           : is_in_cabin(robot);
                break;
            case Action::WAIT:
                done = passenger.step_time >= step.duration;
                break;
        }
        if (done)
        {
            ++passenger.step;
            passenger.point = 0;
            passenger.step_time = 0.0;
            passenger.door_closed = false;
        }
    }

    void press(int floor)
    {
        std_msgs::msg::Int32 msg;
        msg.data = floor;
        press_pub_->publish(msg);
    }

    // 走完了返回 true
    bool walk(Passenger& passenger, const Step& step, double dt)
    {
        if (passenger.point >= step.path.size())
        {
            return true;
        }
        const Point& target = step.path[passenger.point];
        const Point& position = passenger.position;
        const double dx = target.x - position.x;
        const double dy = target.y - position.y;
        const double distance = std::hypot(dx, dy);
        const double length = std::min(distance, speed * dt);
        if (distance > 1e-6)
        {
            Point next{position.x + dx / distance * length, position.y + dy / distance * length};
            // 要过门的时候，电梯不在这一层或者门没有开好，就等着
            const double door_x = cabin_size / 2.0;
            const bool crossing = (position.x < door_x + 0.35) != (target.x < door_x + 0.35) &&
                                  next.x > door_x - 0.35 && next.x < door_x + 0.7;
            if (crossing && (door < 0.9 || elevator_floor != passenger.floor) &&
                !(position.x > door_x - 0.1 && position.x < door_x + 0.4))
            {
                return false;
            }
            if (passenger.floor == robot_floor && !avoid_robot(passenger, std::atan2(dy, dx), length, next))
            {
                return false;
            }
            passenger.position = next;
        }
        // 机器人挡在要去的点上时，走到旁边就算到了。最后一个点要站得近一些
        const double close = passenger.point + 1 < step.path.size() ? 0.35 : 0.15;
        const bool nearby = distance < close && get_gap(target) < keep_distance;
        if (distance - length < 1e-3 || nearby)
        {
            ++passenger.point;
        }
        return passenger.point >= step.path.size();
    }

    // 离机器人的车体多远
    double get_gap(const Point& p) const
    {
        const double dx = p.x - robot.x;
        const double dy = p.y - robot.y;
        const double c = std::cos(robot_yaw);
        const double s = std::sin(robot_yaw);
        const double x = c * dx + s * dy;
        const double y = -s * dx + c * dy;
        return std::hypot(std::max({BODY_REAR - x, 0.0, x - BODY_FRONT}), std::max(std::fabs(y) - BODY_SIDE, 0.0)) -
               PERSON_RADIUS;
    }

    // 能走的地方：轿厢里、门中间、大厅
    bool is_walkable(const Point& p) const
    {
        const double inside = cabin_size / 2.0 - PERSON_RADIUS;
        if (p.x < inside)
        {
            return p.x > -inside && std::fabs(p.y) < inside;
        }
        return p.x > cabin_size / 2.0 + 0.5 || std::fabs(p.y) < 0.27;
    }

    // 直着走离机器人太近，或者会从门框里穿过去的话，往旁边偏一点，偏多少都不行就返回 false。next 是下一步的位置
    bool avoid_robot(Passenger& passenger, double heading, double length, Point& next)
    {
        const double gap = get_gap(passenger.position);
        const auto is_ok = [&](const Point& p)
        { return is_walkable(p) && (get_gap(p) >= keep_distance || get_gap(p) > gap + 1e-4); };
        if (is_ok(next))
        {
            return true;
        }
        for (const int side : {passenger.side, -passenger.side})
        {
            for (double turn = 0.35; turn < 1.8; turn += 0.35)
            {
                const double angle = heading + side * turn;
                const Point p{passenger.position.x + length * std::cos(angle),
                              passenger.position.y + length * std::sin(angle)};
                if (is_ok(p))
                {
                    passenger.side = side;
                    next = p;
                    return true;
                }
            }
        }
        return false;
    }

    void send_pose(Passenger& passenger, const geometry_msgs::msg::Pose& pose)
    {
        if (std::hypot(pose.position.x - passenger.sent.x, pose.position.y - passenger.sent.y) < 1e-3 &&
            std::fabs(pose.position.z - passenger.sent_z) < 1e-3)
        {
            return;
        }
        // Gazebo 来不及处理时先不发新的，避免请求越积越多
        const double since = (this->now() - send_time).seconds();
        if (waiting > 2 * static_cast<int>(passengers.size()) && since < 1.0)
        {
            return;
        }
        waiting = since < 1.0 ? waiting + 1 : 1;
        send_time = this->now();
        passenger.sent = {pose.position.x, pose.position.y};
        passenger.sent_z = pose.position.z;
        auto request = std::make_shared<SetEntityPose::Request>();
        request->entity.name = passenger.model;
        request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
        request->pose = pose;
        pose_client_->async_send_request(
            request, [this](rclcpp::Client<SetEntityPose>::SharedFuture) { waiting = std::max(0, waiting - 1); });
    }

    std::vector<std::string> floors;
    std::vector<double> heights;
    std::vector<double> elevator_pose;
    double cabin_size;
    double speed;
    double keep_distance; // 和机器人的车体至少隔多远
    YAML::Node config;
    std::vector<Passenger> passengers;
    Point robot{5.0, 5.0}; // 电梯坐标系
    double robot_yaw = 0.0;
    int robot_floor = 0;
    bool has_state = false;
    double cabin_height = 0.0;
    double door = 0.0;
    int elevator_floor = 0;
    int waiting = 0;
    rclcpp::Time last_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time send_time{0, 0, RCL_ROS_TIME};

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr press_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr people_pub_;
    rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr elevator_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr scene_sub_;
    rclcpp::Client<SetEntityPose>::SharedPtr pose_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ElevatorPassenger>("elevator_passenger"));
    rclcpp::shutdown();
    return 0;
}
