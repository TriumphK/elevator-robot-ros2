#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "ros_gz_interfaces/srv/set_entity_pose.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using SetEntityPose = ros_gz_interfaces::srv::SetEntityPose;

/*
    仿真里的乘客，用来检查机器人会不会礼让
    ---乘客 1 一开始在三楼的轿厢里，坐到一楼出来
    ---乘客 2 在二楼等电梯，电梯上行时中途停靠，他进去，到三楼先出来
    ---走路时离机器人太近就停下，等机器人让开
*/
class ElevatorPassenger: public rclcpp::Node
{
    struct Point
    {
        double x;
        double y;
    };

    // 等电梯在 floor 开门，沿 path 走过去，走到了按 press 层（-1 不按）
    struct Step
    {
        int floor;
        int press;
        std::vector<Point> path;
    };

    struct Passenger
    {
        std::string model;
        Point position;
        int floor;
        std::vector<Step> steps;
        size_t step = 0;
        size_t point = 0;
        bool started = false;
        double sent_x = 0.0;
        double sent_y = 0.0;
        double sent_z = -1.0;
    };

public:
    ElevatorPassenger(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorPassenger.");
        this->declare_parameter("world", "default");
        this->declare_parameter("floor_heights", std::vector<double>{0.0, 4.5, 8.1});
        this->declare_parameter("cabin_center", std::vector<double>{8.0, 0.0});
        this->declare_parameter("cabin_size", 1.6);
        this->declare_parameter("speed", 0.8);
        this->declare_parameter("keep_distance", 0.55);
        heights = this->get_parameter("floor_heights").as_double_array();
        cabin_center = this->get_parameter("cabin_center").as_double_array();
        cabin_size = this->get_parameter("cabin_size").as_double();
        speed = this->get_parameter("speed").as_double();
        keep_distance = this->get_parameter("keep_distance").as_double();

        // 起点和 elevator_building.yaml 里的 passengers 一致
        passengers.push_back(
            {"passenger_1", {7.7, 0.3}, 2, {{0, -1, {{7.3, 0.0}, {6.3, 0.0}, {5.2, 1.4}, {3.6, 3.9}}}}});
        passengers.push_back({"passenger_2",
                              {5.6, 2.6},
                              1,
                              {{0, 1, {}},
                               {1, 2, {{6.0, 0.2}, {7.3, 0.2}, {7.6, 0.5}}},
                               {2, -1, {{7.3, 0.1}, {6.3, 0.0}, {5.4, 1.4}, {5.4, 3.8}}}}});

        press_pub_ = this->create_publisher<std_msgs::msg::Int32>("elevator_sim/press", 10);
        state_sub_ = this->create_subscription<ros_gz_interfaces::msg::Float32Array>(
            "elevator_sim/state", 10, std::bind(&ElevatorPassenger::state_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "sim/odom", 10, std::bind(&ElevatorPassenger::odom_cb, this, std::placeholders::_1));
        pose_client_ =
            this->create_client<SetEntityPose>("/world/" + this->get_parameter("world").as_string() + "/set_pose");
        timer_ = this->create_wall_timer(50ms, std::bind(&ElevatorPassenger::on_timer, this));
    }

private:
    void state_cb(const ros_gz_interfaces::msg::Float32Array::ConstSharedPtr msg)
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
        robot = {msg->pose.pose.position.x, msg->pose.pose.position.y};
    }

    bool is_in_cabin(const Point& p) const
    {
        return std::max(std::fabs(p.x - cabin_center[0]), std::fabs(p.y - cabin_center[1])) < cabin_size / 2.0;
    }

    void on_timer()
    {
        const auto now = this->now();
        const double dt = last_time.nanoseconds() == 0 ? 0.0 : std::min(0.2, (now - last_time).seconds());
        last_time = now;
        if (!has_state || !pose_client_->service_is_ready())
        {
            return;
        }
        for (auto& passenger : passengers)
        {
            walk(passenger, dt);
            if (is_in_cabin(passenger.position))
            {
                passenger.floor = elevator_floor;
            }
            send_pose(passenger);
        }
    }

    void walk(Passenger& passenger, double dt)
    {
        if (passenger.step >= passenger.steps.size())
        {
            return;
        }
        const Step& step = passenger.steps[passenger.step];
        if (!passenger.started)
        {
            if (elevator_floor != step.floor || door < 0.95)
            {
                return;
            }
            passenger.started = true;
            passenger.point = 0;
        }
        if (passenger.point < step.path.size())
        {
            const Point& target = step.path[passenger.point];
            const double dx = target.x - passenger.position.x;
            const double dy = target.y - passenger.position.y;
            const double distance = std::hypot(dx, dy);
            const double length = std::min(distance, speed * dt);
            if (distance > 1e-6)
            {
                const Point next{passenger.position.x + dx / distance * length,
                                 passenger.position.y + dy / distance * length};
                // 朝着机器人走而且太近了，等一等
                const double gap = std::hypot(next.x - robot.x, next.y - robot.y);
                if (gap < keep_distance &&
                    gap < std::hypot(passenger.position.x - robot.x, passenger.position.y - robot.y))
                {
                    return;
                }
                passenger.position = next;
            }
            if (distance - length < 1e-3)
            {
                ++passenger.point;
            }
            return;
        }
        // 走到了，按楼层
        if (step.press >= 0)
        {
            std_msgs::msg::Int32 floor;
            floor.data = step.press;
            press_pub_->publish(floor);
        }
        RCLCPP_INFO(this->get_logger(), "%s finished step %zu.", passenger.model.c_str(), passenger.step + 1);
        ++passenger.step;
        passenger.started = false;
    }

    void send_pose(Passenger& passenger)
    {
        const double z = is_in_cabin(passenger.position) ? cabin_height : heights[passenger.floor];
        if (std::hypot(passenger.position.x - passenger.sent_x, passenger.position.y - passenger.sent_y) < 1e-3 &&
            std::fabs(z - passenger.sent_z) < 1e-3)
        {
            return;
        }
        // Gazebo 来不及处理时先不发新的，避免请求越积越多
        if (waiting > 2 && (this->now() - send_time).seconds() < 1.0)
        {
            return;
        }
        waiting = (this->now() - send_time).seconds() < 1.0 ? waiting + 1 : 1;
        send_time = this->now();
        passenger.sent_x = passenger.position.x;
        passenger.sent_y = passenger.position.y;
        passenger.sent_z = z;
        auto request = std::make_shared<SetEntityPose::Request>();
        request->entity.name = passenger.model;
        request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
        request->pose.position.x = passenger.position.x;
        request->pose.position.y = passenger.position.y;
        request->pose.position.z = z;
        request->pose.orientation.w = 1.0;
        pose_client_->async_send_request(request, [this](rclcpp::Client<SetEntityPose>::SharedFuture)
                                         { waiting = std::max(0, waiting - 1); });
    }

    std::vector<double> heights;
    std::vector<double> cabin_center;
    double cabin_size;
    double speed;
    double keep_distance;
    std::vector<Passenger> passengers;
    Point robot{0.0, 0.0};
    bool has_state = false;
    double cabin_height = 0.0;
    double door = 0.0;
    int elevator_floor = 0;
    int waiting = 0;
    rclcpp::Time last_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time send_time{0, 0, RCL_ROS_TIME};

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr press_pub_;
    rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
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
