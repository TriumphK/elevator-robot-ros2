#include <algorithm>
#include <cmath>
#include <set>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/int32.hpp"
#include "xju_interfaces/msg/elevator_prompt.hpp"
#include "xju_interfaces/srv/set_floor.hpp"

using namespace std::chrono_literals;
using ElevatorPrompt = xju_interfaces::msg::ElevatorPrompt;
using SetFloor = xju_interfaces::srv::SetFloor;

/*
    仿真里的“电梯调度员”：听到机器人的提示，过一两秒替它按电梯
    ---他只看得见电梯和机器人的真实位置，不把这些告诉机器人，除非机器人问现在是几楼
*/
class ElevatorAttendant: public rclcpp::Node
{
public:
    ElevatorAttendant(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorAttendant.");
        this->declare_parameter("floors", std::vector<std::string>{"F1", "F2", "F3", "F4", "F5"});
        this->declare_parameter("reaction_time", 2.0);
        this->declare_parameter("cabin_center", std::vector<double>{8.0, 0.0});
        this->declare_parameter("cabin_size", 1.6);
        this->declare_parameter("answer_floor", true);
        floors = this->get_parameter("floors").as_string_array();
        reaction_time = this->get_parameter("reaction_time").as_double();
        cabin_center = this->get_parameter("cabin_center").as_double_array();
        cabin_size = this->get_parameter("cabin_size").as_double();
        answer_floor = this->get_parameter("answer_floor").as_bool();

        press_pub_ = this->create_publisher<std_msgs::msg::Int32>("elevator_sim/press", 10);
        open_pub_ = this->create_publisher<std_msgs::msg::Empty>("elevator_sim/open_door", 10);
        floor_client_ = this->create_client<SetFloor>("elevator/set_floor");
        prompt_sub_ = this->create_subscription<ElevatorPrompt>(
            "elevator/prompt", 10, std::bind(&ElevatorAttendant::prompt_cb, this, std::placeholders::_1));
        state_sub_ = this->create_subscription<ros_gz_interfaces::msg::Float32Array>(
            "elevator_sim/state", 10, std::bind(&ElevatorAttendant::state_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "sim/odom", 10, std::bind(&ElevatorAttendant::odom_cb, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(200ms, std::bind(&ElevatorAttendant::on_timer, this));
    }

private:
    void prompt_cb(const ElevatorPrompt::ConstSharedPtr msg)
    {
        RCLCPP_INFO(this->get_logger(), "Robot says: %s", msg->text.c_str());
        // 只记最新的一句，过 reaction_time 再动手
        if (msg->type == ElevatorPrompt::CALL || msg->type == ElevatorPrompt::SELECT_FLOOR ||
            msg->type == ElevatorPrompt::OPEN_DOOR || msg->type == ElevatorPrompt::TELL_FLOOR)
        {
            request = *msg;
            has_request = true;
            request_time = this->now();
        }
        // 机器人在等别人先走、正在进出、问现在是几楼，都替它按住开门键
        static const std::set<uint8_t> types{ElevatorPrompt::ENTERING, ElevatorPrompt::EXITING,
                                             ElevatorPrompt::GO_FIRST, ElevatorPrompt::STEP_OUT,
                                             ElevatorPrompt::MAKE_WAY, ElevatorPrompt::TELL_FLOOR};
        holding_door = types.count(msg->type) > 0;
    }

    void state_cb(const ros_gz_interfaces::msg::Float32Array::ConstSharedPtr msg)
    {
        if (msg->data.size() >= 4)
        {
            elevator_floor = static_cast<int>(std::lround(msg->data[3]));
        }
    }

    // 机器人在轿厢里时，它的楼层就是电梯的楼层；出去以后不变
    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const auto& p = msg->pose.pose.position;
        if (std::max(std::fabs(p.x - cabin_center[0]), std::fabs(p.y - cabin_center[1])) < cabin_size / 2.0)
        {
            robot_floor = elevator_floor;
        }
    }

    void on_timer()
    {
        if (holding_door)
        {
            open_pub_->publish(std_msgs::msg::Empty());
        }
        if (!has_request || (this->now() - request_time).seconds() < reaction_time)
        {
            return;
        }
        has_request = false;
        std_msgs::msg::Int32 floor;
        switch (request.type)
        {
            case ElevatorPrompt::CALL:
                floor.data = robot_floor;
                press_pub_->publish(floor);
                RCLCPP_INFO(this->get_logger(), "Call the elevator to %s.", floors[robot_floor].c_str());
                break;
            case ElevatorPrompt::SELECT_FLOOR:
                floor.data = static_cast<int>(std::find(floors.begin(), floors.end(), request.floor) - floors.begin());
                press_pub_->publish(floor);
                RCLCPP_INFO(this->get_logger(), "Press %s.", request.floor.c_str());
                break;
            case ElevatorPrompt::OPEN_DOOR:
                open_pub_->publish(std_msgs::msg::Empty());
                RCLCPP_INFO(this->get_logger(), "Press the open button.");
                break;
            case ElevatorPrompt::TELL_FLOOR:
                tell_floor();
                break;
            default:
                break;
        }
    }

    void tell_floor()
    {
        if (!answer_floor || !floor_client_->service_is_ready())
        {
            return;
        }
        auto floor = std::make_shared<SetFloor::Request>();
        floor->floor = floors[robot_floor];
        floor_client_->async_send_request(floor, [](rclcpp::Client<SetFloor>::SharedFuture) {});
        RCLCPP_INFO(this->get_logger(), "Tell the robot it is on %s.", floor->floor.c_str());
    }

    std::vector<std::string> floors;
    double reaction_time;
    std::vector<double> cabin_center;
    double cabin_size;
    bool answer_floor;
    int elevator_floor = 0;
    int robot_floor = 0;
    bool has_request = false;
    bool holding_door = false;
    ElevatorPrompt request;
    rclcpp::Time request_time{0, 0, RCL_ROS_TIME};

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr press_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr open_pub_;
    rclcpp::Client<SetFloor>::SharedPtr floor_client_;
    rclcpp::Subscription<ElevatorPrompt>::SharedPtr prompt_sub_;
    rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr state_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ElevatorAttendant>("elevator_attendant"));
    rclcpp::shutdown();
    return 0;
}
