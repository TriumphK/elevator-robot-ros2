#include <cmath>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rmf_lift_msgs/msg/lift_request.hpp"
#include "rmf_lift_msgs/msg/lift_state.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/int32.hpp"

using namespace std::chrono_literals;
using LiftRequest = rmf_lift_msgs::msg::LiftRequest;
using LiftState = rmf_lift_msgs::msg::LiftState;

/*
    仿真里电梯那一侧的通信接口，相当于真的电梯上厂家的接口或者梯控
    ---收 LiftRequest：替机器人登记楼层；到了那一层，机器人要按住门就一直按住
    ---发 LiftState：在几楼、门、在不在动、归谁用
    ---和人一起用：别人按过的楼层不动，机器人那一层只是多登记一个
    ---机器人好几秒没有消息，就当它掉线了，放开门，不影响别人用
*/
class ElevatorServer: public rclcpp::Node
{
public:
    ElevatorServer(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorServer.");
        lift_name = this->declare_parameter("lift_name", "lift");
        floors = this->declare_parameter("floors", std::vector<std::string>{"F1", "F2", "F3", "F4", "F5"});
        heights = this->declare_parameter("floor_heights", std::vector<double>{0.0, 4.5, 8.1, 11.7, 15.3});
        session_timeout = this->declare_parameter("session_timeout", 10.0);

        // 状态和请求都经过 sensor_fault_node，可以模拟通信故障
        state_pub_ = this->create_publisher<LiftState>("sim/lift_states", 10);
        press_pub_ = this->create_publisher<std_msgs::msg::Int32>("elevator_sim/press", 10);
        open_pub_ = this->create_publisher<std_msgs::msg::Empty>("elevator_sim/open_door", 10);
        request_sub_ = this->create_subscription<LiftRequest>(
            "sim/lift_requests", 10, std::bind(&ElevatorServer::request_cb, this, std::placeholders::_1));
        elevator_sub_ = this->create_subscription<ros_gz_interfaces::msg::Float32Array>(
            "elevator_sim/state", 10, std::bind(&ElevatorServer::elevator_cb, this, std::placeholders::_1));
        timer_ = rclcpp::create_timer(this, this->get_clock(), 200ms, std::bind(&ElevatorServer::on_timer, this));
    }

private:
    int find(const std::string& name) const
    {
        for (size_t i = 0; i < floors.size(); ++i)
        {
            if (floors[i] == name)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    void elevator_cb(const ros_gz_interfaces::msg::Float32Array::ConstSharedPtr msg)
    {
        if (msg->data.size() < 5)
        {
            return;
        }
        speed = msg->data[1];
        door = msg->data[2];
        stopped = std::lround(msg->data[4]) != MOVING;
        // 运行中报告离得最近的楼层，和真的电梯的楼层显示一样
        floor = 0;
        for (size_t i = 0; i < heights.size(); ++i)
        {
            if (std::fabs(heights[i] - msg->data[0]) < std::fabs(heights[floor] - msg->data[0]))
            {
                floor = static_cast<int>(i);
            }
        }
        has_state = true;
    }

    void request_cb(const LiftRequest::ConstSharedPtr msg)
    {
        if (msg->lift_name != lift_name)
        {
            return;
        }
        if (msg->request_type == LiftRequest::REQUEST_END_SESSION)
        {
            if (msg->session_id == session)
            {
                RCLCPP_INFO(this->get_logger(), "%s does not need the elevator any more.", session.c_str());
                end_session();
            }
            return;
        }
        const int wanted = find(msg->destination_floor);
        if (wanted < 0 || (!session.empty() && session != msg->session_id))
        {
            return; // 没有这一层，或者别的机器人正在用
        }
        session = msg->session_id;
        request_time = this->now();
        holding = msg->door_state == LiftRequest::DOOR_OPEN;
        if (wanted != target)
        {
            RCLCPP_INFO(this->get_logger(), "%s wants to go to %s.", session.c_str(), msg->destination_floor.c_str());
            target = wanted;
            press();
        }
    }

    void end_session()
    {
        session.clear();
        target = -1;
        holding = false;
    }

    void press()
    {
        std_msgs::msg::Int32 msg;
        msg.data = target;
        press_pub_->publish(msg);
        press_time = this->now();
        registered = true;
    }

    void on_timer()
    {
        if (!has_state)
        {
            return;
        }
        if (!session.empty() && (this->now() - request_time).seconds() > session_timeout)
        {
            RCLCPP_WARN(this->get_logger(), "Nothing from %s, end the session.", session.c_str());
            end_session();
        }
        if (target >= 0)
        {
            if (floor == target && stopped)
            {
                registered = false;
                // 门关着也算到了：按住门就是一直按开门键
                if (holding)
                {
                    open_pub_->publish(std_msgs::msg::Empty());
                }
            }
            else if (!registered || (stopped && door <= 0.0 && (this->now() - press_time).seconds() > 5.0))
            {
                press(); // 机器人还要用，电梯却走了，或者没有登记上，再登记一次
            }
        }
        publish();
    }

    void publish()
    {
        LiftState state;
        state.lift_time = this->now();
        state.lift_name = lift_name;
        state.available_floors = floors;
        state.current_floor = floors[floor];
        state.destination_floor = target >= 0 ? floors[target] : "";
        state.door_state = door <= 0.02   ? LiftState::DOOR_CLOSED
                           : door >= 0.98 ? LiftState::DOOR_OPEN
                                          : LiftState::DOOR_MOVING;
        state.motion_state = stopped       ? LiftState::MOTION_STOPPED
                             : speed > 0.0 ? LiftState::MOTION_UP
                                           : LiftState::MOTION_DOWN;
        state.available_modes = {LiftState::MODE_HUMAN};
        state.current_mode = LiftState::MODE_HUMAN;
        state.session_id = session;
        state_pub_->publish(state);
    }

    static constexpr int MOVING = 5; // elevator_sim/state 里“在升降”的编号

    std::string lift_name;
    std::vector<std::string> floors;
    std::vector<double> heights;
    double session_timeout; // 机器人多久没有消息就不再等它
    bool has_state = false;
    double speed = 0.0;
    double door = 0.0;
    int floor = 0;
    bool stopped = true;

    std::string session;     // 现在归谁用，空的是没有机器人在用
    int target = -1;         // 机器人要去的楼层
    bool holding = false;    // 要按住门
    bool registered = false; // 已经登记，还没有到
    rclcpp::Time press_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time request_time{0, 0, RCL_ROS_TIME};

    rclcpp::Publisher<LiftState>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr press_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr open_pub_;
    rclcpp::Subscription<LiftRequest>::SharedPtr request_sub_;
    rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr elevator_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ElevatorServer>("elevator_server"));
    rclcpp::shutdown();
    return 0;
}
