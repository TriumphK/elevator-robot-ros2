#include <algorithm>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rmf_lift_msgs/msg/lift_request.hpp"
#include "rmf_lift_msgs/msg/lift_state.hpp"
#include "xju_elevator/link_monitor.hpp"
#include "xju_interfaces/msg/elevator_car.hpp"
#include "xju_interfaces/msg/elevator_command.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using ElevatorCar = xju_interfaces::msg::ElevatorCar;
using ElevatorCommand = xju_interfaces::msg::ElevatorCommand;
using LiftRequest = rmf_lift_msgs::msg::LiftRequest;
using LiftState = rmf_lift_msgs::msg::LiftState;

/*
    和电梯通信：机器人自己呼梯、选层、按住门，并且读取电梯报告的楼层和门
    ---消息用 Open-RMF 的 LiftRequest、LiftState，真的电梯由厂家的接口或者梯控的适配程序转换成这两种消息
    ---一直检查通信是不是正常，断了就告诉别的节点，改用机器人自己的传感器
    ---只登记自己要去的楼层，不取消别人按的
*/
class ElevatorLink: public rclcpp::Node
{
public:
    ElevatorLink(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ElevatorLink.");
        lift_name = this->declare_parameter("lift_name", "lift");
        session = this->declare_parameter("session_id", "xju");
        for (const auto& floor : this->declare_parameter("floors", std::vector<std::string>{}))
        {
            floors.push_back(floor);
            // 电梯那边的叫法可能不一样，比如 F1 叫 1、B1 叫 -1
            lift_floors.push_back(this->declare_parameter(floor + ".lift_floor", floor));
        }
        LinkMonitor::Params params;
        params.timeout = this->declare_parameter("link_timeout", params.timeout);
        params.recover_time = this->declare_parameter("link_recover_time", params.recover_time);
        params.resend_period = this->declare_parameter("link_resend_period", params.resend_period);
        link = LinkMonitor(session, params);

        const auto latched = rclcpp::QoS(1).transient_local();
        request_pub_ = this->create_publisher<LiftRequest>("lift_requests", 10);
        car_pub_ = this->create_publisher<ElevatorCar>("elevator/car_state", latched);
        state_sub_ = this->create_subscription<LiftState>(
            "lift_states", 10, std::bind(&ElevatorLink::state_cb, this, std::placeholders::_1));
        command_sub_ = this->create_subscription<ElevatorCommand>(
            "elevator/command", latched, std::bind(&ElevatorLink::command_cb, this, std::placeholders::_1));
        timer_ = rclcpp::create_timer(this, this->get_clock(), 100ms, std::bind(&ElevatorLink::on_timer, this));
    }

private:
    double get_time() const
    {
        return this->now().seconds();
    }

    // 电梯那边的楼层名对应第几层，没有返回 -1
    int find_floor(const std::string& lift_floor) const
    {
        const auto it = std::find(lift_floors.begin(), lift_floors.end(), lift_floor);
        return it == lift_floors.end() ? -1 : static_cast<int>(it - lift_floors.begin());
    }

    void state_cb(const LiftState::ConstSharedPtr msg)
    {
        if (msg->lift_name != lift_name)
        {
            return; // 楼里别的电梯
        }
        state = *msg;
        LinkMonitor::Report report;
        report.stamp = rclcpp::Time(msg->lift_time).seconds();
        report.destination = msg->destination_floor;
        report.session = msg->session_id;
        report.refusal = get_refusal(msg->current_mode);
        link.add_report(get_time(), report);
        publish();
    }

    // 电梯现在能不能给机器人用
    static std::string get_refusal(uint8_t mode)
    {
        switch (mode)
        {
            case LiftState::MODE_FIRE:
                return "the elevator is in fire mode";
            case LiftState::MODE_OFFLINE:
                return "the elevator is offline";
            case LiftState::MODE_EMERGENCY:
                return "the elevator is in emergency mode";
            default:
                return "";
        }
    }

    void command_cb(const ElevatorCommand::ConstSharedPtr msg)
    {
        LinkMonitor::Wish wish;
        const auto it = std::find(floors.begin(), floors.end(), msg->floor);
        if (msg->active && it != floors.end())
        {
            wish.active = true;
            wish.floor = lift_floors[it - floors.begin()];
            wish.hold_door = msg->hold_door;
        }
        link.set_wish(wish);
        send();
    }

    void on_timer()
    {
        send();
        publish();
    }

    void send()
    {
        const auto what = link.update(get_time());
        if (what == LinkMonitor::Send::NONE)
        {
            return;
        }
        LiftRequest request;
        request.lift_name = lift_name;
        request.request_time = this->now();
        request.session_id = session;
        // 和人一起用：不独占电梯，门按正常的时间关，要按住时另外说
        request.request_type =
            what == LinkMonitor::Send::REQUEST ? LiftRequest::REQUEST_HUMAN_MODE : LiftRequest::REQUEST_END_SESSION;
        request.destination_floor = link.get_wish().active ? link.get_wish().floor : state.current_floor;
        request.door_state = link.get_wish().hold_door ? LiftRequest::DOOR_OPEN : LiftRequest::DOOR_CLOSED;
        request_pub_->publish(request);
    }

    void publish()
    {
        const double time = get_time();
        ElevatorCar car;
        car.header.stamp = this->now();
        car.connected = link.is_connected(time);
        car.floor = find_floor(state.current_floor);
        car.name = car.floor >= 0 ? floors[car.floor] : "";
        const int destination = find_floor(link.get_destination(time));
        car.destination = destination >= 0 ? floors[destination] : "";
        car.door = state.door_state == LiftState::DOOR_OPEN     ? ElevatorCar::DOOR_OPEN
                   : state.door_state == LiftState::DOOR_MOVING ? ElevatorCar::DOOR_MOVING
                                                                : ElevatorCar::DOOR_CLOSED;
        car.moving = state.motion_state != LiftState::MOTION_STOPPED;
        if (!car.connected)
        {
            car.floor = -1;
            car.name.clear();
            car.door = ElevatorCar::DOOR_UNKNOWN;
            car.moving = false;
            car.detail = link.get_reason(time);
        }
        if (car.connected != connected)
        {
            connected = car.connected;
            if (connected)
            {
                RCLCPP_INFO(this->get_logger(), "The elevator is connected, it is at %s.", state.current_floor.c_str());
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "The elevator is disconnected, %s.", car.detail.c_str());
            }
        }
        car_pub_->publish(car);
    }

    std::string lift_name;
    std::string session;
    std::vector<std::string> floors;      // 机器人用的楼层名
    std::vector<std::string> lift_floors; // 电梯用的楼层名
    LinkMonitor link;
    LiftState state;
    bool connected = false;

    rclcpp::Publisher<LiftRequest>::SharedPtr request_pub_;
    rclcpp::Publisher<ElevatorCar>::SharedPtr car_pub_;
    rclcpp::Subscription<LiftState>::SharedPtr state_sub_;
    rclcpp::Subscription<ElevatorCommand>::SharedPtr command_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ElevatorLink>("elevator_link"));
    rclcpp::shutdown();
    return 0;
}
