#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "xju_interfaces/msg/floor_state.hpp"

using namespace std::chrono_literals;
using xju_interfaces::msg::FloorState;

/*
    仿真里的电池，发布 battery_state
    ---走路时耗电多，停着时少；停在充电桩旁边就充电，80% 以上越充越慢
    ---faster 是耗电和充电比真的快多少倍，不用等几个小时就能看到它去充电
*/
class BatterySim: public rclcpp::Node
{
public:
    BatterySim(): Node("battery_sim_node"), buffer_(this->get_clock()), listener_(buffer_)
    {
        capacity = this->declare_parameter("battery.capacity", 660.0);
        moving_power = this->declare_parameter("battery.moving_power", 130.0);
        standing_power = this->declare_parameter("battery.standing_power", 65.0);
        charge_power = this->declare_parameter("battery.charge_power", 180.0);
        full_power = this->declare_parameter("battery.full_power", 35.0);
        level = this->declare_parameter("start_level", 1.0);
        faster = this->declare_parameter("faster", 1.0);
        charger_floor = this->declare_parameter("charger_floor", std::string("F1"));
        charger_poses = this->declare_parameter("charger_poses", std::vector<double>{0.0, 0.0, 0.0});
        charger_range = this->declare_parameter("charger_range", 0.5);
        battery_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("battery_state", 5);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(),
            [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg)
            {
                const auto& twist = msg->twist.twist;
                moving = std::hypot(twist.linear.x, twist.linear.y) > 0.02 || std::abs(twist.angular.z) > 0.05;
            });
        floor_sub_ = this->create_subscription<FloorState>("elevator/floor_state", rclcpp::QoS(1).transient_local(),
                                                           [this](const FloorState::ConstSharedPtr msg)
                                                           { floor = msg->in_cabin ? "" : msg->name; });
        last_time = this->now();
        timer_ = rclcpp::create_timer(this, this->get_clock(), 1s, std::bind(&BatterySim::on_timer, this));
    }

private:
    bool at_charger()
    {
        if (moving || floor != charger_floor)
        {
            return false;
        }
        try
        {
            const auto pose = buffer_.lookupTransform("map", "base_link", tf2::TimePointZero).transform.translation;
            for (size_t i = 0; i + 2 < charger_poses.size(); i += 3)
            {
                if (std::hypot(pose.x - charger_poses[i], pose.y - charger_poses[i + 1]) < charger_range)
                {
                    return true;
                }
            }
        }
        catch (const tf2::TransformException&)
        {
            // 定位还没有起来
        }
        return false;
    }

    void on_timer()
    {
        const rclcpp::Time now = this->now();
        const double hours = std::min(10.0, std::max(0.0, (now - last_time).seconds())) * faster / 3600.0;
        last_time = now;
        const bool charging = at_charger();
        double power = moving ? -moving_power : -standing_power;
        if (charging)
        {
            power = level < 0.8 ? charge_power : charge_power - (charge_power - full_power) * (level - 0.8) / 0.2;
        }
        level = std::min(1.0, std::max(0.0, level + power * hours / capacity));
        if (level <= 0.0)
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "The battery is empty.");
        }

        sensor_msgs::msg::BatteryState msg;
        msg.header.stamp = now;
        msg.present = true;
        msg.percentage = static_cast<float>(level);
        msg.voltage = static_cast<float>(23.0 + 6.4 * level);
        msg.current = static_cast<float>(power / msg.voltage);
        msg.capacity = msg.design_capacity = static_cast<float>(capacity / 25.9);
        msg.charge = msg.capacity * msg.percentage;
        msg.power_supply_status = charging && level < 1.0 ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_CHARGING
                                  : charging              ? sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_FULL
                                             : sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_DISCHARGING;
        msg.power_supply_technology = sensor_msgs::msg::BatteryState::POWER_SUPPLY_TECHNOLOGY_LION;
        battery_pub_->publish(msg);
    }

    double capacity;
    double moving_power;
    double standing_power;
    double charge_power;
    double full_power;
    double level;
    double faster;
    std::string charger_floor;
    std::vector<double> charger_poses;
    double charger_range;
    bool moving = false;
    std::string floor;
    rclcpp::Time last_time;

    tf2_ros::Buffer buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<FloorState>::SharedPtr floor_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<BatterySim>());
    rclcpp::shutdown();
    return 0;
}
