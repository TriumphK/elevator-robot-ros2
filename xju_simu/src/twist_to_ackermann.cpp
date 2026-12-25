#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"

/*
    把导航输出的 cmd_vel 转成 AckermannDriveStamped，对应原来的 transform.py
    ---Nav2 的 angular.z 是车身角速度，需要按轴距换算成前轮转角
    ---原来 TEB 开了 cmd_angle_instead_rotvel，angular.z 直接就是转角，把同名参数设成 true 就是原来的行为
*/
class TwistToAckermann: public rclcpp::Node
{
public:
    TwistToAckermann(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a TwistToAckermann.");
        this->declare_parameter("wheelbase", 0.26);
        this->declare_parameter("max_steering_angle", 0.6);
        this->declare_parameter("cmd_angle_instead_rotvel", false);
        wheelbase = this->get_parameter("wheelbase").as_double();
        max_steering_angle = this->get_parameter("max_steering_angle").as_double();
        cmd_angle_instead_rotvel = this->get_parameter("cmd_angle_instead_rotvel").as_bool();

        ackermann_pub_ =
            this->create_publisher<ackermann_msgs::msg::AckermannDriveStamped>("ackermann_cmd_mux/output", 1);
        twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, std::bind(&TwistToAckermann::twist_cb, this, std::placeholders::_1));
    }

private:
    void twist_cb(const geometry_msgs::msg::Twist::ConstSharedPtr twist)
    {
        ackermann_msgs::msg::AckermannDriveStamped msg;
        msg.header.stamp = this->now();
        msg.header.frame_id = "base_link";
        msg.drive.speed = twist->linear.x;
        msg.drive.acceleration = 1.0;
        msg.drive.jerk = 1.0;
        msg.drive.steering_angle_velocity = 1.0;
        msg.drive.steering_angle = steering_angle(twist->linear.x, twist->angular.z);
        ackermann_pub_->publish(msg);
    }

    double steering_angle(double linear, double angular)
    {
        double angle = angular;
        if (!cmd_angle_instead_rotvel)
        {
            // 车不动时没法原地转向，把轮子回正
            angle = std::abs(linear) < 1e-3 ? 0.0 : std::atan(wheelbase * angular / linear);
        }
        return std::clamp(angle, -max_steering_angle, max_steering_angle);
    }

    double wheelbase;
    double max_steering_angle;
    bool cmd_angle_instead_rotvel;
    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TwistToAckermann>("twist_to_ackermann"));
    rclcpp::shutdown();
    return 0;
}
