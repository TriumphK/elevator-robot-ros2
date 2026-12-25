#include "rclcpp/rclcpp.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

/*
    把 AckermannDriveStamped 换算成 ros2_control 控制器的指令，对应原来的 servo_commands.py
    ---ackermann：两个后轮速度 + 两个前轮转角，按阿克曼几何分配，内侧轮转角大、速度低
    ---tricycle：前轮速度 + 前轮转角
*/
class ServoCommands: public rclcpp::Node
{
public:
    ServoCommands(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ServoCommands.");
        this->declare_parameter("drive_type", "ackermann");
        this->declare_parameter("wheelbase", 0.26);
        this->declare_parameter("wheel_radius", 0.07);
        this->declare_parameter("rear_track", 0.35);
        this->declare_parameter("kingpin_width", 0.25);
        drive_type = this->get_parameter("drive_type").as_string();
        wheelbase = this->get_parameter("wheelbase").as_double();
        wheel_radius = this->get_parameter("wheel_radius").as_double();
        rear_track = this->get_parameter("rear_track").as_double();
        kingpin_width = this->get_parameter("kingpin_width").as_double();
        if (drive_type != "ackermann" && drive_type != "tricycle")
        {
            RCLCPP_ERROR(this->get_logger(), "drive_type should be ackermann or tricycle, got %s.", drive_type.c_str());
        }

        velocity_pub_ =
            this->create_publisher<std_msgs::msg::Float64MultiArray>("wheel_velocity_controller/commands", 1);
        steering_pub_ =
            this->create_publisher<std_msgs::msg::Float64MultiArray>("steering_position_controller/commands", 1);
        ackermann_sub_ = this->create_subscription<ackermann_msgs::msg::AckermannDriveStamped>(
            "ackermann_cmd_mux/output", 1, std::bind(&ServoCommands::ackermann_cb, this, std::placeholders::_1));
    }

private:
    void ackermann_cb(const ackermann_msgs::msg::AckermannDriveStamped::ConstSharedPtr msg)
    {
        const double speed = msg->drive.speed;
        const double steer = msg->drive.steering_angle;
        std_msgs::msg::Float64MultiArray velocity;
        std_msgs::msg::Float64MultiArray steering;
        if (drive_type == "tricycle")
        {
            // speed 是后轴中点的速度，前轮走的弧更长
            velocity.data = {speed / std::cos(steer) / wheel_radius};
            steering.data = {steer};
        }
        else
        {
            const double curvature = std::tan(steer) / wheelbase;
            velocity.data = {speed * (1.0 - 0.5 * rear_track * curvature) / wheel_radius,
                             speed * (1.0 + 0.5 * rear_track * curvature) / wheel_radius};
            steering.data = {std::atan(wheelbase * curvature / (1.0 - 0.5 * kingpin_width * curvature)),
                             std::atan(wheelbase * curvature / (1.0 + 0.5 * kingpin_width * curvature))};
        }
        velocity_pub_->publish(velocity);
        steering_pub_->publish(steering);
    }

    std::string drive_type;
    double wheelbase;
    double wheel_radius;
    double rear_track;
    double kingpin_width;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr velocity_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr steering_pub_;
    rclcpp::Subscription<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr ackermann_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ServoCommands>("servo_commands"));
    rclcpp::shutdown();
    return 0;
}
