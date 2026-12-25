#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"

using namespace std::chrono_literals;

/*
    沿墙走：保持车身侧面离墙 side_target 米，前面碰到墙就原地转弯
    ---红点是前方最近的障碍物，蓝点是侧面最近的墙
*/
class WallFollow: public rclcpp::Node
{
public:
    WallFollow(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a WallFollow.");
        base_frame = this->declare_parameter("base_frame", "base_link");
        front_length = this->declare_parameter("front_length", 0.3);
        half_width = this->declare_parameter("half_width", 0.2);
        margin = this->declare_parameter("margin", 0.05);
        side_target = this->declare_parameter("side_target", 0.1);
        max_vel_x = this->declare_parameter("max_vel_x", 0.8);
        max_vel_theta = this->declare_parameter("max_vel_theta", 0.5);
        const std::string direction = this->declare_parameter("direction", "right");
        side = direction == "left" ? 1.0 : -1.0;

        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("wf_marker", 1);
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), std::bind(&WallFollow::scan_cb, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(100ms, std::bind(&WallFollow::on_timer, this));
    }

    void stop()
    {
        timer_->cancel();
        vel_pub_->publish(geometry_msgs::msg::Twist());
    }

private:
    void scan_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        // 激光在车上的安装位置
        geometry_msgs::msg::TransformStamped ts;
        try
        {
            ts = buffer_->lookupTransform(base_frame, msg->header.frame_id, tf2::TimePointZero);
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wrong: %s", e.what());
            return;
        }
        const double laser_yaw = tf2::getYaw(ts.transform.rotation);

        front = std::numeric_limits<double>::infinity();
        wall = std::numeric_limits<double>::infinity();
        geometry_msgs::msg::Point front_point, wall_point;
        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            if (!std::isfinite(msg->ranges[i]) || msg->ranges[i] < msg->range_min || msg->ranges[i] >= msg->range_max)
            {
                continue;
            }
            const double angle = laser_yaw + msg->angle_min + i * msg->angle_increment;
            geometry_msgs::msg::Point p;
            p.x = ts.transform.translation.x + msg->ranges[i] * std::cos(angle);
            p.y = ts.transform.translation.y + msg->ranges[i] * std::sin(angle);
            if (p.x > front_length && std::abs(p.y) < half_width + margin)
            {
                // 正前方
                if (p.x - front_length < front)
                {
                    front = p.x - front_length;
                    front_point = p;
                }
            }
            else if (p.x < front_length && side * p.y > half_width)
            {
                // 贴墙的一侧
                if (side * p.y - half_width < wall)
                {
                    wall = side * p.y - half_width;
                    wall_point = p;
                }
            }
        }
        scan_time = this->now();
        publish_marker(front_point, wall_point);
    }

    void on_timer()
    {
        // 没有激光数据就停车
        if ((this->now() - scan_time).seconds() > 0.5)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "No scan, stop.");
            vel_pub_->publish(geometry_msgs::msg::Twist());
            return;
        }
        const bool meet = front < side_target + 0.11; // 前面快碰到墙了
        const double delta = wall - side_target;
        const bool bye = delta > 2 * side_target; // 侧面的墙没了，慢慢转过去找
        geometry_msgs::msg::Twist twist;
        twist.linear.x = max_vel_x * std::min(1.0, front) * (meet || bye ? 0.1 : 1.0);
        twist.angular.z = meet ? -side * max_vel_theta : side * std::clamp(delta, -1.0, 1.0) * max_vel_theta;
        vel_pub_->publish(twist);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "meet %d bye %d front %.3f wall %.3f v %.3f w %.3f", meet, bye, front, wall,
                             twist.linear.x, twist.angular.z);
    }

    void publish_marker(const geometry_msgs::msg::Point& front_point, const geometry_msgs::msg::Point& wall_point)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = this->now();
        marker.header.frame_id = base_frame;
        marker.type = visualization_msgs::msg::Marker::POINTS;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.2;
        marker.scale.y = 0.2;
        std_msgs::msg::ColorRGBA color;
        color.a = 0.8;
        if (front < 10.0)
        {
            color.r = 1.0;
            marker.points.push_back(front_point);
            marker.colors.push_back(color);
        }
        if (wall < 10.0)
        {
            color.r = 0.0;
            color.b = 1.0;
            marker.points.push_back(wall_point);
            marker.colors.push_back(color);
        }
        marker_pub_->publish(marker);
    }

    std::string base_frame;
    double front_length, half_width, margin, side_target, max_vel_x, max_vel_theta;
    double side; // 墙在左边是 1，在右边是 -1
    double front = std::numeric_limits<double>::infinity();
    double wall = std::numeric_limits<double>::infinity();
    rclcpp::Time scan_time{0, 0, RCL_ROS_TIME};

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<WallFollow>("wall_follow_node");
    // Ctrl+C 退出之前先停车
    rclcpp::contexts::get_global_default_context()->add_pre_shutdown_callback([&node]() { node->stop(); });
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
