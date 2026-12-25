#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

#include "xju_slam/range_relocate.hpp"

/*
    重定位：RViz 给一个大致位姿（initialpose_ori），用当前激光在附近搜索最吻合的位姿，再发给 AMCL（initialpose）
    ---激光相对 base_link 的安装位置从 TF 读，换车不用改代码
*/
class XjuRelocation: public rclcpp::Node
{
public:
    XjuRelocation(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a XjuRelocation.");
        this->declare_parameter("base_frame", "base_link");
        this->declare_parameter("dist_range", 2.0);
        this->declare_parameter("angle_range", 60.0);
        this->declare_parameter("dist_reso", 0.05);
        this->declare_parameter("angle_reso", 1.0);
        base_frame = this->get_parameter("base_frame").as_string();
        dist_range = this->get_parameter("dist_range").as_double();
        angle_range = this->get_parameter("angle_range").as_double() * M_PI / 180.0;
        dist_reso = this->get_parameter("dist_reso").as_double();
        angle_reso = this->get_parameter("angle_reso").as_double() * M_PI / 180.0;

        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
        initial_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1);
        initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose_ori", 1, std::bind(&XjuRelocation::initial_pose_cb, this, std::placeholders::_1));
        // map_server 只发一次地图，要用 transient_local 才能收到
        map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "map", rclcpp::QoS(1).transient_local(), std::bind(&XjuRelocation::map_cb, this, std::placeholders::_1));
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), std::bind(&XjuRelocation::scan_cb, this, std::placeholders::_1));
    }

private:
    void map_cb(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
    {
        map = msg;
    }

    void scan_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        scan = msg;
    }

    void initial_pose_cb(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
    {
        auto best_pose = *msg;
        xju_slam::Pose2D guess{msg->pose.pose.position.x, msg->pose.pose.position.y,
                               tf2::getYaw(msg->pose.pose.orientation)};
        RCLCPP_INFO(this->get_logger(), "Receive original initial pose [%.3f, %.3f, %.3f].", guess.x, guess.y,
                    guess.yaw);

        xju_slam::Pose2D laser{0.0, 0.0, 0.0};
        if (!map || !scan || !lookup_laser(laser))
        {
            RCLCPP_WARN(this->get_logger(), "No map, scan or laser tf yet, forward the original pose.");
            initial_pose_pub_->publish(best_pose);
            return;
        }

        const auto start = std::chrono::steady_clock::now();
        auto result =
            xju_slam::range_relocate(*map, *scan, laser, guess, dist_range, angle_range, dist_reso, angle_reso);
        const double cost = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (!result)
        {
            RCLCPP_WARN(this->get_logger(), "Scan does not match the map at all, forward the original pose.");
            initial_pose_pub_->publish(best_pose);
            return;
        }

        best_pose.pose.pose.position.x = result->pose.x;
        best_pose.pose.pose.position.y = result->pose.y;
        tf2::Quaternion qtn;
        qtn.setRPY(0, 0, result->pose.yaw);
        best_pose.pose.pose.orientation = tf2::toMsg(qtn);
        RCLCPP_INFO(this->get_logger(), "Get new best pose [%.3f, %.3f, %.3f], score %d / %d, time %.3f s.",
                    result->pose.x, result->pose.y, result->pose.yaw, result->score, result->beams, cost);
        initial_pose_pub_->publish(best_pose);
    }

    bool lookup_laser(xju_slam::Pose2D& laser)
    {
        try
        {
            auto ts = buffer_->lookupTransform(base_frame, scan->header.frame_id, tf2::TimePointZero);
            laser.x = ts.transform.translation.x;
            laser.y = ts.transform.translation.y;
            laser.yaw = tf2::getYaw(ts.transform.rotation);
            return true;
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN(this->get_logger(), "Wrong: %s", e.what());
            return false;
        }
    }

    std::string base_frame;
    double dist_range, angle_range, dist_reso, angle_reso;
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr map;
    sensor_msgs::msg::LaserScan::ConstSharedPtr scan;

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<XjuRelocation>("xju_relocation"));
    rclcpp::shutdown();
    return 0;
}
