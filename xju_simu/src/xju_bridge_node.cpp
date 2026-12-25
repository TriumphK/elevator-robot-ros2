#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "xju_interfaces/msg/fusion_analysis.hpp"

/*
    指令与反馈对比：把 cmd_vel 和 odom 换算成左右轮转速，合成一条消息，方便用 PlotJuggler 画曲线
    ---把 odom 转成 TransformStamped 发到 odom_transform，amcl3d 用它做里程计输入
    ---把深度相机的点云抽稀。原来一帧 29 MB，Nav2 的代价地图按 best effort 订阅，大部分会丢
*/
class XjuBridge: public rclcpp::Node
{
public:
    XjuBridge(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a XjuBridge.");
        this->declare_parameter("wheel_separation", 0.35);
        this->declare_parameter("wheel_radius", 0.07);
        this->declare_parameter("publish_period", 0.2);
        wheel_separation = this->get_parameter("wheel_separation").as_double();
        wheel_radius = this->get_parameter("wheel_radius").as_double();
        double publish_period = this->get_parameter("publish_period").as_double();

        fusion_pub_ = this->create_publisher<xju_interfaces::msg::FusionAnalysis>("fusion_analysis", 10);
        odom_transform_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("odom_transform", 10);
        twist_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel", 1, std::bind(&XjuBridge::twist_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, std::bind(&XjuBridge::odom_cb, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(std::chrono::duration<double>(publish_period),
                                         std::bind(&XjuBridge::on_timer, this));

        cloud_stride = std::max<int>(1, this->declare_parameter("cloud_stride", 8));
        sparse_cloud_pub_ =
            this->create_publisher<sensor_msgs::msg::PointCloud2>("camera_front/depth/points_sparse", 1);
        cloud_timer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&XjuBridge::on_cloud_timer, this));
    }

private:
    void twist_cb(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
    {
        fusion.linear_control = msg->linear.x;
        fusion.angular_control = msg->angular.z;
        fusion.lwheel_control = (msg->linear.x - 0.5 * msg->angular.z * wheel_separation) / wheel_radius;
        fusion.rwheel_control = (msg->linear.x + 0.5 * msg->angular.z * wheel_separation) / wheel_radius;
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const double linear = msg->twist.twist.linear.x;
        const double angular = msg->twist.twist.angular.z;
        const double lwheel = (linear - 0.5 * angular * wheel_separation) / wheel_radius;
        const double rwheel = (linear + 0.5 * angular * wheel_separation) / wheel_radius;

        // 加速度用两帧 odom 的实际时间差算
        const rclcpp::Time stamp(msg->header.stamp);
        if (last_stamp.nanoseconds() > 0)
        {
            const double dt = (stamp - last_stamp).seconds();
            if (dt > 0.0)
            {
                fusion.lwheel_acc = (lwheel - fusion.lwheel_feedback) / dt;
                fusion.rwheel_acc = (rwheel - fusion.rwheel_feedback) / dt;
            }
        }
        last_stamp = stamp;

        fusion.linear_feedback = linear;
        fusion.angular_feedback = angular;
        fusion.lwheel_feedback = lwheel;
        fusion.rwheel_feedback = rwheel;
        fusion.odom_pose.x = msg->pose.pose.position.x;
        fusion.odom_pose.y = msg->pose.pose.position.y;
        fusion.odom_pose.yaw = tf2::getYaw(msg->pose.pose.orientation);

        geometry_msgs::msg::TransformStamped ts;
        ts.header = msg->header;
        ts.child_frame_id = "base_link";
        ts.transform.translation.x = msg->pose.pose.position.x;
        ts.transform.translation.y = msg->pose.pose.position.y;
        ts.transform.translation.z = msg->pose.pose.position.z;
        ts.transform.rotation = msg->pose.pose.orientation;
        odom_transform_pub_->publish(ts);
    }

    void on_timer()
    {
        fusion_pub_->publish(fusion);
    }

    // 有人要稀疏点云时才去订阅原来的点云，平时不让 Gazebo 渲染相机
    void on_cloud_timer()
    {
        const bool needed = sparse_cloud_pub_->get_subscription_count() > 0;
        if (needed && !cloud_sub_)
        {
            cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                "camera_front/depth/points", 1, std::bind(&XjuBridge::cloud_cb, this, std::placeholders::_1));
        }
        else if (!needed && cloud_sub_)
        {
            cloud_sub_.reset();
        }
    }

    // 每隔 cloud_stride 行、列取一个点，去掉没有回波的点
    void cloud_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        std::vector<float> points;
        sensor_msgs::PointCloud2ConstIterator<float> x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> z(*msg, "z");
        for (uint32_t row = 0; row < msg->height; row += cloud_stride)
        {
            for (uint32_t col = 0; col < msg->width; col += cloud_stride)
            {
                const int i = row * msg->width + col;
                const float px = *(x + i), py = *(y + i), pz = *(z + i);
                if (std::isfinite(px) && std::isfinite(py) && std::isfinite(pz))
                {
                    points.insert(points.end(), {px, py, pz});
                }
            }
        }

        auto sparse = std::make_unique<sensor_msgs::msg::PointCloud2>();
        sparse->header = msg->header;
        sensor_msgs::PointCloud2Modifier modifier(*sparse);
        modifier.setPointCloud2Fields(3, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                      sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                      sensor_msgs::msg::PointField::FLOAT32);
        modifier.resize(points.size() / 3);
        std::copy(points.begin(), points.end(), reinterpret_cast<float*>(sparse->data.data()));
        sparse->is_dense = true;
        sparse_cloud_pub_->publish(std::move(sparse));
    }

    double wheel_separation;
    double wheel_radius;
    int cloud_stride;
    rclcpp::Time last_stamp{0, 0, RCL_ROS_TIME};
    xju_interfaces::msg::FusionAnalysis fusion;

    rclcpp::Publisher<xju_interfaces::msg::FusionAnalysis>::SharedPtr fusion_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr odom_transform_pub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr twist_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr sparse_cloud_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::TimerBase::SharedPtr cloud_timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<XjuBridge>("xju_bridge"));
    rclcpp::shutdown();
    return 0;
}
