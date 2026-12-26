#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "pcl/common/transforms.h"
#include "pcl/filters/voxel_grid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/utils.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker.hpp"
#include "xju_interfaces/msg/range_pose.hpp"

#include "amcl3d/grid3d.hpp"
#include "amcl3d/particle_filter.hpp"

/*
    三维粒子滤波定位（原 amcl3d 的 Node + Parameters）
    ---订阅点云 laser_sensor、里程计 odometry（TransformStamped）、测距锚点 radiorange_sensor、初始位姿 initialpose
    ---发布 map -> odom 的 TF。odom -> base_link 由里程计发布，publish_odom_tf 设成 true 才由本节点发布
    ---点云先按 TF 转到 base_link 再匹配，激光装在哪里都可以
*/
class Amcl3d: public rclcpp::Node
{
public:
    Amcl3d(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a Amcl3d.");
        get_params();
        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
        broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        map_cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/map_point_cloud",
                                                                               rclcpp::QoS(1).transient_local());
        grid_slice_pub_ =
            this->create_publisher<nav_msgs::msg::OccupancyGrid>("~/grid_slice", rclcpp::QoS(1).transient_local());
        particles_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>("~/particle_cloud", 1);
        range_marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("~/range", 1);
        base_transform_pub_ = this->create_publisher<geometry_msgs::msg::TransformStamped>("~/base_transform", 1);
        cloud_filtered_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("~/pointcloud_filtered", 1);
    }

    // 加载地图，成功之后才开始订阅
    bool start()
    {
        if (!grid3d.open(map_path, sensor_dev))
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to open map %s.", map_path.c_str());
            return false;
        }

        if (publish_grid_slice_rate > 0.0 && grid3d.buildGridSliceMsg(grid_slice_z, grid_slice_msg))
        {
            grid_slice_msg.header.frame_id = global_frame_id;
            grid_slice_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_grid_slice_rate),
                                                        std::bind(&Amcl3d::on_grid_slice_timer, this));
        }
        if (publish_point_cloud_rate > 0.0 && grid3d.buildMapPointCloudMsg(map_cloud_msg))
        {
            map_cloud_msg.header.frame_id = global_frame_id;
            map_cloud_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / publish_point_cloud_rate),
                                                       std::bind(&Amcl3d::on_map_cloud_timer, this));
        }

        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "laser_sensor", rclcpp::SensorDataQoS().keep_last(1),
            std::bind(&Amcl3d::cloud_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
            "odometry", 10, std::bind(&Amcl3d::odom_cb, this, std::placeholders::_1));
        range_sub_ = this->create_subscription<xju_interfaces::msg::RangePose>(
            "radiorange_sensor", 10, std::bind(&Amcl3d::range_cb, this, std::placeholders::_1));
        initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 1, std::bind(&Amcl3d::initial_pose_cb, this, std::placeholders::_1));
        return true;
    }

private:
    void get_params()
    {
        base_frame_id = this->declare_parameter("base_frame_id", "base_link");
        odom_frame_id = this->declare_parameter("odom_frame_id", "odom");
        global_frame_id = this->declare_parameter("global_frame_id", "map");
        map_path = this->declare_parameter("map_path", "");
        publish_odom_tf = this->declare_parameter("publish_odom_tf", false);
        transform_tolerance = this->declare_parameter("transform_tolerance", 0.1);

        set_initial_pose = this->declare_parameter("set_initial_pose", true);
        init_x = this->declare_parameter("init_x", 0.0);
        init_y = this->declare_parameter("init_y", 0.0);
        init_z = this->declare_parameter("init_z", 0.0);
        init_a = this->declare_parameter("init_a", 0.0);
        init_x_dev = this->declare_parameter("init_x_dev", 0.05);
        init_y_dev = this->declare_parameter("init_y_dev", 0.05);
        init_z_dev = this->declare_parameter("init_z_dev", 0.05);
        init_a_dev = this->declare_parameter("init_a_dev", 0.1);

        publish_point_cloud_rate = this->declare_parameter("publish_point_cloud_rate", 1.0);
        grid_slice_z = this->declare_parameter("grid_slice_z", 0.5);
        publish_grid_slice_rate = this->declare_parameter("publish_grid_slice_rate", 1.0);
        sensor_dev = this->declare_parameter("sensor_dev", 0.05);
        sensor_range = this->declare_parameter("sensor_range", 0.5);
        voxel_size = this->declare_parameter("voxel_size", 0.1);

        num_particles = this->declare_parameter("num_particles", 600);
        odom_x_mod = this->declare_parameter("odom_x_mod", 0.1);
        odom_y_mod = this->declare_parameter("odom_y_mod", 0.1);
        odom_z_mod = this->declare_parameter("odom_z_mod", 0.1);
        odom_a_mod = this->declare_parameter("odom_a_mod", 0.3);
        resample_interval = this->declare_parameter("resample_interval", 0);
        update_rate = this->declare_parameter("update_rate", 100.0);
        d_th = this->declare_parameter("d_th", 0.1);
        a_th = this->declare_parameter("a_th", 0.1);
        take_off_height = this->declare_parameter("take_off_height", 0.5);
        alpha = this->declare_parameter("alpha", 0.5);
    }

    // 地图不会变，点又很多，所以有新的订阅者时才发
    // 按 best effort 订阅的（例如 octomap_server）一次不一定收得全，要一直发
    void on_map_cloud_timer()
    {
        const size_t count = map_cloud_pub_->get_subscription_count();
        if (count > map_cloud_subscribers || (count > 0 && has_best_effort_subscriber()))
        {
            map_cloud_msg.header.stamp = this->now();
            map_cloud_pub_->publish(map_cloud_msg);
        }
        map_cloud_subscribers = count;
    }

    bool has_best_effort_subscriber()
    {
        for (const auto& info : this->get_subscriptions_info_by_topic(map_cloud_pub_->get_topic_name()))
        {
            if (info.qos_profile().reliability() == rclcpp::ReliabilityPolicy::BestEffort)
            {
                return true;
            }
        }
        return false;
    }

    void on_grid_slice_timer()
    {
        const size_t count = grid_slice_pub_->get_subscription_count();
        if (count > grid_slice_subscribers)
        {
            grid_slice_msg.header.stamp = this->now();
            grid_slice_pub_->publish(grid_slice_msg);
        }
        grid_slice_subscribers = count;
    }

    void publish_particles()
    {
        if (!filter.isInitialized())
        {
            return;
        }
        geometry_msgs::msg::PoseArray msg;
        filter.buildParticlesPoseMsg(msg);
        msg.header.stamp = this->now();
        msg.header.frame_id = global_frame_id;
        particles_pub_->publish(msg);
    }

    void cloud_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        if (!has_odom)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Odometry transform not received.");
            return;
        }
        if (!need_update())
        {
            return;
        }
        next_update_time = this->now() + rclcpp::Duration::from_seconds(1.0 / update_rate);

        // 转到 base_link，再做体素滤波
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromROSMsg(*msg, *cloud);
        try
        {
            auto ts = buffer_->lookupTransform(base_frame_id, msg->header.frame_id, tf2::TimePointZero);
            pcl::transformPointCloud(*cloud, *cloud, tf2::transformToEigen(ts).matrix().cast<float>());
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wrong: %s", e.what());
            return;
        }
        pcl::VoxelGrid<pcl::PointXYZ> voxel;
        voxel.setInputCloud(cloud);
        voxel.setLeafSize(voxel_size, voxel_size, voxel_size);
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_down(new pcl::PointCloud<pcl::PointXYZ>);
        voxel.filter(*cloud_down);
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud_down, cloud_msg);
        cloud_msg.header.stamp = msg->header.stamp;
        cloud_msg.header.frame_id = base_frame_id;
        cloud_filtered_pub_->publish(cloud_msg);

        // 预测
        const tf2::Transform increment = last_update_base_2_odom.inverse() * base_2_odom;
        filter.predict(odom_x_mod, odom_y_mod, odom_z_mod, odom_a_mod, increment.getOrigin().getX(),
                       increment.getOrigin().getY(), increment.getOrigin().getZ(),
                       tf2::getYaw(increment.getRotation()));
        // 更新
        filter.update(grid3d, cloud_down, range_data, alpha, sensor_range, roll, pitch);
        mean_p = filter.getMean();
        range_data.clear();
        last_update_base_2_odom = base_2_odom;
        // 重采样
        if (++update_count > resample_interval)
        {
            update_count = 0;
            filter.resample();
        }
        publish_particles();
    }

    void odom_cb(const geometry_msgs::msg::TransformStamped::ConstSharedPtr msg)
    {
        tf2::fromMsg(msg->transform, base_2_odom);
        if (!filter.isInitialized())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                                 "Filter not initialized yet, waiting for initial pose.");
            if (set_initial_pose)
            {
                set_pose(init_x, init_y, init_z, init_a);
            }
            return;
        }

        double yaw;
        base_2_odom.getBasis().getRPY(roll, pitch, yaw);
        if (!has_odom)
        {
            has_odom = true;
            last_base_2_world = init_odom_2_world * base_2_odom;
            last_odom_2_world = init_odom_2_world;
        }

        if (!has_taken_off)
        {
            // 无人机没起飞之前只用里程计
            has_taken_off = base_2_odom.getOrigin().getZ() > take_off_height;
            last_base_2_world = init_odom_2_world * base_2_odom;
            last_odom_2_world = init_odom_2_world;
            last_mean_p = mean_p;
        }
        else
        {
            check_lost();
            if (!lost)
            {
                tf2::Quaternion qtn;
                qtn.setRPY(roll, pitch, mean_p.a);
                const tf2::Transform mean(qtn, tf2::Vector3(mean_p.x, mean_p.y, mean_p.z));
                last_base_2_world = mean * last_update_base_2_odom.inverse() * base_2_odom;
                last_odom_2_world = last_base_2_world * base_2_odom.inverse();
                last_mean_p = mean_p;
                lost_base_2_odom = last_update_base_2_odom;
            }
            else
            {
                // 粒子跑飞之后只靠里程计推算
                last_base_2_world = last_base_2_world * lost_base_2_odom.inverse() * base_2_odom;
                lost_base_2_odom = base_2_odom;
            }
        }

        geometry_msgs::msg::TransformStamped base_transform;
        base_transform.header.stamp = msg->header.stamp;
        base_transform.header.frame_id = global_frame_id;
        base_transform.child_frame_id = base_frame_id;
        base_transform.transform = tf2::toMsg(last_base_2_world);
        base_transform_pub_->publish(base_transform);

        // 时间往后推一点，别的节点按当前时间查变换时才查得到，和 nav2_amcl 的做法一样
        send_tf(rclcpp::Time(msg->header.stamp) + rclcpp::Duration::from_seconds(transform_tolerance), global_frame_id,
                odom_frame_id, last_odom_2_world);
        if (publish_odom_tf)
        {
            send_tf(msg->header.stamp, odom_frame_id, base_frame_id, base_2_odom);
        }
    }

    // 粒子均值出现 nan、inf 或者两次之间跳变超过 1 m（1 rad）就认为跑飞了
    void check_lost()
    {
        const float now_p[4] = {mean_p.x, mean_p.y, mean_p.z, mean_p.a};
        const float last_p[4] = {last_mean_p.x, last_mean_p.y, last_mean_p.z, last_mean_p.a};
        const char* axis[4] = {"x", "y", "z", "yaw"};
        for (int i = 0; i < 4 && !lost; ++i)
        {
            const double diff = i < 3 ? now_p[i] - last_p[i] : std::remainder(now_p[i] - last_p[i], 2.0 * M_PI);
            if (!std::isfinite(now_p[i]) || std::abs(diff) > 1.0)
            {
                RCLCPP_WARN(this->get_logger(), "AMCL jump detected in %s, use odometry only until a new initial pose.",
                            axis[i]);
                lost = true;
            }
        }
    }

    void send_tf(const builtin_interfaces::msg::Time& stamp, const std::string& parent, const std::string& child,
                 const tf2::Transform& transform)
    {
        geometry_msgs::msg::TransformStamped ts;
        ts.header.stamp = stamp;
        ts.header.frame_id = parent;
        ts.child_frame_id = child;
        ts.transform = tf2::toMsg(transform);
        broadcaster_->sendTransform(ts);
    }

    void range_cb(const xju_interfaces::msg::RangePose::ConstSharedPtr msg)
    {
        range_data.push_back(amcl3d::Range(msg->range, msg->position.x, msg->position.y, msg->position.z));

        // 画出锚点到机器人的连线
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = global_frame_id;
        marker.header.stamp = this->now();
        marker.ns = "amcl3d";
        marker.id = static_cast<int>(msg->source_id);
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.1;
        marker.color.a = 0.5;
        marker.color.r = lost || msg->source_id == 2 ? 1.0 : 0.0;
        marker.color.g = lost || msg->source_id == 1 ? 1.0 : 0.0;
        marker.color.b = lost || msg->source_id == 3 ? 1.0 : 0.0;
        geometry_msgs::msg::Point robot;
        robot.x = mean_p.x;
        robot.y = mean_p.y;
        robot.z = mean_p.z;
        marker.points = {robot, msg->position};
        range_marker_pub_->publish(marker);
    }

    void initial_pose_cb(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
    {
        set_pose(msg->pose.pose.position.x, msg->pose.pose.position.y, init_z, tf2::getYaw(msg->pose.pose.orientation));
    }

    void set_pose(double x, double y, double z, double a)
    {
        RCLCPP_INFO(this->get_logger(), "Set initial pose [%.3f, %.3f, %.3f, %.3f].", x, y, z, a);
        filter.init(num_particles, x, y, z, a, init_x_dev, init_y_dev, init_z_dev, init_a_dev);
        mean_p = filter.getMean();
        last_mean_p = mean_p;
        last_update_base_2_odom = base_2_odom;
        lost = false;

        // 给的是 base_link 的位姿，换算成 odom 的位姿
        tf2::Quaternion qtn;
        qtn.setRPY(0, 0, a);
        init_odom_2_world = tf2::Transform(qtn, tf2::Vector3(x, y, z)) * base_2_odom.inverse();
        publish_particles();
    }

    bool need_update()
    {
        if (this->now() < next_update_time)
        {
            return false;
        }
        const tf2::Transform increment = last_update_base_2_odom.inverse() * base_2_odom;
        return increment.getOrigin().length() > d_th || std::abs(tf2::getYaw(increment.getRotation())) > a_th;
    }

    // 参数
    std::string base_frame_id, odom_frame_id, global_frame_id, map_path;
    bool set_initial_pose, publish_odom_tf;
    double init_x, init_y, init_z, init_a, init_x_dev, init_y_dev, init_z_dev, init_a_dev;
    double publish_point_cloud_rate, grid_slice_z, publish_grid_slice_rate, sensor_dev, sensor_range, voxel_size,
        transform_tolerance;
    double odom_x_mod, odom_y_mod, odom_z_mod, odom_a_mod, update_rate, d_th, a_th, take_off_height, alpha;
    int num_particles, resample_interval;

    // 滤波器状态
    amcl3d::Grid3d grid3d;
    amcl3d::ParticleFilter filter;
    amcl3d::Particle mean_p, last_mean_p;
    std::vector<amcl3d::Range> range_data;
    int update_count = 0;
    bool has_odom = false;
    bool has_taken_off = false;
    bool lost = false;
    double roll = 0.0;
    double pitch = 0.0;
    tf2::Transform base_2_odom = tf2::Transform::getIdentity();
    tf2::Transform last_update_base_2_odom = tf2::Transform::getIdentity();
    tf2::Transform lost_base_2_odom = tf2::Transform::getIdentity();
    tf2::Transform init_odom_2_world = tf2::Transform::getIdentity();
    tf2::Transform last_odom_2_world = tf2::Transform::getIdentity();
    tf2::Transform last_base_2_world = tf2::Transform::getIdentity();
    rclcpp::Time next_update_time{0, 0, RCL_ROS_TIME};
    sensor_msgs::msg::PointCloud2 map_cloud_msg;
    nav_msgs::msg::OccupancyGrid grid_slice_msg;
    size_t map_cloud_subscribers = 0;
    size_t grid_slice_subscribers = 0;

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_filtered_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_slice_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr particles_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr range_marker_pub_;
    rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr base_transform_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr odom_sub_;
    rclcpp::Subscription<xju_interfaces::msg::RangePose>::SharedPtr range_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::TimerBase::SharedPtr map_cloud_timer_;
    rclcpp::TimerBase::SharedPtr grid_slice_timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Amcl3d>("amcl3d_node");
    if (!node->start())
    {
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
