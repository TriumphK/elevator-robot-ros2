#include <algorithm>
#include <cmath>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav2_msgs/msg/speed_limit.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "xju_elevator/collision_brake.hpp"
#include "xju_elevator/scan_slice.hpp"
#include "xju_elevator/sensor_monitor.hpp"
#include "xju_interfaces/msg/sensor_health.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using SensorHealth = xju_interfaces::msg::SensorHealth;

/*
    传感器健康监视和切换
    ---看每个传感器有没有断流、卡死、数值不合理、数据太旧，结果发到 sensor_health
    ---scan 平时来自二维激光；坏了换三维激光切出来的一层，再坏换深度相机，定位、导航、看门都不用改
    ---三维激光切出来的一层平时也发到 scan_around，四周都看得到，用来看轿厢里身后的人
    ---用备用传感器时降低速度，并且用超声波防止撞到低处的东西
    ---速度指令经过这里再给底盘：一个测距传感器都没有，或者里程计坏了，立刻停车
    ---身边有人走动时放慢，快碰上了就停下。突然走过来的人，导航来不及绕
    ---倒着进轿厢时（look_back）打开后相机，切成一层发到 scan_back。倒车时身后有人走动也一样放慢；看不到身后就只许慢慢挪
*/
class SensorGuard: public rclcpp::Node
{
    enum Source
    {
        LASER,
        LIDAR3D,
        DEPTH,
        NO_SOURCE
    };

public:
    SensorGuard(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a SensorGuard.");
        base_frame = this->declare_parameter("base_frame", "base_link");
        depth_scan_frame = this->declare_parameter("depth_scan_frame", "laser_link");
        lidar3d_speed = this->declare_parameter("lidar3d_speed", 0.4);
        depth_speed = this->declare_parameter("depth_speed", 0.25);
        pause_delay = this->declare_parameter("pause_delay", 3.0);
        max_age = this->declare_parameter("max_age", 1.0);
        ultrasonic_stop = this->declare_parameter("ultrasonic_stop", 0.1);
        CollisionBrake::Params brake_params;
        brake_params.margin = this->declare_parameter("brake_margin", brake_params.margin);
        brake_params.horizon = this->declare_parameter("brake_time", brake_params.horizon);
        brake_params.person_distance = this->declare_parameter("person_distance", brake_params.person_distance);
        brake_params.person_speed = this->declare_parameter("person_speed", brake_params.person_speed);
        brake = back_brake = around_brake = CollisionBrake(brake_params);
        slice.min_height = this->declare_parameter("min_height", 0.1);
        slice.max_height = this->declare_parameter("max_height", 1.2);
        slice.base_height = this->declare_parameter("base_height", 0.07);
        depth_slice = slice;
        depth_slice.range_max = this->declare_parameter("depth_range", 4.5);
        back_scan_frame = this->declare_parameter("back_scan_frame", "camera_back_scan");
        blind_speed = this->declare_parameter("blind_speed", 0.05);

        // 超时按正常周期的几倍取
        add_monitor("laser", 0.5, 1.0);
        add_monitor("lidar3d", 0.6, 1.0);
        add_monitor("depth", 1.5, 3.0);
        add_monitor("camera", 2.0, 2.0);
        add_monitor("back_camera", 1.5, 3.0);
        add_monitor("imu", 0.3, 0.5);
        add_monitor("barometer", 1.0, 3.0);
        add_monitor("odom", 0.4, 0.5);

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        const auto qos = rclcpp::SensorDataQoS();
        scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", 5);
        points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("obstacle_points", 5);
        around_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan_around", 5);
        back_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan_back", 5);
        back_points_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("obstacle_points_back", 5);
        vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 5);
        limit_pub_ = this->create_publisher<nav2_msgs::msg::SpeedLimit>("speed_limit", 1);
        health_pub_ = this->create_publisher<SensorHealth>("sensor_health", rclcpp::QoS(1).transient_local());

        laser_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan_front", qos, std::bind(&SensorGuard::laser_cb, this, std::placeholders::_1));
        lidar3d_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "vlp_points", qos, std::bind(&SensorGuard::lidar3d_cb, this, std::placeholders::_1));
        // 图像一帧有几百 KB，发布方支持可靠传输时就用可靠传输，否则容易丢
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "camera_front/image", rclcpp::BestAvailableQoS().keep_last(2),
            std::bind(&SensorGuard::image_cb, this, std::placeholders::_1));
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu", qos, std::bind(&SensorGuard::imu_cb, this, std::placeholders::_1));
        baro_sub_ = this->create_subscription<sensor_msgs::msg::FluidPressure>(
            "air_pressure", qos, std::bind(&SensorGuard::baro_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", qos, std::bind(&SensorGuard::odom_cb, this, std::placeholders::_1));
        vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "cmd_vel_smoothed", 5, std::bind(&SensorGuard::vel_cb, this, std::placeholders::_1));
        look_back_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "look_back", rclcpp::QoS(1).transient_local(),
            [this](const std_msgs::msg::Bool::ConstSharedPtr msg) { switch_back_camera(msg->data); });
        timer_ = rclcpp::create_timer(this, this->get_clock(), 100ms, std::bind(&SensorGuard::on_timer, this));
    }

private:
    void add_monitor(const std::string& name, double timeout, double frozen_time)
    {
        SensorMonitor::Params params;
        params.timeout = this->declare_parameter(name + "_timeout", timeout);
        params.frozen_time = frozen_time;
        params.recover_time = 2.0;
        monitors[name] = SensorMonitor(params);
    }

    double get_time() const
    {
        return this->now().seconds();
    }

    // 收到一帧。reason 是数值不合理的原因，空的表示没有问题
    // 数据的时间戳太旧也不能用：驱动或者网络堵住时，数据还在来，但已经是很久以前的了。这时返回 false，不要往下传
    bool receive(const std::string& name, const std_msgs::msg::Header& header, uint64_t digest, std::string reason = "")
    {
        const double time = get_time();
        const bool fresh = max_age <= 0.0 || time - rclcpp::Time(header.stamp).seconds() < max_age;
        if (!fresh)
        {
            reason = "data is too old";
        }
        monitors[name].add(time, digest, reason.empty(), reason);
        return fresh;
    }

    // ---------- 各个传感器 ----------
    void laser_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        const auto valid = std::count_if(msg->ranges.begin(), msg->ranges.end(), [&msg](float r)
                                         { return std::isfinite(r) && r >= msg->range_min && r <= msg->range_max; });
        const bool fresh =
            receive("laser", msg->header, get_digest(msg->ranges.data(), msg->ranges.size() * sizeof(float)),
                    valid < 0.05 * static_cast<double>(msg->ranges.size()) ? "no valid range, covered?" : "");
        if (source == LASER && fresh)
        {
            publish_scan(*msg);
        }
    }

    // 定位、导航、看门用，同时告诉刹车哪里有东西
    void publish_scan(const sensor_msgs::msg::LaserScan& scan)
    {
        scan_pub_->publish(scan);
        set_brake(brake, scan);
    }

    bool set_brake(CollisionBrake& target, const sensor_msgs::msg::LaserScan& scan)
    {
        tf2::Transform to_base;
        if (!get_transform(base_frame, scan.header.frame_id, to_base))
        {
            return false;
        }
        const Pose2D laser{to_base.getOrigin().x(), to_base.getOrigin().y(), tf2::getYaw(to_base.getRotation())};
        target.set_scan(scan, laser, robot, get_time());
        return true;
    }

    void lidar3d_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        if (!receive("lidar3d", msg->header, get_digest(msg->data.data(), msg->data.size(), 7),
                     msg->width * msg->height < 100 ? "too few points, covered?" : ""))
        {
            return;
        }
        const bool ok = monitors["lidar3d"].is_ok();
        if (ok)
        {
            points_pub_->publish(*msg); // 代价地图用，坏掉的点云不给它
        }
        const bool around = ok && around_pub_->get_subscription_count() > 0;
        tf2::Transform to_base;
        if ((source != LIDAR3D && !around) || !get_transform(base_frame, msg->header.frame_id, to_base))
        {
            return;
        }
        // 雷达是水平装的，直接用它自己的坐标系
        auto scan = slice_cloud(*msg, to_base, to_base.inverse(), slice);
        scan.header.frame_id = msg->header.frame_id;
        if (around)
        {
            around_pub_->publish(scan);
            if (look_back && set_brake(around_brake, scan))
            {
                around_time = get_time();
            }
        }
        if (source == LIDAR3D)
        {
            publish_scan(scan);
        }
    }

    void depth_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        sensor_msgs::msg::LaserScan scan;
        if (get_depth_scan("depth", *msg, camera_info, depth_scan_frame, scan) && source == DEPTH)
        {
            publish_scan(scan);
        }
    }

    void back_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        sensor_msgs::msg::LaserScan scan;
        if (get_depth_scan("back_camera", *msg, back_info, back_scan_frame, scan) && monitors["back_camera"].is_ok())
        {
            back_used = true;
            publish_back(scan);
            if (set_brake(back_brake, scan))
            {
                back_time = get_time();
            }
        }
    }

    // 看门、看人用扫描；代价地图用点云。Nav2 1.3.14 的障碍层里，几路 LaserScan 共用一个换算用的缓存，没有加锁，
    // 一路在接收数据的线程、另一路在接收 TF 的线程里同时算，大小又不一样，偶尔会让 controller_server、planner_server 崩溃
    void publish_back(const sensor_msgs::msg::LaserScan& scan)
    {
        back_pub_->publish(scan);
        back_points_pub_->publish(to_cloud(scan));
    }

    // 深度图切成一层，frame 是输出的坐标系，要水平。用不了返回 false
    bool get_depth_scan(const std::string& name, const sensor_msgs::msg::Image& image,
                        const sensor_msgs::msg::CameraInfo::ConstSharedPtr& info, const std::string& frame,
                        sensor_msgs::msg::LaserScan& scan)
    {
        tf2::Transform to_base;
        tf2::Transform to_scan;
        if (!info || !get_transform(base_frame, info->header.frame_id, to_base) ||
            !get_transform(frame, base_frame, to_scan))
        {
            return false;
        }
        scan = slice_depth(image, *info, to_base, to_scan, depth_slice);
        scan.header.frame_id = frame;
        const auto valid =
            std::count_if(scan.ranges.begin(), scan.ranges.end(), [](float r) { return !std::isnan(r); });
        return receive(name, image.header, get_digest(image.data.data(), image.data.size(), 61),
                       valid < 5 ? "too few points" : "");
    }

    // 只在要倒着走的时候打开后相机
    void switch_back_camera(bool on)
    {
        look_back = on;
        if (on && !back_sub_)
        {
            monitors["back_camera"].reset();
            back_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "camera_back/camera_info", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { back_info = msg; });
            back_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                "camera_back/depth/image", rclcpp::BestAvailableQoS().keep_last(2),
                std::bind(&SensorGuard::back_cb, this, std::placeholders::_1));
        }
        else if (!on && back_sub_)
        {
            back_sub_.reset();
            back_info_sub_.reset();
        }
    }

    void image_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        // 车不动时画面本来就可能一样，只在车动的时候看有没有卡死
        const uint64_t digest = get_digest(msg->data.data(), msg->data.size(), 61);
        receive("camera", msg->header, moving ? digest : ++image_count);
    }

    void imu_cb(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
    {
        const auto& a = msg->linear_acceleration;
        const double values[6] = {
            a.x, a.y, a.z, msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z};
        const double norm = std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
        const bool finite = std::isfinite(norm);
        if (finite)
        {
            mean_acc += 0.02 * (norm - mean_acc);
        }
        const bool valid = finite && norm > 3.0 && norm < 30.0 && std::fabs(mean_acc - 9.81) < 1.5;
        receive("imu", msg->header, get_digest(values, sizeof(values)), valid ? "" : "acceleration is not about 1 g");
    }

    void baro_cb(const sensor_msgs::msg::FluidPressure::ConstSharedPtr msg)
    {
        const double pressure = msg->fluid_pressure;
        const bool valid = pressure > 50000.0 && pressure < 110000.0 &&
                           (last_pressure == 0.0 || std::fabs(pressure - last_pressure) < 100.0);
        last_pressure = std::isfinite(pressure) ? pressure : 0.0;
        receive("barometer", msg->header, get_digest(&pressure, sizeof(pressure)),
                valid ? "" : "pressure is out of range or jumps");
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const double time = get_time();
        const double dt = std::clamp(time - odom_time, 0.0, 0.5);
        odom_time = time;
        robot = {msg->pose.pose.position.x, msg->pose.pose.position.y, tf2::getYaw(msg->pose.pose.orientation)};
        const double v = msg->twist.twist.linear.x;
        const double w = msg->twist.twist.angular.z;
        const double values[4] = {msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.orientation.z,
                                  msg->pose.pose.orientation.w};
        moving = std::fabs(v) > 0.05 || std::fabs(w) > 0.1;

        // 让它走，它却说没有动：编码器坏了，或者车被卡住了，都不能再走
        const bool commanded = std::fabs(sent_vel.linear.x) > 0.1 || std::fabs(sent_vel.angular.z) > 0.3;
        const bool responding = std::fabs(v) > 0.01 || std::fabs(w) > 0.02;
        no_response_time = commanded && !responding ? no_response_time + dt : 0.0;
        if (no_response_time > 2.0)
        {
            distrust_until = time + 8.0;
        }
        std::string reason;
        if (time < distrust_until)
        {
            reason = "wheels do not respond";
        }
        else if (!std::isfinite(v + w + values[0] + values[1]))
        {
            reason = "not a number";
        }
        else if (has_odom && std::hypot(values[0] - last_x, values[1] - last_y) > 0.5)
        {
            reason = "position jumps";
        }
        last_x = values[0];
        last_y = values[1];
        has_odom = true;
        // 停着的时候里程计本来就不变，只有说自己在动、位置却不变才是卡死
        const uint64_t digest = get_digest(values, sizeof(values));
        receive("odom", msg->header, moving ? digest : ++odom_count, reason);
    }

    void ultrasonic_cb(size_t index, const sensor_msgs::msg::Range::ConstSharedPtr msg)
    {
        ultrasonic_ranges[index] = msg->range;
        ultrasonic_times[index] = get_time();
    }

    bool get_transform(const std::string& target, const std::string& frame, tf2::Transform& transform)
    {
        try
        {
            tf2::fromMsg(tf_buffer_->lookupTransform(target, frame, tf2::TimePointZero).transform, transform);
            return true;
        }
        catch (const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "%s", e.what());
            return false;
        }
    }

    // ---------- 决定用哪个 ----------
    void on_timer()
    {
        const double time = get_time();
        for (auto& [name, monitor] : monitors)
        {
            const SensorState old_state = monitor.get_state();
            const std::string old_detail = monitor.get_detail();
            const SensorState state = monitor.update(time);
            if (state == old_state || !is_used(name))
            {
                continue;
            }
            if (state == SensorState::OK)
            {
                RCLCPP_INFO(this->get_logger(), "Sensor %s is ok.", name.c_str());
            }
            else
            {
                RCLCPP_WARN(this->get_logger(), "Sensor %s fails, %s.", name.c_str(), monitor.get_detail().c_str());
            }
        }

        const bool laser_ok = monitors["laser"].is_ok();
        const bool lidar3d_ok = monitors["lidar3d"].is_ok();
        if (!lidar3d_ok && time - empty_time > 0.5)
        {
            // 代价地图会一直用最后一帧点云，换成空的，免得旧数据把新的障碍物清掉
            empty_time = time;
            sensor_msgs::msg::PointCloud2 empty;
            sensor_msgs::PointCloud2Modifier(empty).setPointCloud2FieldsByString(1, "xyz");
            empty.header.stamp = this->now();
            empty.header.frame_id = base_frame;
            points_pub_->publish(empty);
        }
        if (back_used && time - back_time > 0.5 && time - blank_time > 0.5)
        {
            // 后相机关了、坏了也一样，发一帧什么都不知道的
            blank_time = time;
            sensor_msgs::msg::LaserScan blank = ScanSlice(depth_slice).scan;
            blank.header.stamp = this->now();
            blank.header.frame_id = back_scan_frame;
            publish_back(blank);
        }
        update_backup(laser_ok, lidar3d_ok);
        const Source old_source = source;
        const bool depth_ok = depth_sub_ && monitors["depth"].is_ok();
        source = laser_ok ? LASER : lidar3d_ok ? LIDAR3D : depth_ok ? DEPTH : NO_SOURCE;
        if (source != old_source)
        {
            RCLCPP_WARN(this->get_logger(), "Scan source is %s now.", get_source_name().c_str());
        }

        // 短时间没有数据只是停一下，时间长了才报告不能走
        const bool drivable = source != NO_SOURCE && monitors["odom"].is_ok();
        if (drivable)
        {
            drivable_time = time;
        }
        stopped = !drivable;
        if (stopped)
        {
            send_velocity(geometry_msgs::msg::Twist());
        }
        speed_limit = source == LIDAR3D ? lidar3d_speed : source == DEPTH ? depth_speed : 0.0;
        publish(time);
    }

    // 只有用得到的时候才订阅深度图和超声波，平时不占带宽
    void update_backup(bool laser_ok, bool lidar3d_ok)
    {
        const auto qos = rclcpp::SensorDataQoS();
        const bool need_depth = !laser_ok && !lidar3d_ok;
        if (need_depth && !depth_sub_)
        {
            monitors["depth"].reset();
            info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
                "camera_front/camera_info", qos,
                [this](const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { camera_info = msg; });
            depth_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
                "camera_front/depth/image", rclcpp::BestAvailableQoS().keep_last(2),
                std::bind(&SensorGuard::depth_cb, this, std::placeholders::_1));
        }
        else if (!need_depth && depth_sub_)
        {
            depth_sub_.reset();
            info_sub_.reset();
        }
        if (!laser_ok && ultrasonic_subs_.empty())
        {
            const std::vector<std::string> topics{"ultra_left_front", "ultra_right_front"};
            ultrasonic_ranges.assign(topics.size(), 1e9);
            ultrasonic_times.assign(topics.size(), 0.0);
            for (size_t i = 0; i < topics.size(); ++i)
            {
                ultrasonic_subs_.push_back(this->create_subscription<sensor_msgs::msg::Range>(
                    topics[i], qos,
                    [this, i](const sensor_msgs::msg::Range::ConstSharedPtr msg) { ultrasonic_cb(i, msg); }));
            }
        }
        else if (laser_ok && !ultrasonic_subs_.empty())
        {
            ultrasonic_subs_.clear();
        }
    }

    // ---------- 速度 ----------
    void vel_cb(const geometry_msgs::msg::Twist::ConstSharedPtr msg)
    {
        if (stopped)
        {
            return; // on_timer 会一直发停车指令
        }
        geometry_msgs::msg::Twist vel = *msg;
        if (speed_limit > 0.0 && std::fabs(vel.linear.x) > speed_limit)
        {
            // 线速度和角速度一起减，走的路线不变
            const double scale = speed_limit / std::fabs(vel.linear.x);
            vel.linear.x *= scale;
            vel.angular.z *= scale;
        }
        // 身边有人在走动，线速度和角速度一起减
        const double time = get_time();
        const double dt = std::clamp(time - vel_time, 0.0, 0.2);
        double scale = brake.update(vel.linear.x, vel.angular.z, dt);
        if (look_back)
        {
            scale = std::min(scale, get_back_scale(vel, time, dt));
        }
        vel_time = time;
        vel.linear.x *= scale;
        vel.angular.z *= scale;
        if (scale < 0.3)
        {
            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Someone is close, slow down.");
        }
        for (size_t i = 0; i < ultrasonic_subs_.size(); ++i)
        {
            if (vel.linear.x > 0.0 && get_time() - ultrasonic_times[i] < 0.5 && ultrasonic_ranges[i] < ultrasonic_stop)
            {
                vel.linear.x = 0.0;
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000,
                                     "Ultrasonic stops the robot, %.2f m.", ultrasonic_ranges[i]);
            }
        }
        send_velocity(vel);
    }

    // 倒着走应该降到几成：身后有人走动就慢，看不到身后就几乎停下
    double get_back_scale(const geometry_msgs::msg::Twist& vel, double time, double dt)
    {
        const double v = vel.linear.x;
        const double back_scale = back_brake.update(v, vel.angular.z, dt);
        const double around_scale = around_brake.update(v, vel.angular.z, dt);
        if (v >= 0.0)
        {
            return 1.0;
        }
        const bool back_seen = time - back_time < 0.6;
        const bool around_seen = time - around_time < 0.6;
        if (!back_seen && !around_seen)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 3000, "Cannot see behind, slow down.");
            return blind_speed / std::max(-v, blind_speed);
        }
        return std::min(back_seen ? back_scale : 1.0, around_seen ? around_scale : 1.0);
    }

    void send_velocity(const geometry_msgs::msg::Twist& vel)
    {
        sent_vel = vel;
        vel_pub_->publish(vel);
    }

    // ---------- 发布 ----------
    // 深度图和后相机平时没有订阅，不知道好坏
    bool is_used(const std::string& name) const
    {
        return name == "depth" ? depth_sub_ != nullptr : name != "back_camera" || back_sub_ != nullptr;
    }

    std::string get_source_name() const
    {
        static const char* names[] = {"laser", "lidar3d", "depth", "none"};
        return names[source];
    }

    void publish(double time)
    {
        SensorHealth health;
        health.header.stamp = this->now();
        for (const auto& [name, monitor] : monitors)
        {
            if (!is_used(name))
            {
                continue;
            }
            health.names.push_back(name);
            health.states.push_back(static_cast<uint8_t>(monitor.get_state()));
            health.details.push_back(monitor.get_detail());
        }
        health.scan_source = get_source_name();
        health.speed_limit = speed_limit;
        health.can_move = time - drivable_time < pause_delay;
        health_pub_->publish(health);

        // Nav2 收到限速以后按新的速度规划，每 2 s 重发一次，防止 Nav2 后启动
        if (speed_limit != sent_limit || time - limit_time > 2.0)
        {
            nav2_msgs::msg::SpeedLimit limit;
            limit.header.stamp = this->now();
            limit.percentage = false;
            limit.speed_limit = speed_limit;
            limit_pub_->publish(limit);
            sent_limit = speed_limit;
            limit_time = time;
        }
    }

    // 参数
    std::string base_frame;
    std::string depth_scan_frame;
    std::string back_scan_frame;
    double blind_speed; // 看不到身后时最多倒多快 m/s
    double lidar3d_speed;
    double depth_speed;
    double pause_delay;
    double max_age; // 数据最多晚到多久 s，0 表示不检查
    double ultrasonic_stop;
    SliceParams slice;
    SliceParams depth_slice;

    // 状态
    std::map<std::string, SensorMonitor> monitors;
    Source source = NO_SOURCE;
    double empty_time = 0.0; // 上次发空点云的时间
    bool look_back = false;  // 要倒着走，看着身后
    bool back_used = false;  // 用后相机看到过身后
    double back_time = -1e9; // 上次用后相机看到身后的时间
    double around_time = -1e9;
    double blank_time = 0.0;
    bool stopped = true;
    double speed_limit = 0.0;
    double sent_limit = -1.0;
    double limit_time = 0.0;
    double drivable_time = -1e9;
    double mean_acc = 9.81;
    double last_pressure = 0.0;
    double odom_time = 0.0;
    double no_response_time = 0.0;
    double distrust_until = 0.0;
    double last_x = 0.0;
    double last_y = 0.0;
    bool has_odom = false;
    bool moving = false;
    uint64_t image_count = 0;
    uint64_t odom_count = 0;
    geometry_msgs::msg::Twist sent_vel;
    CollisionBrake brake;
    CollisionBrake back_brake;   // 后相机看到的
    CollisionBrake around_brake; // 三维激光那一圈
    double vel_time = 0.0;
    Pose2D robot; // 里程计坐标系
    std::vector<double> ultrasonic_ranges;
    std::vector<double> ultrasonic_times;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr back_info;

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr points_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr around_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr back_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr back_points_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vel_pub_;
    rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr limit_pub_;
    rclcpp::Publisher<SensorHealth>::SharedPtr health_pub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr laser_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar3d_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr look_back_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr back_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr back_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr baro_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vel_sub_;
    std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> ultrasonic_subs_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorGuard>("sensor_guard"));
    rclcpp::shutdown();
    return 0;
}
