#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rmf_lift_msgs/msg/lift_request.hpp"
#include "rmf_lift_msgs/msg/lift_state.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "xju_interfaces/srv/set_fault.hpp"

using namespace std::chrono_literals;
using LiftRequest = rmf_lift_msgs::msg::LiftRequest;
using LiftState = rmf_lift_msgs::msg::LiftState;
using SetFault = xju_interfaces::srv::SetFault;

/*
    传感器故障注入：仿真的原始数据在 sim/ 下面，经过这个节点再发给机器人
    ---平时原样转发。用服务 set_fault 可以让某个传感器断流、卡死、被挡住、读数偏移、漂移、变吵、按比例变
    ---里程计的 TF 也由它发布，里程计断了以后 TF 跟着断，和真车一样
    ---Gazebo 的深度图没有噪声，停着时一直一模一样，这里加一点，和真的深度相机一样
    ---相机这样的大话题，没有人订阅时不转发，Gazebo 也就不渲染
    ---和电梯的通信也经过这里：电梯的状态、机器人的请求，可以断掉、卡住、报错楼层
*/
class SensorFault: public rclcpp::Node
{
    struct Fault
    {
        std::string mode = "none";
        double value = 0.0;
        rclcpp::Time start{0, 0, RCL_ROS_TIME};
    };

    // 一个转发的话题
    template <typename MsgT>
    struct Channel
    {
        std::string sensor;
        typename rclcpp::Publisher<MsgT>::SharedPtr pub_;
        typename rclcpp::Subscription<MsgT>::SharedPtr sub_;
        std::unique_ptr<MsgT> last;
    };

public:
    SensorFault(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a SensorFault.");
        this->declare_parameter("odom_frame", "odom");
        this->declare_parameter("base_frame", "base_link");
        odom_frame = this->get_parameter("odom_frame").as_string();
        base_frame = this->get_parameter("base_frame").as_string();
        this->declare_parameter("depth_noise", 0.003);
        const double depth_noise = this->get_parameter("depth_noise").as_double();
        for (auto& scale : depth_scales)
        {
            scale = static_cast<float>(1.0 + get_noise(depth_noise));
        }
        for (const auto& sensor :
             {"laser", "lidar3d", "camera", "back_camera", "imu", "barometer", "odom", "ultrasonic", "lift"})
        {
            faults[sensor] = Fault();
        }
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

        add_channel(laser, "laser", "sim/scan", "scan_front");
        add_channel(lidar3d, "lidar3d", "sim/vlp_points", "vlp_points");
        add_channel(imu, "imu", "sim/imu", "imu");
        add_channel(barometer, "barometer", "sim/air_pressure", "air_pressure");
        add_channel(odom, "odom", "sim/wheel_odom", "odom");
        // 下面几个有人订阅时才转发
        add_channel(image, "camera", "sim/camera_front/image", "camera_front/image", true);
        add_channel(depth, "camera", "sim/camera_front/depth/image", "camera_front/depth/image", true);
        add_channel(info, "camera", "sim/camera_front/camera_info", "camera_front/camera_info", true);
        add_channel(back_image, "back_camera", "sim/camera_back/image", "camera_back/image", true);
        add_channel(back_depth, "back_camera", "sim/camera_back/depth/image", "camera_back/depth/image", true);
        add_channel(back_info, "back_camera", "sim/camera_back/camera_info", "camera_back/camera_info", true);
        for (const auto& side : {"left_front", "left_back", "right_back", "right_front"})
        {
            ultrasonics.push_back(std::make_shared<Channel<sensor_msgs::msg::Range>>());
            add_channel(*ultrasonics.back(), "ultrasonic", std::string("sim/ultra_") + side,
                        std::string("ultra_") + side, true);
        }
        lift_state_pub_ = this->create_publisher<LiftState>("lift_states", 10);
        lift_request_pub_ = this->create_publisher<LiftRequest>("sim/lift_requests", 10);
        lift_state_sub_ = this->create_subscription<LiftState>(
            "sim/lift_states", 10, std::bind(&SensorFault::lift_state_cb, this, std::placeholders::_1));
        lift_request_sub_ = this->create_subscription<LiftRequest>(
            "lift_requests", 10, std::bind(&SensorFault::lift_request_cb, this, std::placeholders::_1));
        timer_ = this->create_wall_timer(500ms, std::bind(&SensorFault::on_timer, this));
        service_ = this->create_service<SetFault>(
            "set_fault", std::bind(&SensorFault::handle_set_fault, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    template <typename MsgT>
    void add_channel(Channel<MsgT>& channel, const std::string& sensor, const std::string& input,
                     const std::string& output, bool lazy = false)
    {
        channel.sensor = sensor;
        channel.pub_ = this->create_publisher<MsgT>(output, 5);
        const auto subscribe = [this, &channel, input]()
        {
            channel.sub_ = this->create_subscription<MsgT>(
                input, 5, [this, &channel](std::unique_ptr<MsgT> msg) { relay(channel, std::move(msg)); });
        };
        if (!lazy)
        {
            subscribe();
            return;
        }
        lazy_updates.push_back(
            [&channel, subscribe]()
            {
                const bool needed = channel.pub_->get_subscription_count() > 0;
                if (needed && !channel.sub_)
                {
                    subscribe();
                }
                else if (!needed && channel.sub_)
                {
                    channel.sub_.reset();
                }
            });
    }

    void on_timer()
    {
        for (const auto& update : lazy_updates)
        {
            update();
        }
    }

    template <typename MsgT>
    void relay(Channel<MsgT>& channel, std::unique_ptr<MsgT> msg)
    {
        const Fault& fault = faults[channel.sensor];
        if (fault.mode == "drop")
        {
            return;
        }
        if (fault.mode == "freeze")
        {
            // 内容不变，时间戳照常更新，驱动卡死时就是这样
            if (channel.last)
            {
                channel.last->header.stamp = msg->header.stamp;
            }
            else
            {
                channel.last = std::move(msg);
            }
            after_publish(*channel.last);
            channel.pub_->publish(*channel.last);
            return;
        }
        channel.last.reset();
        add_noise(*msg);
        if (fault.mode != "none")
        {
            // 漂移随时间越来越大，其他的固定不变
            const double scale =
                fault.mode == "drift" ? (rclcpp::Time(msg->header.stamp) - fault.start).seconds() : 1.0;
            disturb(*msg, fault.mode, fault.value * scale);
        }
        after_publish(*msg);
        channel.pub_->publish(std::move(msg));
    }

    template <typename MsgT>
    void add_noise(MsgT&)
    {
    }

    // 只处理深度图。噪声事先算好一张表，每帧从不同的地方开始用，比逐个像素生成快得多
    void add_noise(sensor_msgs::msg::Image& msg)
    {
        if (msg.encoding != "32FC1")
        {
            return;
        }
        auto* depths = reinterpret_cast<float*>(msg.data.data());
        const size_t start = random();
        for (size_t i = 0; i < msg.data.size() / sizeof(float); ++i)
        {
            depths[i] *= depth_scales[(start + i) % depth_scales.size()];
        }
    }

    // 读数乘上 value，或者加上偏移、噪声
    double change(double reading, const std::string& mode, double value)
    {
        return mode == "scale" ? reading * value : mode == "noise" ? reading + get_noise(value) : reading + value;
    }

    double get_noise(double std)
    {
        return std::normal_distribution<double>(0.0, std)(random);
    }

    void disturb(sensor_msgs::msg::LaserScan& msg, const std::string& mode, double value)
    {
        for (auto& range : msg.ranges)
        {
            range = mode == "block" ? 0.05F : static_cast<float>(change(range, mode, value));
        }
    }

    void disturb(sensor_msgs::msg::PointCloud2& msg, const std::string& mode, double value)
    {
        if (mode == "block")
        {
            msg.width = 0;
            msg.height = 1;
            msg.row_step = 0;
            msg.data.clear();
            return;
        }
        for (sensor_msgs::PointCloud2Iterator<float> x(msg, "x"); x != x.end(); ++x)
        {
            *x = static_cast<float>(change(*x, mode, value));
        }
    }

    void disturb(sensor_msgs::msg::Imu& msg, const std::string& mode, double value)
    {
        if (mode != "block")
        {
            msg.linear_acceleration.z = change(msg.linear_acceleration.z, mode, value);
        }
    }

    void disturb(sensor_msgs::msg::FluidPressure& msg, const std::string& mode, double value)
    {
        if (mode != "block")
        {
            msg.fluid_pressure = change(msg.fluid_pressure, mode, value);
        }
    }

    void disturb(nav_msgs::msg::Odometry& msg, const std::string& mode, double value)
    {
        if (mode != "block")
        {
            msg.twist.twist.linear.x = change(msg.twist.twist.linear.x, mode, value);
        }
    }

    void disturb(sensor_msgs::msg::Image& msg, const std::string& mode, double)
    {
        if (mode == "block")
        {
            std::fill(msg.data.begin(), msg.data.end(), 0);
        }
    }

    void disturb(sensor_msgs::msg::CameraInfo&, const std::string&, double)
    {
    }

    void disturb(sensor_msgs::msg::Range& msg, const std::string& mode, double value)
    {
        msg.range = mode == "block" ? msg.min_range : static_cast<float>(change(msg.range, mode, value));
    }

    template <typename MsgT>
    void after_publish(const MsgT&)
    {
    }

    // 里程计除了话题，还要发布 TF
    void after_publish(nav_msgs::msg::Odometry& msg)
    {
        msg.header.frame_id = odom_frame;
        msg.child_frame_id = base_frame;
        geometry_msgs::msg::TransformStamped ts;
        ts.header = msg.header;
        ts.child_frame_id = base_frame;
        ts.transform.translation.x = msg.pose.pose.position.x;
        ts.transform.translation.y = msg.pose.pose.position.y;
        ts.transform.rotation = msg.pose.pose.orientation;
        tf_broadcaster_->sendTransform(ts);
    }

    // ---------- 和电梯的通信 ----------
    void lift_state_cb(const LiftState::ConstSharedPtr msg)
    {
        const Fault& fault = faults["lift"];
        if (fault.mode == "drop")
        {
            return;
        }
        if (fault.mode != "freeze" || lift_state.lift_name.empty())
        {
            lift_state = *msg; // 卡住时连时间都不变，一直是最后一条
        }
        LiftState state = lift_state;
        if (fault.mode == "bias")
        {
            // 报告的楼层差几层
            const auto& names = state.available_floors;
            const auto it = std::find(names.begin(), names.end(), state.current_floor);
            const auto index = std::clamp<int64_t>(it - names.begin() + std::lround(fault.value), 0,
                                                   static_cast<int64_t>(names.size()) - 1);
            state.current_floor = names[static_cast<size_t>(index)];
        }
        lift_state_pub_->publish(state);
    }

    void lift_request_cb(const LiftRequest::ConstSharedPtr msg)
    {
        if (faults["lift"].mode != "drop" && faults["lift"].mode != "freeze")
        {
            lift_request_pub_->publish(*msg);
        }
    }

    void handle_set_fault(const SetFault::Request::SharedPtr request, SetFault::Response::SharedPtr response)
    {
        static const std::vector<std::string> modes{"none", "drop",  "freeze", "block",
                                                    "bias", "drift", "noise",  "scale"};
        response->success = false;
        if (std::find(modes.begin(), modes.end(), request->mode) == modes.end())
        {
            response->message = "Unknown mode " + request->mode + ".";
            return;
        }
        if (request->sensor != "all" && faults.count(request->sensor) == 0)
        {
            response->message = "Unknown sensor " + request->sensor + ".";
            return;
        }
        for (auto& [sensor, fault] : faults)
        {
            if (request->sensor == "all" || request->sensor == sensor)
            {
                fault.mode = request->mode;
                fault.value = request->value;
                fault.start = this->now();
            }
        }
        response->success = true;
        response->message = request->sensor + ": " + request->mode;
        RCLCPP_WARN(this->get_logger(), "Set fault, %s, value %.2f.", response->message.c_str(), request->value);
    }

    std::string odom_frame;
    std::string base_frame;
    std::map<std::string, Fault> faults;
    std::vector<std::function<void()>> lazy_updates;
    std::mt19937 random{1};
    std::array<float, 8191> depth_scales;

    Channel<sensor_msgs::msg::LaserScan> laser;
    Channel<sensor_msgs::msg::PointCloud2> lidar3d;
    Channel<sensor_msgs::msg::Imu> imu;
    Channel<sensor_msgs::msg::FluidPressure> barometer;
    Channel<nav_msgs::msg::Odometry> odom;
    Channel<sensor_msgs::msg::Image> image;
    Channel<sensor_msgs::msg::Image> depth;
    Channel<sensor_msgs::msg::CameraInfo> info;
    Channel<sensor_msgs::msg::Image> back_image;
    Channel<sensor_msgs::msg::Image> back_depth;
    Channel<sensor_msgs::msg::CameraInfo> back_info;
    std::vector<std::shared_ptr<Channel<sensor_msgs::msg::Range>>> ultrasonics;
    LiftState lift_state; // 最近一条
    rclcpp::Publisher<LiftState>::SharedPtr lift_state_pub_;
    rclcpp::Publisher<LiftRequest>::SharedPtr lift_request_pub_;
    rclcpp::Subscription<LiftState>::SharedPtr lift_state_sub_;
    rclcpp::Subscription<LiftRequest>::SharedPtr lift_request_sub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::Service<SetFault>::SharedPtr service_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<SensorFault>("sensor_fault"));
    rclcpp::shutdown();
    return 0;
}
