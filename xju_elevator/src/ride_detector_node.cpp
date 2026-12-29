#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/fluid_pressure.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "xju_elevator/frame_timer.hpp"
#include "xju_elevator/ride_estimator.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/ride_state.hpp"
#include "xju_interfaces/msg/sensor_health.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using FloorState = xju_interfaces::msg::FloorState;
using RideState = xju_interfaces::msg::RideState;
using SensorHealth = xju_interfaces::msg::SensorHealth;

/*
    升降检测：用 IMU 和气压计判断电梯在不在动，停稳以后给出高度变化
    ---启动以后要静止 2 s 标定重力
    ---传感器好坏听 sensor_health 的，坏了自动换另一个，见 ride_estimator.hpp
    ---这里只整理数据：加速度投影到竖直方向，去掉不能用的读数，算出两帧隔了多久
*/
class RideDetector: public rclcpp::Node
{
public:
    RideDetector(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a RideDetector.");
        ImmRideDetector::Params imm;
        imm.calib_time = this->declare_parameter("calib_time", imm.calib_time);
        imm.pa_per_meter = this->declare_parameter("pa_per_meter", imm.pa_per_meter);
        imm.min_height = this->declare_parameter("min_height", imm.min_height);
        imm.max_ride_time = this->declare_parameter("max_ride_time", imm.max_ride_time);
        imm.acc_noise = this->declare_parameter("acc_noise", imm.acc_noise);
        imm.baro_noise = this->declare_parameter("baro_noise", imm.baro_noise);
        imm.baro_lag = this->declare_parameter("baro_lag", imm.baro_lag);
        imm.baro_scale_error = this->declare_parameter("baro_scale_error", imm.baro_scale_error);
        imm.disagree_height = this->declare_parameter("disagree_height", imm.disagree_height);
        const double height = get_building_height();
        imm.max_travel = height > 0.0 ? 1.1 * height + 3.0 : 0.0;
        BaroRideDetector::Params baro;
        baro.pa_per_meter = imm.pa_per_meter;
        baro.min_height = imm.min_height;
        baro.max_ride_time = imm.max_ride_time;
        baro.noise = imm.baro_noise;
        baro.scale_error = imm.baro_scale_error;
        estimator = RideEstimator(imm, baro);
        pa_per_meter = imm.pa_per_meter;
        still_time = this->declare_parameter("still_time", 0.5);
        still_speed = this->declare_parameter("still_speed", 0.02);
        still_turn = this->declare_parameter("still_turn", 0.05);
        motion_time = get_time();

        const auto qos = rclcpp::SensorDataQoS();
        state_pub_ = this->create_publisher<RideState>("elevator/ride_state", rclcpp::QoS(1).transient_local());
        debug_pub_ = this->create_publisher<std_msgs::msg::Float32MultiArray>("elevator/ride_debug", 10);
        health_sub_ =
            this->create_subscription<SensorHealth>("sensor_health", rclcpp::QoS(1).transient_local(),
                                                    std::bind(&RideDetector::health_cb, this, std::placeholders::_1));
        floor_sub_ = this->create_subscription<FloorState>("elevator/floor_state", rclcpp::QoS(1).transient_local(),
                                                           [this](const FloorState::ConstSharedPtr msg)
                                                           { in_cabin = msg->in_cabin; });
        door_sub_ = this->create_subscription<std_msgs::msg::String>(
            "elevator/door", rclcpp::QoS(1).transient_local(), [this](const std_msgs::msg::String::ConstSharedPtr msg)
            { estimator.set_door(get_time(), msg->data == "open", msg->data == "closed"); });
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", qos, std::bind(&RideDetector::odom_cb, this, std::placeholders::_1));
        imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
            "imu", qos, std::bind(&RideDetector::imu_cb, this, std::placeholders::_1));
        baro_sub_ = this->create_subscription<sensor_msgs::msg::FluidPressure>(
            "air_pressure", qos, std::bind(&RideDetector::baro_cb, this, std::placeholders::_1));
        timer_ = rclcpp::create_timer(this, this->get_clock(), 100ms, std::bind(&RideDetector::publish, this));
    }

private:
    static constexpr double MAX_ACC = 50.0; // 比它还大的加速度是坏数据 m/s^2

    // 判断升降时用的时间，只看过了多久。电脑对时会让系统时间跳，所以真车上用不受影响的时钟
    double get_time()
    {
        return this->get_clock()->ros_time_is_active() ? this->now().seconds() : steady_clock.now().seconds();
    }

    // 整栋楼有多高 m。算出来的升降比它还多，就是哪里错了。没有楼层表时返回 0
    double get_building_height()
    {
        double lowest = 0.0;
        double highest = 0.0;
        for (const auto& name : this->declare_parameter("floors", std::vector<std::string>{}))
        {
            const double height = this->declare_parameter(name + ".height", 0.0);
            lowest = std::min(lowest, height);
            highest = std::max(highest, height);
        }
        return highest - lowest;
    }

    void health_cb(const SensorHealth::ConstSharedPtr msg)
    {
        SensorState imu = SensorState::LOST;
        SensorState baro = SensorState::LOST;
        for (size_t i = 0; i < std::min(msg->names.size(), msg->states.size()); ++i)
        {
            const auto state = static_cast<SensorState>(msg->states[i]);
            imu = msg->names[i] == "imu" ? state : imu;
            baro = msg->names[i] == "barometer" ? state : baro;
        }
        estimator.set_health(get_time(), imu, baro);
        check_events();
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const auto& t = msg->twist.twist;
        if (std::hypot(t.linear.x, t.linear.y) > still_speed || std::fabs(t.angular.z) > still_turn)
        {
            motion_time = get_time();
        }
    }

    void imu_cb(const sensor_msgs::msg::Imu::ConstSharedPtr msg)
    {
        const auto& a = msg->linear_acceleration;
        if (!(std::fabs(a.x) < MAX_ACC && std::fabs(a.y) < MAX_ACC && std::fabs(a.z) < MAX_ACC))
        {
            return; // 混进一个 NaN，后面就全错了。扔掉它，下一帧的 dt 自然把这段时间补上
        }
        const double time = get_time();
        const double now = this->now().seconds();
        const bool has_stamp = msg->header.stamp.sec != 0 || msg->header.stamp.nanosec != 0;
        const double dt = imu_timer.get_dt(has_stamp ? rclcpp::Time(msg->header.stamp).seconds() : now, now,
                                           steady_clock.now().seconds(), this->get_clock()->ros_time_is_active());
        if (dt <= 0.0)
        {
            return;
        }
        const auto& w = msg->angular_velocity;
        // 被推动、被抬起来，里程计不一定知道，陀螺仪知道
        if (std::sqrt(w.x * w.x + w.y * w.y + w.z * w.z) > 3.0 * still_turn)
        {
            motion_time = time;
        }
        estimator.add_imu(time, dt, get_vertical_acc(*msg, dt), time - motion_time > still_time, in_cabin);
        check_events();

        std_msgs::msg::Float32MultiArray debug;
        const auto& imm = estimator.get_imm();
        debug.data = {static_cast<float>(imm.get_acceleration()), static_cast<float>(estimator.get_velocity()),
                      static_cast<float>(imm.get_probabilities()[0]), static_cast<float>(imm.get_probabilities()[1]),
                      static_cast<float>(imm.get_probabilities()[2])};
        debug_pub_->publish(debug);
    }

    void baro_cb(const sensor_msgs::msg::FluidPressure::ConstSharedPtr msg)
    {
        const double pressure = msg->fluid_pressure;
        if (!(pressure > 30000.0 && pressure < 120000.0))
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Pressure %.1f is not possible, is it in Pa?", pressure);
            return;
        }
        const double time = get_time();
        if (pressure == last_pressure && time - pressure_time < 0.1)
        {
            return; // 有的驱动发得比芯片更新快，同一个读数连发几次，只能算一次
        }
        last_pressure = pressure;
        pressure_time = time;
        estimator.add_pressure(time, pressure, in_cabin);
        check_events();
    }

    // 把加速度投影到竖直方向
    double get_vertical_acc(const sensor_msgs::msg::Imu& msg, double dt)
    {
        const auto& a = msg.linear_acceleration;
        const auto& q = msg.orientation;
        const double n = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
        if (msg.orientation_covariance[0] >= 0.0 && std::fabs(n - 1.0) < 0.1)
        {
            return (2.0 * (q.x * q.z - q.w * q.y) * a.x + 2.0 * (q.y * q.z + q.w * q.x) * a.y) / n +
                   (1.0 - 2.0 * (q.x * q.x + q.y * q.y) / n) * a.z;
        }
        // IMU 不给姿态时，用缓慢平均的加速度方向当作竖直方向。电梯的加速度和重力在一条线上，不会带偏它
        const double values[3] = {a.x, a.y, a.z};
        double length = 0.0;
        double dot = 0.0;
        for (int i = 0; i < 3; ++i)
        {
            gravity[i] = has_gravity ? gravity[i] + dt / (2.0 + dt) * (values[i] - gravity[i]) : values[i];
            length += gravity[i] * gravity[i];
            dot += gravity[i] * values[i];
        }
        has_gravity = true;
        return dot / std::max(std::sqrt(length), 1.0);
    }

    // 状态变了立刻发布，不等定时器
    void check_events()
    {
        const bool calibrated = estimator.get_imm().is_calibrated();
        if (calibrated && !was_calibrated)
        {
            const auto& calibrator = estimator.get_imm().get_calibrator();
            RCLCPP_INFO(this->get_logger(), "Calibrated, gravity %.3f m/s2, noise %.3f, %.2f Pa per meter.",
                        calibrator.get_gravity(), calibrator.get_noise(),
                        get_pa_per_meter(pa_per_meter, last_pressure));
        }
        was_calibrated = calibrated;
        const auto state = estimator.get_state();
        if (state != last_state)
        {
            if (state == RideEstimator::State::RIDING)
            {
                RCLCPP_INFO(this->get_logger(), "The elevator goes %s, by %s.",
                            estimator.get_direction() > 0 ? "up" : "down", estimator.get_source().c_str());
            }
            else if (state == RideEstimator::State::UNKNOWN)
            {
                RCLCPP_WARN(this->get_logger(), "No sensor can tell whether the elevator moves.");
            }
        }
        if (estimator.get_ride_count() != last_count)
        {
            const RideResult& r = estimator.get_result();
            RCLCPP_INFO(this->get_logger(), "The elevator stops, height %.2f m, std %.2f, imu %.2f, barometer %.2f. %s",
                        r.height, r.height_std, r.height_imu, r.height_baro, r.note.c_str());
        }
        if (state != last_state || estimator.get_ride_count() != last_count)
        {
            last_state = state;
            last_count = estimator.get_ride_count();
            publish();
        }
    }

    void publish()
    {
        RideState msg;
        msg.header.stamp = this->now();
        msg.state = static_cast<uint8_t>(estimator.get_state());
        msg.source = estimator.get_source();
        msg.direction = static_cast<int8_t>(estimator.get_direction());
        msg.velocity = static_cast<float>(estimator.get_velocity());
        const RideResult& result = estimator.get_result();
        msg.ride_count = estimator.get_ride_count();
        msg.height = static_cast<float>(result.height);
        msg.height_std = static_cast<float>(result.height_std);
        msg.height_imu = static_cast<float>(result.height_imu);
        msg.height_baro = static_cast<float>(result.height_baro);
        msg.reliable = result.note.empty();
        msg.note = result.note;
        state_pub_->publish(msg);
    }

    RideEstimator estimator;
    double pa_per_meter;
    double still_time;
    double still_speed;
    double still_turn;
    double motion_time;
    bool in_cabin = false;
    rclcpp::Clock steady_clock{RCL_STEADY_TIME};
    FrameTimer imu_timer;
    double gravity[3] = {0.0, 0.0, 9.81};
    bool has_gravity = false;
    bool was_calibrated = false;
    double last_pressure = 0.0;
    double pressure_time = 0.0;
    RideEstimator::State last_state = RideEstimator::State::UNKNOWN;
    unsigned int last_count = 0;

    rclcpp::Publisher<RideState>::SharedPtr state_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr debug_pub_;
    rclcpp::Subscription<SensorHealth>::SharedPtr health_sub_;
    rclcpp::Subscription<FloorState>::SharedPtr floor_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr door_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::FluidPressure>::SharedPtr baro_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RideDetector>("ride_detector"));
    rclcpp::shutdown();
    return 0;
}
