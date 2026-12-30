#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "ament_index_cpp/get_package_share_directory.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "nav2_msgs/srv/load_map.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/string.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "xju_elevator/floor_estimator.hpp"
#include "xju_elevator/floor_table.hpp"
#include "xju_elevator/scan_matcher.hpp"
#include "xju_interfaces/msg/elevator_car.hpp"
#include "xju_interfaces/msg/floor_state.hpp"
#include "xju_interfaces/msg/ride_state.hpp"
#include "xju_interfaces/msg/sensor_health.hpp"
#include "xju_interfaces/srv/set_floor.hpp"

using namespace std::chrono_literals;
using namespace xju_elevator;
using ClearEntireCostmap = nav2_msgs::srv::ClearEntireCostmap;
using ElevatorCar = xju_interfaces::msg::ElevatorCar;
using FloorState = xju_interfaces::msg::FloorState;
using LoadMap = nav2_msgs::srv::LoadMap;
using RideState = xju_interfaces::msg::RideState;
using SensorHealth = xju_interfaces::msg::SensorHealth;
using SetFloor = xju_interfaces::srv::SetFloor;

/*
    楼层管理：判断在哪一层，换地图，保证换图以后定位是对的
    ---电梯停稳，按高度变化判断楼层；能和电梯通信时，和它报告的楼层互相核对
       门开了，再用楼层标签和激光核对，几种证据合在一起算概率
    ---概率够高就换地图：map_server 换图，用激光在轿厢里对准位姿，发 initialpose 给 AMCL，清空代价地图
    ---IMU 和气压计都坏了，就用电梯报告的楼层；通信也断了，就等门开了用标签和激光判断
    ---平时一直检查激光和地图吻不吻合，定位跑偏了用激光重新对准
*/
class FloorManager: public rclcpp::Node
{
public:
    FloorManager(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a FloorManager.");
        size = load_elevator_size(*this);
        floors = load_floors(*this);
        global_frame = this->declare_parameter("global_frame", "map");
        base_frame = this->declare_parameter("base_frame", "base_link");
        camera_frame = this->declare_parameter("camera_frame", "camera_front_link");
        inside_margin = this->declare_parameter("inside_margin", 0.25);
        min_probability = this->declare_parameter("min_probability", 0.95);
        check_duration = this->declare_parameter("check_duration", 5.0);
        min_trip_time = this->declare_parameter("min_trip_time", 4.0);
        load_timeout = this->declare_parameter("load_timeout", 5.0);
        load_retries = this->declare_parameter("load_retries", 3);
        tag_timeout = this->declare_parameter("tag_timeout", 0.6);
        tag_distance = this->declare_parameter("tag_distance", 5.0);
        use_tag = this->declare_parameter("use_tag", true);
        use_laser = this->declare_parameter("use_laser", true);
        use_elevator = this->declare_parameter("use_elevator", true);
        lost_score = this->declare_parameter("lost_score", 0.4);

        current = find_floor(floors, this->declare_parameter("initial_floor", floors.front().name));
        if (current < 0)
        {
            throw std::runtime_error("initial_floor is not in floors.");
        }
        load_maps(this->declare_parameter("map_dir", ""));
        std::vector<double> heights;
        for (const auto& floor : floors)
        {
            heights.push_back(floor.height);
        }
        estimator = FloorEstimator(heights, FloorEstimator::Params());
        estimator.set_floor(current, 0.999, "start");

        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
        const auto latched = rclcpp::QoS(1).transient_local();
        state_pub_ = this->create_publisher<FloorState>("elevator/floor_state", latched);
        pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("initialpose", 1);
        load_client_ = this->create_client<LoadMap>("map_server/load_map");
        clear_global_client_ = this->create_client<ClearEntireCostmap>("global_costmap/clear_entirely_global_costmap");
        clear_local_client_ = this->create_client<ClearEntireCostmap>("local_costmap/clear_entirely_local_costmap");
        ride_sub_ = this->create_subscription<RideState>(
            "elevator/ride_state", latched, std::bind(&FloorManager::ride_cb, this, std::placeholders::_1));
        door_sub_ = this->create_subscription<std_msgs::msg::String>(
            "elevator/door", latched, std::bind(&FloorManager::door_cb, this, std::placeholders::_1));
        car_sub_ = this->create_subscription<ElevatorCar>(
            "elevator/car_state", latched, std::bind(&FloorManager::car_cb, this, std::placeholders::_1));
        health_sub_ = this->create_subscription<SensorHealth>(
            "sensor_health", latched, std::bind(&FloorManager::health_cb, this, std::placeholders::_1));
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
            "scan", rclcpp::SensorDataQoS(), std::bind(&FloorManager::scan_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", rclcpp::SensorDataQoS(), std::bind(&FloorManager::odom_cb, this, std::placeholders::_1));
        floor_service_ = this->create_service<SetFloor>(
            "elevator/set_floor",
            std::bind(&FloorManager::handle_set_floor, this, std::placeholders::_1, std::placeholders::_2));
        close_time = get_time();
        timer_ = rclcpp::create_timer(this, this->get_clock(), 100ms, std::bind(&FloorManager::on_timer, this));
    }

private:
    static constexpr size_t MIN_POINTS = 40; // 激光点太少，和地图对照没有意义

    // 各层地图都读进来，用来判断激光和哪一层吻合。换图还是由 map_server 做
    void load_maps(const std::string& dir)
    {
        const std::string map_dir =
            dir.empty() ? ament_index_cpp::get_package_share_directory("xju_slam") + "/map" : dir;
        for (auto& floor : floors)
        {
            if (!floor.map.empty() && floor.map[0] != '/')
            {
                floor.map = map_dir + "/" + floor.map;
            }
            nav_msgs::msg::OccupancyGrid map;
            if (nav2_map_server::loadMapFromYaml(floor.map, map) != nav2_map_server::LOAD_MAP_SUCCESS)
            {
                throw std::runtime_error("Cannot load map " + floor.map);
            }
            matchers.emplace_back(map);
            // 地图里电梯门是开着的，再准备一份门关着的
            std::vector<Point2D> panels;
            for (double y = -size.door_width / 2.0; y <= size.door_width / 2.0; y += 0.02)
            {
                panels.push_back(transform(floor.elevator, {size.get_door_x() + size.cabin_door, y}));
                panels.push_back(transform(floor.elevator, {size.get_door_x() + size.hall_door, y}));
            }
            closed_matchers.emplace_back(map, panels);
            RCLCPP_INFO(this->get_logger(), "Floor %s, height %.2f m, map %s.", floor.name.c_str(), floor.height,
                        floor.map.c_str());
        }
    }

    double get_time() const
    {
        return this->now().seconds();
    }

    // ---------- 输入 ----------
    void ride_cb(const RideState::ConstSharedPtr msg)
    {
        can_feel = msg->state != RideState::UNKNOWN;
        const bool stopped = riding && msg->state != RideState::RIDING;
        riding = msg->state == RideState::RIDING;
        if (!has_ride)
        {
            ride_count = msg->ride_count;
            has_ride = true;
        }
        if (msg->ride_count == ride_count)
        {
            // 刚才还说在动，现在说没有动，又没有给出结果，等门开了重新判断楼层
            ride_unfinished = ride_unfinished || stopped;
            return;
        }
        ride_unfinished = false;
        moved = true;
        car_moved = false;
        // 升降检测只在机器人进了轿厢以后才会开始，所以不用再看位置
        ride_count = msg->ride_count;
        std::vector<double> changes;
        if (msg->reliable)
        {
            changes = {msg->height};
        }
        else
        {
            // 对不上或者丢过数据，有几个用几个，等门开了再用别的办法核对
            for (const double height : {msg->height_imu, msg->height_baro})
            {
                if (std::isfinite(height))
                {
                    changes.push_back(height);
                }
            }
        }
        estimator.move(changes, msg->reliable ? msg->height_std : std::max<double>(msg->height_std, 0.6));
        begin_stop();
        const int best = estimator.get_best();
        RCLCPP_INFO(this->get_logger(), "Height changes %.2f m, floor %s, probability %.3f.", msg->height,
                    floors[best].name.c_str(), estimator.get_probability(best));
        decide();
    }

    void door_cb(const std_msgs::msg::String::ConstSharedPtr msg)
    {
        const std::string old_door = door;
        door = msg->data;
        if (door == old_door)
        {
            return;
        }
        door_time = get_time();
        aligned = false; // 门开了能看到更多东西，等它开完重新对准一次
        if (old_door == "open")
        {
            // 门关上了，或者看不到了
            close_time = door_time;
            moved = false;
        }
        // 没有开着的时间很短，来不及去别的楼层。只有气压计时，门开了两三秒才有结果，不用急
        if (door != "open" || door_time - close_time < min_trip_time || !in_cabin || moved || riding ||
            status == FloorState::SWITCHING)
        {
            return;
        }
        // 门关过又开了，却没有测到升降，或者测到了却没有结果
        if (!can_feel || ride_unfinished)
        {
            ride_unfinished = false;
            RCLCPP_WARN(this->get_logger(), "The door opens again, the floor is unknown.");
            estimator.move({}, 1.0);
            begin_stop();
            decide();
        }
        else
        {
            estimator.doubt(0.03);
            begin_stop();
        }
    }

    void car_cb(const ElevatorCar::ConstSharedPtr msg)
    {
        const bool stopped = car.connected && msg->connected && car.moving && !msg->moving;
        car = *msg;
        if (stopped)
        {
            car_stop_time = get_time();
            car_moved = true;
        }
    }

    // 电梯报告的楼层。要等自己的传感器先给出高度变化，它的结果会把以前的证据都清掉
    void check_elevator(double time)
    {
        if (!use_elevator || !car.connected || car.moving || car.floor < 0 || !in_cabin || riding ||
            status == FloorState::SWITCHING)
        {
            return;
        }
        if (car_moved && !can_feel)
        {
            // 自己感觉不到升降，全靠电梯说
            car_moved = false;
            moved = true;
            estimator.move({}, 1.0);
            begin_stop();
        }
        else if (car_moved && time - car_stop_time > 6.0)
        {
            // 电梯说走过了，自己却一直没有给出结果
            car_moved = false;
            if (!moved && car.floor != current)
            {
                RCLCPP_WARN(this->get_logger(), "The elevator says it is at %s, but I did not feel it move.",
                            car.name.c_str());
                estimator.doubt(0.3); // 光凭电梯说的还不够，要标签或者激光也同意
                begin_stop();
            }
        }
        if (checking && !estimator.is_elevator_used())
        {
            estimator.add_elevator(car.floor);
            if (car.floor != estimator.get_best())
            {
                RCLCPP_WARN(this->get_logger(), "The elevator says it is at %s, but I think it is %s.",
                            car.name.c_str(), floors[estimator.get_best()].name.c_str());
            }
            decide();
        }
    }

    void health_cb(const SensorHealth::ConstSharedPtr msg)
    {
        camera_ok = false;
        for (size_t i = 0; i < msg->names.size(); ++i)
        {
            camera_ok = camera_ok || (msg->names[i] == "camera" && msg->states[i] == SensorHealth::OK);
        }
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const auto& t = msg->twist.twist;
        const auto& p = msg->pose.pose.position;
        const bool jumped = std::hypot(p.x - odom_position.x, p.y - odom_position.y) > 0.3; // 里程计重新启动过
        odom_position = {p.x, p.y};
        if (std::fabs(t.linear.x) > 0.02 || std::fabs(t.angular.z) > 0.05 || jumped)
        {
            motion_time = get_time();
            moved_since_good = true;
            ride_pose_valid = false;
        }
    }

    // 激光点换到机器人坐标系，最多留 240 个
    void scan_cb(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
    {
        Pose2D sensor;
        if (!get_pose(base_frame, msg->header.frame_id, sensor))
        {
            return;
        }
        std::vector<Point2D> all;
        for (size_t i = 0; i < msg->ranges.size(); ++i)
        {
            const double range = msg->ranges[i];
            if (std::isfinite(range) && range >= msg->range_min && range <= msg->range_max)
            {
                const double angle = msg->angle_min + static_cast<double>(i) * msg->angle_increment;
                all.push_back(transform(sensor, {range * std::cos(angle), range * std::sin(angle)}));
            }
        }
        points.clear();
        const double step = std::max(1.0, static_cast<double>(all.size()) / 240.0);
        for (double i = 0.0; i < static_cast<double>(all.size()); i += step)
        {
            points.push_back(all[static_cast<size_t>(i)]);
        }
        all_points = std::move(all);
        scan_time = get_time();
    }

    void handle_set_floor(const SetFloor::Request::SharedPtr request, SetFloor::Response::SharedPtr response)
    {
        const int floor = find_floor(floors, request->floor);
        response->success = floor >= 0;
        response->message = floor >= 0 ? "Floor is " + request->floor + "." : "Unknown floor " + request->floor + ".";
        if (floor < 0)
        {
            return;
        }
        RCLCPP_INFO(this->get_logger(), "A person says it is floor %s.", request->floor.c_str());
        estimator.set_floor(floor, 0.999, "person");
        checking = false;
        if (status == FloorState::SWITCHING)
        {
            return; // 换完以后 decide 会再比较一次
        }
        decide();
    }

    // ---------- 主循环 ----------
    void on_timer()
    {
        const double time = get_time();
        update_pose();
        if (status == FloorState::SWITCHING)
        {
            update_switch(time);
        }
        else
        {
            if (checking && in_cabin && door == "open")
            {
                collect_evidence(time);
            }
            check_localization(time);
        }
        check_elevator(time);
        check_camera(time);
        check_unknown(time);
        publish();
    }

    bool get_pose(const std::string& target, const std::string& frame, Pose2D& pose)
    {
        try
        {
            const auto t = tf_buffer_->lookupTransform(target, frame, tf2::TimePointZero).transform;
            pose = {t.translation.x, t.translation.y, tf2::getYaw(t.rotation)};
            return true;
        }
        catch (const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 10000, "%s", e.what());
            return false;
        }
    }

    // 换图期间 TF 还没有对上，保持原来的判断
    void update_pose()
    {
        Pose2D pose;
        if ((status == FloorState::SWITCHING && switch_step < 2) || !get_pose(global_frame, base_frame, pose))
        {
            return;
        }
        // 发给 AMCL 的位姿要等它收到下一帧激光才生效。激光全坏了的时候会等很久，这期间也保持原来的判断
        if (pose_pending && motion_time < pose_time && std::hypot(pose.x - sent_pose.x, pose.y - sent_pose.y) > 0.3)
        {
            if (get_time() - pose_time > 2.0)
            {
                set_pose(sent_pose, sent_precise);
            }
            return;
        }
        pose_pending = false;
        robot = pose;
        const Pose2D relative = relative_to(floors[current].elevator, robot);
        // 门关着，自己又在门里面，离门再近也是在轿厢里。往里走到一半门就关了时会这样
        in_cabin = size.is_inside(relative, inside_margin) || (door == "closed" && size.is_inside(relative, 0.0));
        if (in_cabin)
        {
            in_elevator = relative;
        }
    }

    // ---------- 判断楼层 ----------
    // 电梯刚停下，重新收集证据
    void begin_stop()
    {
        checking = true;
        check_time = -1.0;
        tag_time = match_time = 0.0;
    }

    void collect_evidence(double time)
    {
        if (check_time < 0.0)
        {
            check_time = time; // 门刚开
        }
        if (use_tag && camera_ok && tag_trusted && !estimator.is_tag_enough() && time - tag_time > 0.4)
        {
            const int floor = find_tag();
            if (floor >= 0)
            {
                tag_time = time;
                estimator.add_tag(floor);
                RCLCPP_INFO(this->get_logger(), "See the tag of floor %s.", floors[floor].name.c_str());
                decide();
            }
        }
        // 没有人按住门时，门开几秒就关，判断得越快越好
        if (checking && use_laser && !estimator.is_match_enough() && time - match_time > 0.3 &&
            time - scan_time < 0.5 && time - check_time > 0.2)
        {
            match_time = time;
            match_floors();
        }
        if (status == FloorState::OK && time - check_time > check_duration)
        {
            checking = false; // 核对过了，没有矛盾
        }
    }

    // 门开着的时间加起来超过 check_duration 还判断不出来，就说明现有的办法都不行
    // 门开一会儿就会关，所以要把几次的时间加在一起
    void check_unknown(double time)
    {
        const double dt = std::clamp(time - unknown_check_time, 0.0, 0.5);
        unknown_check_time = time;
        if (status == FloorState::OK)
        {
            uncertain_time = 0.0;
        }
        else if (status == FloorState::UNCERTAIN && in_cabin && door == "open")
        {
            uncertain_time += dt;
            if (uncertain_time > check_duration)
            {
                status = FloorState::UNKNOWN;
                RCLCPP_WARN(this->get_logger(), "Cannot tell the floor.");
            }
        }
    }

    // 相机最近看到了哪一层的标签，没有返回 -1
    int find_tag()
    {
        for (size_t i = 0; i < floors.size(); ++i)
        {
            // 没有看到过的标签还没有坐标系，直接查会一直报警告
            if (floors[i].tag_frame.empty() || !tf_buffer_->_frameExists(floors[i].tag_frame) ||
                !tf_buffer_->canTransform(camera_frame, floors[i].tag_frame, tf2::TimePointZero))
            {
                continue;
            }
            const auto ts = tf_buffer_->lookupTransform(camera_frame, floors[i].tag_frame, tf2::TimePointZero);
            const auto& t = ts.transform.translation;
            if (get_time() - rclcpp::Time(ts.header.stamp).seconds() < tag_timeout &&
                std::sqrt(t.x * t.x + t.y * t.y + t.z * t.z) < tag_distance)
            {
                return static_cast<int>(i);
            }
        }
        return -1;
    }

    // 门关着还一直能看到外面的楼层标签：画面是旧的，或者位姿不对，把门看错了。先不相信相机，同时检查定位
    // 门刚开一条缝时也能看到，所以要等几秒
    void check_camera(double time)
    {
        if (door != "closed" || find_tag() < 0)
        {
            tag_trusted = tag_trusted || door == "closed";
            tag_since = time;
            tag_conflict = false;
            return;
        }
        if (tag_trusted && time - tag_since > 3.0)
        {
            RCLCPP_WARN(this->get_logger(),
                        "The door is closed but the floor tag is still visible, ignore the camera.");
            tag_trusted = false;
        }
        tag_conflict = time - tag_since > 3.0;
    }

    // 从门口看出去的激光点，和每一层的地图比
    void match_floors()
    {
        std::vector<Point2D> outside;
        for (const auto& point : all_points)
        {
            if (transform(in_elevator, point).x > size.get_door_x() + size.door_outer + 0.1)
            {
                outside.push_back(point);
            }
        }
        if (outside.size() < 15)
        {
            return;
        }
        std::vector<double> scores;
        std::string text;
        for (size_t i = 0; i < floors.size(); ++i)
        {
            const Pose2D pose = compose(floors[i].elevator, in_elevator);
            scores.push_back(matchers[i].search(outside, pose, 0.1, 0.06).score);
            text += " " + floors[i].name + " " + std::to_string(scores.back()).substr(0, 4);
        }
        RCLCPP_INFO(this->get_logger(), "Match the scan with maps,%s.", text.c_str());
        // 都不像，多半是门口站满了人
        if (*std::max_element(scores.begin(), scores.end()) < 0.35)
        {
            return;
        }
        estimator.add_match(scores);
        decide();
    }

    void decide()
    {
        const int best = estimator.get_best();
        if (estimator.get_probability(best) < min_probability)
        {
            if (status == FloorState::OK)
            {
                RCLCPP_WARN(this->get_logger(), "Not sure about the floor, %s, probability %.2f.",
                            floors[best].name.c_str(), estimator.get_probability(best));
            }
            status = status == FloorState::UNKNOWN ? status : FloorState::UNCERTAIN;
            return;
        }
        if (best != current)
        {
            start_switch(best);
        }
        else if (status != FloorState::OK)
        {
            RCLCPP_INFO(this->get_logger(), "It is still floor %s, by %s.", floors[current].name.c_str(),
                        estimator.get_source().c_str());
            status = FloorState::OK;
        }
    }

    // ---------- 换地图 ----------
    void start_switch(int floor)
    {
        RCLCPP_INFO(this->get_logger(), "Switch to floor %s, by %s, probability %.3f.", floors[floor].name.c_str(),
                    estimator.get_source().c_str(), estimator.get_probability(floor));
        status = FloorState::SWITCHING;
        ride_pose = in_elevator;
        ride_pose_valid = in_cabin;
        next = floor;
        switch_step = 0;
        tries = 0;
        request_map();
    }

    void request_map()
    {
        ++tries;
        step_time = get_time();
        if (!load_client_->service_is_ready())
        {
            return; // 等超时以后重试
        }
        auto request = std::make_shared<LoadMap::Request>();
        request->map_url = floors[next].map;
        const int id = ++request_id;
        load_client_->async_send_request(
            request,
            [this, id](rclcpp::Client<LoadMap>::SharedFuture future)
            {
                if (id != request_id || status != FloorState::SWITCHING || switch_step != 0)
                {
                    return; // 已经超时重发了
                }
                if (future.get()->result != LoadMap::Response::RESULT_SUCCESS)
                {
                    RCLCPP_ERROR(this->get_logger(), "Load map failed, result %d.", future.get()->result);
                    return;
                }
                switch_step = 1;
                step_time = get_time();
            });
    }

    void update_switch(double time)
    {
        if (switch_step == 0 && time - step_time > load_timeout)
        {
            if (tries >= load_retries)
            {
                RCLCPP_ERROR(this->get_logger(), "Cannot switch to floor %s.", floors[next].name.c_str());
                status = FloorState::ERROR;
                detail = "load_map fails";
                return;
            }
            RCLCPP_WARN(this->get_logger(), "load_map has no response, try again.");
            request_map();
        }
        else if (switch_step == 1 && time - step_time > 0.5)
        {
            // AMCL 应该已经收到新地图了
            current = next;
            if (in_cabin)
            {
                locate_in_cabin();
            }
            switch_step = 2;
            step_time = time;
        }
        else if (switch_step == 2 && time - step_time > 0.2)
        {
            if (pose_pending && time - step_time < 5.0)
            {
                return; // 定位跟上了才算换好
            }
            clear_costmaps();
            status = FloorState::OK;
            detail.clear();
            lost_time = -1.0;
            has_good_pose = false;
            RCLCPP_INFO(this->get_logger(), "It is floor %s now.", floors[current].name.c_str());
            decide(); // 换图期间有人告诉了别的楼层
        }
    }

    // 激光和现在这一层的地图对照，range 为 0 时只算得分。门开着、关着用不同的地图，state 是 unknown 时两份都试
    ScanMatcher::Match match_map(const Pose2D& pose, double range, double yaw_range, const std::string& state) const
    {
        const auto match = [&](const ScanMatcher& matcher)
        {
            return range > 0.0 ? matcher.search(points, pose, range, yaw_range)
                               : ScanMatcher::Match{pose, matcher.get_score(points, pose)};
        };
        if (state == "open")
        {
            return match(matchers[current]);
        }
        const auto closed = match(closed_matchers[current]);
        if (state == "closed")
        {
            return closed;
        }
        const auto open = match(matchers[current]);
        return open.score > closed.score ? open : closed;
    }

    ScanMatcher::Match match_map(const Pose2D& pose, double range = 0.0, double yaw_range = 0.0) const
    {
        return match_map(pose, range, yaw_range, door);
    }

    // 机器人相对轿厢没有动，新地图里的位姿 = 新楼层的电梯位姿 + 相对位姿，再用激光对准
    // 只在附近找。轿厢里有人，或者只有视野窄的深度相机时，找远了会对到别的地方去
    void locate_in_cabin()
    {
        const Pose2D guess = compose(floors[current].elevator, ride_pose);
        const auto match = match_map(guess, 0.1, 0.1);
        const bool matched = get_time() - scan_time < 1.0 && points.size() >= MIN_POINTS && match.score > 0.6;
        RCLCPP_INFO(this->get_logger(), "Pose in the new map %.2f %.2f %.2f, score %.2f.", match.pose.x, match.pose.y,
                    match.pose.yaw, match.score);
        set_pose(matched ? match.pose : guess, matched);
    }

    void set_pose(const Pose2D& pose, bool precise)
    {
        sent_pose = pose;
        sent_precise = precise;
        pose_time = get_time();
        pose_pending = true;
        geometry_msgs::msg::PoseWithCovarianceStamped msg;
        msg.header.frame_id = global_frame;
        msg.header.stamp = this->now();
        msg.pose.pose.position.x = pose.x;
        msg.pose.pose.position.y = pose.y;
        msg.pose.pose.orientation.z = std::sin(pose.yaw / 2.0);
        msg.pose.pose.orientation.w = std::cos(pose.yaw / 2.0);
        const double std = precise ? 0.05 : 0.25;
        msg.pose.covariance[0] = msg.pose.covariance[7] = std * std;
        msg.pose.covariance[35] = std * std;
        pose_pub_->publish(msg);
    }

    void clear_costmaps()
    {
        for (const auto& client : {clear_global_client_, clear_local_client_})
        {
            if (client->service_is_ready())
            {
                client->async_send_request(std::make_shared<ClearEntireCostmap::Request>(),
                                           [](rclcpp::Client<ClearEntireCostmap>::SharedFuture) {});
            }
        }
    }

    // ---------- 定位对不对 ----------
    void check_localization(double time)
    {
        if (time - score_time < 0.5)
        {
            return;
        }
        score_time = time;
        if (time - scan_time > 0.5 || points.size() < MIN_POINTS || pose_pending)
        {
            score = std::numeric_limits<double>::quiet_NaN();
            lost_time = -1.0;
            return;
        }
        score = match_map(robot).score;
        if (score > 0.6)
        {
            good_pose = robot;
            has_good_pose = true;
            moved_since_good = false;
        }
        // 停着的时候才检查，走动时激光和位姿差几十毫秒，得分本来就低一些
        if (time - motion_time < 1.0 || status != FloorState::OK)
        {
            aligned = aligned && time - motion_time >= 1.0;
            lost_time = -1.0;
            return;
        }
        // 门开到一半时和哪份地图都对不上，等它停下来
        if (time - door_time >= 1.5 && (!aligned || (score < 0.9 && time - align_time > 2.0)))
        {
            align_pose();
        }
        if (score >= lost_score && !tag_conflict)
        {
            lost_time = -1.0;
            return;
        }
        if (lost_time < 0.0)
        {
            lost_time = time;
        }
        // 上次确认以后没有动过，定位多半没有丢，只是有人挡着，或者换了视野窄的传感器，多等一会儿，也不找远
        const bool likely_lost = moved_since_good || tag_conflict;
        if (time - lost_time < (likely_lost ? 3.0 : 10.0))
        {
            return;
        }
        lost_time = time;
        relocate(moved_since_good ? 0.6 : 0.2, moved_since_good ? 0.5 : 0.2);
    }

    // 在现在的位置、上次确认过的位置、乘梯时的位置附近重新对准。位姿不对时门也会看错，所以门开着、关着都试
    void relocate(double range, double yaw_range)
    {
        std::vector<Pose2D> guesses{robot, compose(floors[current].elevator, ride_pose)};
        if (has_good_pose)
        {
            guesses.push_back(good_pose);
        }
        ScanMatcher::Match best;
        for (const auto& guess : guesses)
        {
            const auto match = match_map(guess, range, yaw_range, "unknown");
            if (match.score > best.score)
            {
                best = match;
            }
        }
        if (best.score > 0.6 && best.score > score + 0.15)
        {
            RCLCPP_WARN(this->get_logger(), "Localization is wrong, score %.2f, move to %.2f %.2f %.2f, score %.2f.",
                        score, best.pose.x, best.pose.y, best.pose.yaw, best.score);
            set_pose(best.pose, true);
            clear_costmaps();
        }
        else if (score < lost_score)
        {
            RCLCPP_WARN(this->get_logger(), "The scan does not match the map, score %.2f, best score nearby %.2f.",
                        score, best.score);
        }
    }

    // 每次停下来用激光对准一次。AMCL 有几厘米的误差，门只有 0.9 m 宽，看门、看路需要更准的位姿
    // 吻合得不够好时，过一会儿还会再来，可能刚才有人挡着
    void align_pose()
    {
        const double min_gain = aligned ? 0.05 : 0.02;
        aligned = true;
        align_time = get_time();
        ScanMatcher::Match match;
        if (in_cabin && ride_pose_valid)
        {
            // 乘梯以前对准过，之后没有动过，只在那附近找
            match = match_map(compose(floors[current].elevator, ride_pose), 0.1, 0.1);
        }
        else
        {
            match = match_map(robot, 0.15, 0.15);
        }
        if (match.score < 0.8 && !in_cabin)
        {
            // 深度相机视野窄，走一段路误差会大一些，对不准再找远一点。在轿厢里位置差不了多少，不找远的
            const auto wide = match_map(robot, 0.5, 0.25);
            match = wide.score > match.score + 0.1 ? wide : match;
        }
        const double shift = std::hypot(match.pose.x - robot.x, match.pose.y - robot.y);
        const double turn = std::fabs(normalize_angle(match.pose.yaw - robot.yaw));
        if (match.score > 0.6 && match.score > score + min_gain && (shift > 0.02 || turn > 0.01))
        {
            RCLCPP_INFO(this->get_logger(), "Align the pose, %.3f m, %.1f deg, score %.2f to %.2f.", shift,
                        turn * 180.0 / M_PI, score, match.score);
            set_pose(match.pose, true);
        }
    }

    void publish()
    {
        FloorState msg;
        msg.header.stamp = this->now();
        msg.index = current;
        msg.name = floors[current].name;
        msg.status = status;
        msg.source = estimator.get_source();
        msg.confidence = static_cast<float>(estimator.get_probability(current));
        msg.in_cabin = in_cabin;
        msg.match_score = static_cast<float>(score);
        msg.detail = detail;
        state_pub_->publish(msg);
    }

    // 参数
    ElevatorSize size;
    std::vector<Floor> floors;
    std::string global_frame;
    std::string base_frame;
    std::string camera_frame;
    double inside_margin;
    double min_probability;
    double check_duration;
    double min_trip_time;
    double load_timeout;
    int load_retries;
    double tag_timeout;
    double tag_distance;
    bool use_tag;
    bool use_laser;
    bool use_elevator;
    double lost_score;

    // 楼层
    std::vector<ScanMatcher> matchers;        // 每层一份，电梯门开着
    std::vector<ScanMatcher> closed_matchers; // 电梯门关着
    FloorEstimator estimator;
    int current;
    uint8_t status = FloorState::OK;
    std::string detail;
    bool checking = false;       // 正在用标签和激光核对楼层
    double check_time = -1.0;    // 核对从什么时候开始，等门开
    double uncertain_time = 0.0; // 不确定在几楼，而且门开着，加起来多久了
    double unknown_check_time = 0.0;
    double tag_time = 0.0;
    double match_time = 0.0;

    // 换图
    int next = 0;
    int switch_step = 0;
    int tries = 0;
    int request_id = 0;
    double step_time = 0.0;
    Pose2D sent_pose; // 最近一次发给 AMCL 的位姿
    bool sent_precise = false;
    bool pose_pending = false; // AMCL 还没有用上它
    double pose_time = 0.0;

    // 位置和传感器
    Pose2D robot;
    Pose2D in_elevator;           // 最近一次在轿厢里时，相对轿厢的位姿
    Pose2D ride_pose;             // 这一趟乘梯时，相对轿厢的位姿
    bool ride_pose_valid = false; // 换图以后没有动过，ride_pose 还算数
    Pose2D good_pose;
    bool has_good_pose = false;
    bool in_cabin = false;
    std::vector<Point2D> points;
    std::vector<Point2D> all_points;
    double scan_time = -1e9;
    double score = std::numeric_limits<double>::quiet_NaN();
    double score_time = 0.0;
    double align_time = 0.0;
    double lost_time = -1.0;
    bool aligned = false;          // 这次停下来以后对准过了
    bool moved_since_good = false; // 上次确认定位正确以后又动过
    Point2D odom_position;
    double motion_time = 0.0;
    bool can_feel = false;
    bool riding = false;
    bool moved = false;           // 门关上以后升降过，而且有结果
    bool ride_unfinished = false; // 测到在升降，还没有结果
    bool has_ride = false;
    unsigned int ride_count = 0;
    std::string door = "unknown";
    double door_time = -1e9;    // 门的状态上次是什么时候变的
    double close_time = 0.0;    // 门上次是什么时候关上的，或者从什么时候开始看不到
    ElevatorCar car;            // 电梯自己报告的状态
    bool car_moved = false;     // 电梯说走过了，还没有处理
    double car_stop_time = 0.0; // 电梯说什么时候停的
    bool camera_ok = false;
    bool tag_trusted = true;
    double tag_since = 0.0;    // 门关着时，标签从什么时候开始一直看得到
    bool tag_conflict = false; // 门关着却一直看得到标签

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Publisher<FloorState>::SharedPtr state_pub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
    rclcpp::Client<LoadMap>::SharedPtr load_client_;
    rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_global_client_;
    rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_local_client_;
    rclcpp::Subscription<RideState>::SharedPtr ride_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr door_sub_;
    rclcpp::Subscription<ElevatorCar>::SharedPtr car_sub_;
    rclcpp::Subscription<SensorHealth>::SharedPtr health_sub_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Service<SetFloor>::SharedPtr floor_service_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FloorManager>("floor_manager"));
    rclcpp::shutdown();
    return 0;
}
