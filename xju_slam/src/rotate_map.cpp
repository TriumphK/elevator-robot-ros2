#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker.hpp"

#include "xju_slam/map_rotation.hpp"

using namespace std::chrono_literals;

/*
    地图摆正：Cartographer 的地图方向取决于起步时的朝向，这里找到最长的一面墙，把地图转到墙是水平的
    ---订阅 carto_map，发布 map 和 map -> carto_map 的 TF
*/
class RotateMap: public rclcpp::Node
{
public:
    RotateMap(const std::string& name): Node(name), max_length(0.0)
    {
        RCLCPP_INFO(this->get_logger(), "This is a RotateMap.");
        this->declare_parameter("min_line_length", 30.0); // 像素
        this->declare_parameter("map_frame", "map");
        this->declare_parameter("carto_frame", "carto_map");
        max_length = this->get_parameter("min_line_length").as_double();
        map_frame = this->get_parameter("map_frame").as_string();
        carto_frame = this->get_parameter("carto_frame").as_string();

        broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
        map_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>("map", rclcpp::QoS(1).transient_local());
        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("current_longest", 1);
        carto_map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "carto_map", rclcpp::QoS(1).transient_local(), std::bind(&RotateMap::map_cb, this, std::placeholders::_1));
        map_timer_ = this->create_wall_timer(5s, std::bind(&RotateMap::on_map_timer, this));
        tf_timer_ = this->create_wall_timer(20ms, std::bind(&RotateMap::on_tf_timer, this));
    }

private:
    void map_cb(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
    {
        carto_map = msg;
    }

    void on_map_timer()
    {
        if (!carto_map)
        {
            return;
        }
        update_theta(xju_slam::map_to_image(*carto_map));
        auto map = xju_slam::rotate_map(*carto_map, theta, transform);
        map.header.stamp = this->now();
        map.header.frame_id = map_frame;
        map_pub_->publish(map);
        carto_map.reset(); // 等下一张新地图
    }

    void update_theta(const cv::Mat& mat)
    {
        const double one_degree = M_PI / 180.0;
        auto line = xju_slam::find_longest_line(mat, max_length * 0.9);
        if (!line)
        {
            return;
        }
        // 两面长度差不多的墙互相垂直时，不能来回切换：
        // 只有明显更长的墙才换方向，方向差不多的只做微调
        const double diff = xju_slam::line_angle_diff(line->theta, theta);
        const bool longer = line->length > 1.1 * max_length;
        const bool refine = diff > one_degree && diff < 10.0 * one_degree;
        if (has_line && !longer && !refine)
        {
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Longest line %.1f pixels, rotate map to %.3f rad.", line->length, line->theta);
        has_line = true;
        max_length = std::max(max_length, line->length);
        theta = std::abs(line->theta) < one_degree ? 0.0 : line->theta;
        publish_marker(line->pixel);
    }

    void publish_marker(const cv::Vec4i& pixel)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = carto_frame;
        marker.header.stamp = this->now();
        marker.ns = "current_longest";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.05;
        marker.scale.y = 0.08;
        marker.color.b = 1.0;
        marker.color.a = 1.0;
        marker.points.emplace_back(pixel_to_point(pixel[0], pixel[1]));
        marker.points.emplace_back(pixel_to_point(pixel[2], pixel[3]));
        marker_pub_->publish(marker);
    }

    geometry_msgs::msg::Point pixel_to_point(int x, int y)
    {
        const auto& info = carto_map->info;
        geometry_msgs::msg::Point point;
        point.x = info.origin.position.x + info.resolution * (x + 0.5);
        point.y = info.origin.position.y + info.resolution * (info.height - y - 0.5);
        return point;
    }

    void on_tf_timer()
    {
        geometry_msgs::msg::TransformStamped ts;
        ts.header.stamp = this->now();
        ts.header.frame_id = map_frame;
        ts.child_frame_id = carto_frame;
        ts.transform.translation.x = transform.x;
        ts.transform.translation.y = transform.y;
        tf2::Quaternion qtn;
        qtn.setRPY(0, 0, transform.theta);
        ts.transform.rotation.x = qtn.getX();
        ts.transform.rotation.y = qtn.getY();
        ts.transform.rotation.z = qtn.getZ();
        ts.transform.rotation.w = qtn.getW();
        broadcaster_->sendTransform(ts);
    }

    double max_length;
    double theta = 0.0;
    bool has_line = false;
    std::string map_frame;
    std::string carto_frame;
    xju_slam::MapTransform transform{0.0, 0.0, 0.0};
    nav_msgs::msg::OccupancyGrid::ConstSharedPtr carto_map;

    std::shared_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr carto_map_sub_;
    rclcpp::TimerBase::SharedPtr map_timer_;
    rclcpp::TimerBase::SharedPtr tf_timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RotateMap>("rotate_map"));
    rclcpp::shutdown();
    return 0;
}
