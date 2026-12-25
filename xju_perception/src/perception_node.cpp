#include "rclcpp/rclcpp.hpp"
#include "pcl/common/centroid.h"
#include "pcl_conversions/pcl_conversions.h"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "tf2/LinearMath/Transform.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "visualization_msgs/msg/marker_array.hpp"

#include "xju_perception/bounding_box.hpp"
#include "xju_perception/point_cloud_filter.hpp"
#include "xju_perception/segment.hpp"
#include "xju_perception/tracking.hpp"

/*
    三维点云感知：范围滤波 -> 地面分割 -> 密度聚类 -> UKF 多目标跟踪 -> 包围盒
    ---每一步的结果都单独发布，方便在 RViz 里对照着调参数
*/
class Perception: public rclcpp::Node
{
public:
    Perception(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a Perception.");
        tracking_frame = this->declare_parameter("tracking_frame", "odom");
        max_range = this->declare_parameter("max_range", 6.0);
        car_size = this->declare_parameter("car_size", 0.2);
        eps = this->declare_parameter("eps", 0.5);
        min_pts = this->declare_parameter("min_pts", 5);
        min_size = this->declare_parameter("min_size", std::vector<double>{0.0, 0.0, 0.0});
        max_size = this->declare_parameter("max_size", std::vector<double>{100.0, 100.0, 100.0});
        xju_perception::GroundParam param;
        param.sensor_height = this->declare_parameter("sensor_height", param.sensor_height);
        param.clip_height = this->declare_parameter("clip_height", param.clip_height);
        ground_filter = std::make_unique<xju_perception::GroundFilter>(param);

        buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
        ground_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("ground_cloud", 1);
        non_ground_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("non_ground_cloud", 1);
        cluster_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("db_scan", 1);
        velocity_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("vel_marker", 1);
        prism_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("prism_box", 1);
        cuboid_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("cuboid_box", 1);
        cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "vlp_points", rclcpp::SensorDataQoS().keep_last(1),
            std::bind(&Perception::cloud_cb, this, std::placeholders::_1));
    }

private:
    void cloud_cb(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
        const auto start = std::chrono::steady_clock::now();
        // 激光到固定坐标系的变换，用来算目标自己的速度
        tf2::Transform lidar_to_fixed;
        try
        {
            tf2::fromMsg(buffer_
                             ->lookupTransform(tracking_frame, msg->header.frame_id, msg->header.stamp,
                                               tf2::durationFromSec(0.1))
                             .transform,
                         lidar_to_fixed);
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wrong: %s", e.what());
            return;
        }

        xju_perception::PointCloud cloud;
        read_cloud(*msg, cloud);
        cloud = xju_perception::remove_by_range(cloud, 0.0, max_range, car_size);
        const auto [ground, non_ground] = ground_filter->process(cloud);
        publish_cloud(ground, msg->header, ground_pub_);
        publish_cloud(non_ground, msg->header, non_ground_pub_);

        // 聚类，每个物体一种强度，在 RViz 里显示成不同颜色
        auto clusters = xju_perception::db_scan(non_ground, eps, min_pts);
        clusters.erase(
            std::remove_if(clusters.begin(), clusters.end(),
                           [this](const xju_perception::PointCloud& cluster) { return !check_size(cluster); }),
            clusters.end());
        xju_perception::PointCloud colored;
        for (size_t i = 0; i < clusters.size(); ++i)
        {
            for (auto point : clusters[i])
            {
                point.intensity = 255.0f * i / clusters.size();
                colored.push_back(point);
            }
        }
        publish_cloud(colored, msg->header, cluster_pub_);

        // 跟踪
        std::vector<xju_perception::TrackingObject> objects;
        for (const auto& cluster : clusters)
        {
            Eigen::Vector4f centroid;
            pcl::compute3DCentroid(cluster, centroid);
            const tf2::Vector3 p = lidar_to_fixed * tf2::Vector3(centroid[0], centroid[1], centroid[2]);
            xju_perception::TrackingObject object;
            object.label = "Obstacle";
            object.pose.position.x = p.x();
            object.pose.position.y = p.y();
            object.pose.position.z = p.z();
            object.pose.orientation.w = 1.0;
            object.pointcloud = cluster;
            objects.push_back(object);
        }
        const auto result = tracking.process(objects, rclcpp::Time(msg->header.stamp).seconds());
        publish_markers(result, msg->header);
        RCLCPP_DEBUG(this->get_logger(), "%zu clusters, %zu objects, %.3f s.", clusters.size(), result.size(),
                     std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());
    }

    // 有的激光没有强度，分开处理，免得 PCL 一直报找不到字段
    static void read_cloud(const sensor_msgs::msg::PointCloud2& msg, xju_perception::PointCloud& cloud)
    {
        const bool has_intensity =
            std::any_of(msg.fields.begin(), msg.fields.end(),
                        [](const sensor_msgs::msg::PointField& field) { return field.name == "intensity"; });
        if (has_intensity)
        {
            pcl::fromROSMsg(msg, cloud);
            return;
        }
        pcl::PointCloud<pcl::PointXYZ> xyz;
        pcl::fromROSMsg(msg, xyz);
        for (const auto& p : xyz)
        {
            pcl::PointXYZI point;
            point.x = p.x;
            point.y = p.y;
            point.z = p.z;
            point.intensity = 0.0f;
            cloud.push_back(point);
        }
    }

    // 三个方向的尺寸都要在范围以内，默认不限制
    bool check_size(const xju_perception::PointCloud& cluster) const
    {
        float low[3] = {1e6f, 1e6f, 1e6f};
        float high[3] = {-1e6f, -1e6f, -1e6f};
        for (const auto& p : cluster)
        {
            for (int i = 0; i < 3; ++i)
            {
                low[i] = std::min(low[i], p.data[i]);
                high[i] = std::max(high[i], p.data[i]);
            }
        }
        for (int i = 0; i < 3; ++i)
        {
            if (high[i] - low[i] < min_size[i] || high[i] - low[i] > max_size[i])
            {
                return false;
            }
        }
        return true;
    }

    void publish_cloud(const xju_perception::PointCloud& cloud, const std_msgs::msg::Header& header,
                       const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr& publisher)
    {
        sensor_msgs::msg::PointCloud2 msg;
        pcl::toROSMsg(cloud, msg);
        msg.header = header;
        publisher->publish(msg);
    }

    void publish_markers(const std::vector<xju_perception::TrackingObject>& objects,
                         const std_msgs::msg::Header& header)
    {
        visualization_msgs::msg::Marker clear;
        clear.header = header;
        clear.action = visualization_msgs::msg::Marker::DELETEALL;
        visualization_msgs::msg::MarkerArray velocity_array, prism_array, cuboid_array;
        velocity_array.markers.push_back(clear);
        prism_array.markers.push_back(clear);
        cuboid_array.markers.push_back(clear);
        for (const auto& object : objects)
        {
            prism_array.markers.push_back(box_marker(xju_perception::make_prism(object.pointcloud), header, object.id));
            cuboid_array.markers.push_back(
                box_marker(xju_perception::make_cuboid(object.pointcloud), header, object.id));

            const double velocity = std::hypot(object.velocity.linear.x, object.velocity.linear.y);
            if (velocity < 0.01)
            {
                continue;
            }
            visualization_msgs::msg::Marker text;
            text.header = header;
            text.header.frame_id = tracking_frame;
            text.ns = "basic_shapes";
            text.id = static_cast<int>(object.id);
            text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
            text.action = visualization_msgs::msg::Marker::ADD;
            text.pose.position = object.pose.position;
            text.pose.orientation.w = 1.0;
            text.scale.z = 0.4;
            text.color.r = 1.0;
            text.color.g = 1.0;
            text.color.b = 1.0;
            text.color.a = 0.8;
            char buffer[64];
            snprintf(buffer, sizeof(buffer), "id: %u velocity: %.2f", object.id, velocity);
            text.text = buffer;
            velocity_array.markers.push_back(text);

            // 箭头固定 2 m 长，只表示方向
            visualization_msgs::msg::Marker arrow = text;
            arrow.ns = "lines";
            arrow.type = visualization_msgs::msg::Marker::ARROW;
            arrow.text.clear();
            arrow.pose.position = geometry_msgs::msg::Point();
            arrow.scale.x = 0.1;
            arrow.scale.y = 0.3;
            arrow.scale.z = 0.0;
            arrow.color.g = 0.0;
            arrow.color.b = 0.0;
            geometry_msgs::msg::Point end = object.pose.position;
            end.x += object.velocity.linear.x * 2.0 / velocity;
            end.y += object.velocity.linear.y * 2.0 / velocity;
            arrow.points = {object.pose.position, end};
            velocity_array.markers.push_back(arrow);
        }
        velocity_pub_->publish(velocity_array);
        prism_pub_->publish(prism_array);
        cuboid_pub_->publish(cuboid_array);
    }

    // 上下两圈加竖线
    static visualization_msgs::msg::Marker box_marker(const xju_perception::Prism& prism,
                                                      const std_msgs::msg::Header& header, uint32_t id)
    {
        visualization_msgs::msg::Marker marker;
        marker.header = header;
        marker.id = static_cast<int>(id);
        marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.05;
        marker.color.b = 1.0;
        marker.color.a = 1.0;
        auto point = [](const xju_perception::Vertex& vertex, double z)
        {
            geometry_msgs::msg::Point p;
            p.x = vertex.x;
            p.y = vertex.y;
            p.z = z;
            return p;
        };
        const auto& vertices = prism.vertices;
        for (size_t i = 0; i < vertices.size(); ++i)
        {
            const auto& next = vertices[(i + 1) % vertices.size()];
            marker.points.push_back(point(vertices[i], prism.bottom));
            marker.points.push_back(point(next, prism.bottom));
            marker.points.push_back(point(vertices[i], prism.top));
            marker.points.push_back(point(next, prism.top));
            marker.points.push_back(point(vertices[i], prism.bottom));
            marker.points.push_back(point(vertices[i], prism.top));
        }
        return marker;
    }

    std::string tracking_frame;
    double max_range, car_size, eps;
    int min_pts;
    std::vector<double> min_size, max_size;
    std::unique_ptr<xju_perception::GroundFilter> ground_filter;
    xju_perception::Tracking tracking;

    std::unique_ptr<tf2_ros::Buffer> buffer_;
    std::shared_ptr<tf2_ros::TransformListener> listener_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr non_ground_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cluster_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr velocity_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr prism_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr cuboid_pub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Perception>("perception_node"));
    rclcpp::shutdown();
    return 0;
}
