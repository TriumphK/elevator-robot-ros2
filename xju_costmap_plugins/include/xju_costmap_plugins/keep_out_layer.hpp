#pragma once

#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "xju_interfaces/srv/keep_out_zone.hpp"

#include "xju_costmap_plugins/zone_shape.hpp"

/*
    禁行区图层：用服务 xju_zone 添加、删除虚拟墙和多边形区域
    ---服务名是 <代价地图命名空间>/<图层名>/xju_zone，如 /global_costmap/keep_out_layer/xju_zone
    ---区域顶点存在 zone_frame（默认 map）下，滚动窗口的局部代价地图也能用
    ---每个区域自己带膨胀，所以这一层要放在 inflation_layer 后面
*/
namespace xju_costmap_plugins
{
class KeepOutLayer: public nav2_costmap_2d::Layer
{
public:
    using KeepOutZone = xju_interfaces::srv::KeepOutZone;

    void onInitialize() override;
    void activate() override;
    void deactivate() override;
    void reset() override;
    void matchSize() override;
    void onFootprintChanged() override;
    // 清除代价地图时不能把禁行区一起清掉
    bool isClearable() override
    {
        return false;
    }
    void updateBounds(double robot_x, double robot_y, double robot_yaw, double* min_x, double* min_y, double* max_x,
                      double* max_y) override;
    void updateCosts(nav2_costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j) override;

    void handle_zone(const KeepOutZone::Request::SharedPtr request, KeepOutZone::Response::SharedPtr response);
    void point_cb(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg);

private:
    struct Zone
    {
        std::vector<Point2D> points;
        unsigned char cost;
        int option;
    };

    struct Bounds
    {
        double min_x = std::numeric_limits<double>::max();
        double min_y = std::numeric_limits<double>::max();
        double max_x = std::numeric_limits<double>::lowest();
        double max_y = std::numeric_limits<double>::lowest();
        void merge(const Bounds& other);
    };

    void add_zone(const std::vector<geometry_msgs::msg::PointStamped>& points, const KeepOutZone::Request& request,
                  KeepOutZone::Response& response);
    // 把区域顶点从 zone_frame 转到代价地图的坐标系，结果存到 drawn_zones
    bool transform_zones();
    Bounds zone_bounds(const Zone& zone) const;
    InflationParam inflation_param() const;

    std::mutex mutex;
    std::map<uint32_t, Zone> zones; // 键是区域 id，顶点在 zone_frame 下
    std::vector<Zone> drawn_zones;  // 顶点在代价地图坐标系下
    Bounds last_bounds;             // 上次画过的范围，删除区域后要刷新
    bool changed = false;
    bool recording = false;
    std::vector<geometry_msgs::msg::PointStamped> record_points;

    bool fill_zones;
    int inflation_option;
    double inflation_radius, cost_scaling_factor;
    std::string zone_frame;

    rclcpp::Service<KeepOutZone>::SharedPtr zone_service_;
    rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr point_sub_;
    rclcpp_lifecycle::LifecyclePublisher<geometry_msgs::msg::PolygonStamped>::SharedPtr record_pub_;
};
} // namespace xju_costmap_plugins
