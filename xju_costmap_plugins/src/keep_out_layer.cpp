#include "xju_costmap_plugins/keep_out_layer.hpp"

#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace xju_costmap_plugins
{
void KeepOutLayer::Bounds::merge(const Bounds& other)
{
    min_x = std::min(min_x, other.min_x);
    min_y = std::min(min_y, other.min_y);
    max_x = std::max(max_x, other.max_x);
    max_y = std::max(max_y, other.max_y);
}

void KeepOutLayer::onInitialize()
{
    auto node = node_.lock();
    if (!node)
    {
        throw std::runtime_error("KeepOutLayer: failed to lock node");
    }
    declareParameter("enabled", rclcpp::ParameterValue(true));
    declareParameter("fill_zones", rclcpp::ParameterValue(true));
    declareParameter("inflation_option", rclcpp::ParameterValue(static_cast<int>(OPTION_NORM)));
    declareParameter("inflation_radius", rclcpp::ParameterValue(0.55));
    declareParameter("cost_scaling_factor", rclcpp::ParameterValue(3.0));
    declareParameter("zone_frame", rclcpp::ParameterValue("map"));
    node->get_parameter(getFullName("enabled"), enabled_);
    node->get_parameter(getFullName("fill_zones"), fill_zones);
    node->get_parameter(getFullName("inflation_option"), inflation_option);
    node->get_parameter(getFullName("inflation_radius"), inflation_radius);
    node->get_parameter(getFullName("cost_scaling_factor"), cost_scaling_factor);
    node->get_parameter(getFullName("zone_frame"), zone_frame);
    if (inflation_option <= OPTION_INIT || inflation_option > OPTION_MORE)
    {
        RCLCPP_WARN(logger_, "KeepOutLayer: inflation_option %d is invalid, use %d.", inflation_option, OPTION_NORM);
        inflation_option = OPTION_NORM;
    }

    // 图层的回调都放在代价地图节点的回调组里
    rclcpp::SubscriptionOptions options;
    options.callback_group = callback_group_;
    record_pub_ = node->create_publisher<geometry_msgs::msg::PolygonStamped>("/record_zone", 1);
    record_pub_->on_activate();
    point_sub_ = node->create_subscription<geometry_msgs::msg::PointStamped>(
        "/clicked_point", 10, std::bind(&KeepOutLayer::point_cb, this, std::placeholders::_1), options);
    zone_service_ = node->create_service<KeepOutZone>(
        name_ + "/xju_zone", std::bind(&KeepOutLayer::handle_zone, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(), callback_group_);
    current_ = true;
    RCLCPP_INFO(logger_, "KeepOutLayer: service %s is ready.", zone_service_->get_service_name());
}

void KeepOutLayer::activate()
{
    record_pub_->on_activate();
}

void KeepOutLayer::deactivate()
{
    record_pub_->on_deactivate();
}

void KeepOutLayer::reset()
{
    std::lock_guard<std::mutex> lock(mutex);
    changed = true;
}

void KeepOutLayer::matchSize()
{
    std::lock_guard<std::mutex> lock(mutex);
    changed = true;
}

void KeepOutLayer::onFootprintChanged()
{
    std::lock_guard<std::mutex> lock(mutex);
    changed = true;
}

InflationParam KeepOutLayer::inflation_param() const
{
    return InflationParam{layered_costmap_->getInscribedRadius(), inflation_radius, cost_scaling_factor};
}

bool KeepOutLayer::transform_zones()
{
    drawn_zones.clear();
    if (zones.empty())
    {
        return true;
    }
    tf2::Transform transform = tf2::Transform::getIdentity();
    const std::string& frame = layered_costmap_->getGlobalFrameID();
    if (frame != zone_frame)
    {
        try
        {
            tf2::fromMsg(tf_->lookupTransform(frame, zone_frame, tf2::TimePointZero).transform, transform);
        }
        catch(const tf2::TransformException& e)
        {
            RCLCPP_WARN_THROTTLE(logger_, *clock_, 1000, "KeepOutLayer: %s", e.what());
            return false;
        }
    }
    for (const auto& [id, zone] : zones)
    {
        Zone drawn = zone;
        for (auto& point : drawn.points)
        {
            const tf2::Vector3 p = transform * tf2::Vector3(point.x, point.y, 0.0);
            point = Point2D{p.x(), p.y()};
        }
        drawn_zones.push_back(drawn);
    }
    return true;
}

KeepOutLayer::Bounds KeepOutLayer::zone_bounds(const Zone& zone) const
{
    // 多留 3 格，盖住 OPTION_MORE 多扩的两格和压线的格子
    const double margin = std::max(inflation_radius, layered_costmap_->getInscribedRadius()) +
                          3.0 * layered_costmap_->getCostmap()->getResolution();
    Bounds bounds;
    for (const auto& point : zone.points)
    {
        bounds.merge(Bounds{point.x - margin, point.y - margin, point.x + margin, point.y + margin});
    }
    return bounds;
}

void KeepOutLayer::updateBounds(double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/, double* min_x,
                                double* min_y, double* max_x, double* max_y)
{
    if (!enabled_)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    // 拿不到坐标变换就画不了禁行区，让控制器认为代价地图不可用，先停车
    current_ = transform_zones();
    if (!current_)
    {
        return;
    }
    // 静态的全局代价地图只在区域有变化时刷新，滚动窗口每次都要刷新
    if (!changed && !layered_costmap_->isRolling())
    {
        return;
    }
    Bounds bounds;
    for (const auto& zone : drawn_zones)
    {
        bounds.merge(zone_bounds(zone));
    }
    Bounds touched = bounds;
    touched.merge(last_bounds);
    if (touched.min_x <= touched.max_x)
    {
        *min_x = std::min(*min_x, touched.min_x);
        *min_y = std::min(*min_y, touched.min_y);
        *max_x = std::max(*max_x, touched.max_x);
        *max_y = std::max(*max_y, touched.max_y);
    }
    last_bounds = bounds;
    changed = false;
}

void KeepOutLayer::updateCosts(nav2_costmap_2d::Costmap2D& master_grid, int min_i, int min_j, int max_i, int max_j)
{
    if (!enabled_)
    {
        return;
    }
    std::lock_guard<std::mutex> lock(mutex);
    const double resolution = master_grid.getResolution();
    const InflationParam param = inflation_param();
    for (const auto& zone : drawn_zones)
    {
        // 能走但代价高的区域只画边界没有意义，总是填满
        const bool fill = fill_zones || zone.cost != nav2_costmap_2d::LETHAL_OBSTACLE;
        // 只遍历区域附近、又在更新窗口里的格子
        const Bounds bounds = zone_bounds(zone);
        int x0, y0, x1, y1;
        master_grid.worldToMapNoBounds(bounds.min_x, bounds.min_y, x0, y0);
        master_grid.worldToMapNoBounds(bounds.max_x, bounds.max_y, x1, y1);
        for (int j = std::max(y0, min_j); j < std::min(y1 + 1, max_j); ++j)
        {
            for (int i = std::max(x0, min_i); i < std::min(x1 + 1, max_i); ++i)
            {
                Point2D p;
                master_grid.mapToWorld(i, j, p.x, p.y);
                const double distance = distance_to_zone(p, zone.points, fill);
                unsigned char cost = nav2_costmap_2d::FREE_SPACE;
                if (zone.cost == nav2_costmap_2d::LETHAL_OBSTACLE)
                {
                    cost = zone_cost(distance, zone.option, resolution, param);
                }
                else if (distance <= 0.71 * resolution)
                {
                    cost = zone.cost; // 能走但代价高的区域不膨胀
                }
                if (cost == nav2_costmap_2d::FREE_SPACE)
                {
                    continue;
                }
                const unsigned char old_cost = master_grid.getCost(i, j);
                if (old_cost == nav2_costmap_2d::NO_INFORMATION)
                {
                    // 未知区域只写禁行的部分，和 InflationLayer 的默认行为一致
                    if (cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE || cost == zone.cost)
                    {
                        master_grid.setCost(i, j, cost);
                    }
                }
                else if (old_cost < cost)
                {
                    master_grid.setCost(i, j, cost);
                }
            }
        }
    }
}

void KeepOutLayer::point_cb(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
{
    std::lock_guard<std::mutex> lock(mutex);
    if (!recording)
    {
        return;
    }
    record_points.push_back(*msg);
    // 把录到的点画出来，给 RViz 看
    geometry_msgs::msg::PolygonStamped polygon;
    polygon.header.frame_id = msg->header.frame_id;
    polygon.header.stamp = clock_->now();
    for (const auto& point : record_points)
    {
        geometry_msgs::msg::Point32 p;
        p.x = static_cast<float>(point.point.x);
        p.y = static_cast<float>(point.point.y);
        polygon.polygon.points.push_back(p);
    }
    record_pub_->publish(polygon);
}

void KeepOutLayer::add_zone(const std::vector<geometry_msgs::msg::PointStamped>& points,
                            const KeepOutZone::Request& request, KeepOutZone::Response& response)
{
    Zone zone;
    zone.cost = request.cost == 0 ? nav2_costmap_2d::LETHAL_OBSTACLE : request.cost;
    zone.option = request.option == OPTION_INIT ? inflation_option : request.option;
    if (points.size() < 2)
    {
        response.message = "区域至少要有 2 个点";
        return;
    }
    if (zone.cost != nav2_costmap_2d::LETHAL_OBSTACLE && zone.cost >= nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
        response.message = "cost 只能是 0（禁行）或者 1-252";
        return;
    }
    if (zone.option > OPTION_MORE)
    {
        response.message = "option 只能是 0-4";
        return;
    }
    for (const auto& point : points)
    {
        geometry_msgs::msg::PointStamped p = point;
        if (!p.header.frame_id.empty() && p.header.frame_id != zone_frame)
        {
            try
            {
                p.header.stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
                p = tf_->transform(p, zone_frame);
            }
            catch(const tf2::TransformException& e)
            {
                response.message = std::string("顶点坐标变换失败：") + e.what();
                return;
            }
        }
        zone.points.push_back(Point2D{p.point.x, p.point.y});
    }

    // 用最小的空闲 id
    uint32_t id = 0;
    while (zones.count(id) != 0)
    {
        ++id;
    }
    zones[id] = zone;
    changed = true;
    response.success = true;
    response.id = id;
    response.message = "已添加区域";
    RCLCPP_INFO(logger_, "KeepOutLayer: add zone %u with %zu points, cost %d, option %d.", id, points.size(), zone.cost,
                zone.option);
}

void KeepOutLayer::handle_zone(const KeepOutZone::Request::SharedPtr request, KeepOutZone::Response::SharedPtr response)
{
    std::lock_guard<std::mutex> lock(mutex);
    response->success = false;
    switch (request->command)
    {
        case KeepOutZone::Request::ADD:
            add_zone(request->zone, *request, *response);
            break;
        case KeepOutZone::Request::REMOVE:
            response->id = request->id;
            response->success = zones.erase(request->id) > 0;
            response->message = response->success ? "已删除区域" : "没有这个 id 的区域";
            changed = changed || response->success;
            break;
        case KeepOutZone::Request::CLEAR:
            zones.clear();
            changed = true;
            response->success = true;
            response->message = "已清空所有区域";
            break;
        case KeepOutZone::Request::START_RECORD:
            record_points.clear();
            recording = true;
            response->success = true;
            response->message = "开始录制，用 RViz 的 Publish Point 点选顶点";
            break;
        case KeepOutZone::Request::STOP_RECORD:
            recording = false;
            add_zone(record_points, *request, *response);
            record_points.clear();
            break;
        default:
            response->message = "未知的 command";
            break;
    }
    if (!response->success)
    {
        RCLCPP_WARN(logger_, "KeepOutLayer: command %d failed: %s", request->command, response->message.c_str());
    }
}
} // namespace xju_costmap_plugins

PLUGINLIB_EXPORT_CLASS(xju_costmap_plugins::KeepOutLayer, nav2_costmap_2d::Layer)
