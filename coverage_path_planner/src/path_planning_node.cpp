#include "rclcpp/rclcpp.hpp"
#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "xju_interfaces/srv/get_path_in_zone.hpp"

#include "coverage_path_planner/coverage_path_planner.hpp"

using GetPathInZone = xju_interfaces::srv::GetPathInZone;

/*
    全覆盖路径规划节点：根据全局代价地图，在给定区域里生成弓字形或回字形路径
    ---服务 xju_zone_path：请求里给区域顶点，返回若干条路径
    ---话题 coverage_path：最近一次的规划结果，给 RViz 看
*/
class PathPlanning: public rclcpp::Node
{
public:
    PathPlanning(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a PathPlanning.");
        param.size_of_cell = this->declare_parameter("size_of_cell", 7);
        param.free_threshold = this->declare_parameter("free_threshold", 75);
        param.border_cost = this->declare_parameter("border_cost", 253);
        param.debug_path = this->declare_parameter("debug_path", "");

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("coverage_path", rclcpp::QoS(1).transient_local());
        // 代价地图第一次发整张，之后只发变化的部分
        costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            "global_costmap/costmap", rclcpp::QoS(1).transient_local(),
            std::bind(&PathPlanning::costmap_cb, this, std::placeholders::_1));
        costmap_update_sub_ = this->create_subscription<map_msgs::msg::OccupancyGridUpdate>(
            "global_costmap/costmap_updates", rclcpp::QoS(10).transient_local(),
            std::bind(&PathPlanning::costmap_update_cb, this, std::placeholders::_1));
        zone_path_service_ = this->create_service<GetPathInZone>(
            "xju_zone_path",
            std::bind(&PathPlanning::handle_zone_path, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    void costmap_cb(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
    {
        grid = *msg;
    }

    void costmap_update_cb(const map_msgs::msg::OccupancyGridUpdate::ConstSharedPtr msg)
    {
        const int width = static_cast<int>(grid.info.width);
        const int height = static_cast<int>(grid.info.height);
        if (msg->x < 0 || msg->y < 0 || msg->x + static_cast<int>(msg->width) > width ||
            msg->y + static_cast<int>(msg->height) > height)
        {
            return; // 还没收到整张地图，或者地图刚换过大小
        }
        for (unsigned int y = 0; y < msg->height; ++y)
        {
            std::copy_n(msg->data.begin() + y * msg->width, msg->width,
                        grid.data.begin() + (msg->y + y) * width + msg->x);
        }
    }

    void handle_zone_path(const GetPathInZone::Request::SharedPtr request, GetPathInZone::Response::SharedPtr response)
    {
        response->success = false;
        if (grid.data.empty())
        {
            RCLCPP_WARN(this->get_logger(), "Global costmap is not received yet.");
            return;
        }
        if (request->zone.poses.size() < 3)
        {
            RCLCPP_WARN(this->get_logger(), "Zone needs at least 3 points.");
            return;
        }

        const auto start = std::chrono::steady_clock::now();
        coverage_path_planner::CoveragePathPlanner planner(grid, request->zone, request->type, param);
        response->coverage_paths = planner.get_path_interface();
        response->success = !response->coverage_paths.empty();
        RCLCPP_INFO(this->get_logger(), "Plan %zu paths in %.3f s.", response->coverage_paths.size(),
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count());

        nav_msgs::msg::Path all;
        all.header.frame_id = grid.header.frame_id;
        all.header.stamp = this->now();
        for (auto& path : response->coverage_paths)
        {
            path.header = all.header;
            for (auto& pose : path.poses)
            {
                pose.header = all.header;
            }
            all.poses.insert(all.poses.end(), path.poses.begin(), path.poses.end());
        }
        path_pub_->publish(all);
    }

    nav_msgs::msg::OccupancyGrid grid;
    coverage_path_planner::CoverageParam param;

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
    rclcpp::Subscription<map_msgs::msg::OccupancyGridUpdate>::SharedPtr costmap_update_sub_;
    rclcpp::Service<GetPathInZone>::SharedPtr zone_path_service_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PathPlanning>("path_planning_node"));
    rclcpp::shutdown();
    return 0;
}
