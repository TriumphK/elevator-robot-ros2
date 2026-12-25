#pragma once

#include <functional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace xju_pnc
{
struct Point
{
    double x;
    double y;
};

// 一条车道：从 a 单向开到 b，走到 b 之后可以接着走 go_list 里的车道
struct Line
{
    Point a;
    Point b;
    std::vector<int> go_list;
};

/*
    半结构化道路规划：起点就近上车道，沿车道网走，离终点最近时下车道
    ---只返回要依次经过的点，点和点之间由导航去走
*/
class HalfStructPlanner
{
public:
    // 判断地图上某一点能不能走
    using IsFree = std::function<bool(double x, double y)>;

    void set_traffic_route(const std::vector<Line>& lines);

    bool is_traffic_plan() const
    {
        return !lines.empty();
    }

    // 从 start 到 goal 依次经过的点，不包含 start；找不到路时返回空
    std::vector<geometry_msgs::msg::PoseStamped> get_path(const geometry_msgs::msg::PoseStamped& start,
                                                          const geometry_msgs::msg::PoseStamped& goal,
                                                          const IsFree& is_free) const;

    // 绿色箭头是车道，蓝色箭头是车道之间的连接，数字是车道编号
    visualization_msgs::msg::MarkerArray make_markers(const std::string& frame) const;

    static Point nearest_point_of_segment(const Point& p, const Point& a, const Point& b);

    static double distance(const Point& a, const Point& b);

private:
    struct Node
    {
        geometry_msgs::msg::PoseStamped pose;
        std::vector<std::pair<int, double>> edges; // 能到的节点和距离
    };

    // 起点或终点能就近接上的车道
    struct Access
    {
        int line;
        Point point;
        double dist;
    };

    std::vector<Access> find_access(const Point& p, bool is_start, const IsFree& is_free) const;
    static bool line_safe(const Point& a, const Point& b, const IsFree& is_free);
    static geometry_msgs::msg::PoseStamped make_pose(const Point& p, double yaw);
    static std::vector<int> dijkstra(const std::vector<Node>& nodes, int start, int goal);

    std::vector<Line> lines;
};
} // namespace xju_pnc
