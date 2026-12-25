#include "xju_pnc/half_struct_planner.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>

namespace xju_pnc
{
namespace
{
const size_t ACCESS_NUM = 3;     // 起点、终点各最多接 3 条车道
const double ACCESS_RANGE = 5.0; // 除了最近的一条，其他车道要在 5 m 以内

double line_yaw(const Line& line)
{
    return std::atan2(line.b.y - line.a.y, line.b.x - line.a.x);
}
} // namespace

void HalfStructPlanner::set_traffic_route(const std::vector<Line>& lines)
{
    this->lines = lines;
}

double HalfStructPlanner::distance(const Point& a, const Point& b)
{
    return std::hypot(a.x - b.x, a.y - b.y);
}

Point HalfStructPlanner::nearest_point_of_segment(const Point& p, const Point& a, const Point& b)
{
    const double length = distance(a, b);
    if (length < 1e-6)
    {
        return a;
    }
    const double k = std::clamp(((p.x - a.x) * (b.x - a.x) + (p.y - a.y) * (b.y - a.y)) / (length * length), 0.0, 1.0);
    return Point{a.x + k * (b.x - a.x), a.y + k * (b.y - a.y)};
}

bool HalfStructPlanner::line_safe(const Point& a, const Point& b, const IsFree& is_free)
{
    const int num = std::max(1, static_cast<int>(distance(a, b) / 0.05));
    for (int i = 0; i <= num; ++i)
    {
        if (!is_free(a.x + i * (b.x - a.x) / num, a.y + i * (b.y - a.y) / num))
        {
            return false;
        }
    }
    return true;
}

geometry_msgs::msg::PoseStamped HalfStructPlanner::make_pose(const Point& p, double yaw)
{
    geometry_msgs::msg::PoseStamped pose;
    pose.pose.position.x = p.x;
    pose.pose.position.y = p.y;
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    return pose;
}

std::vector<HalfStructPlanner::Access> HalfStructPlanner::find_access(const Point& p, bool is_start,
                                                                      const IsFree& is_free) const
{
    std::vector<Access> result;
    for (size_t i = 0; i < lines.size(); ++i)
    {
        const Point nearest = nearest_point_of_segment(p, lines[i].a, lines[i].b);
        // 从车道末端上路、从车道起点下路都没有意义
        const bool useless = distance(nearest, is_start ? lines[i].b : lines[i].a) < 1e-6;
        if (!useless && line_safe(nearest, p, is_free))
        {
            result.push_back(Access{static_cast<int>(i), nearest, distance(nearest, p)});
        }
    }
    std::stable_sort(result.begin(), result.end(), [](const Access& a, const Access& b) { return a.dist < b.dist; });
    result.resize(std::min(result.size(), ACCESS_NUM));
    while (result.size() > 1 && result.back().dist >= ACCESS_RANGE)
    {
        result.pop_back();
    }
    return result;
}

std::vector<geometry_msgs::msg::PoseStamped> HalfStructPlanner::get_path(const geometry_msgs::msg::PoseStamped& start,
                                                                         const geometry_msgs::msg::PoseStamped& goal,
                                                                         const IsFree& is_free) const
{
    std::vector<geometry_msgs::msg::PoseStamped> result;
    if (!is_traffic_plan())
    {
        return result;
    }

    // 节点 0 是起点，1 是终点，后面每条车道两个节点（起点、终点），最后是上下车道的点
    std::vector<Node> nodes(2);
    nodes[0].pose = start;
    nodes[1].pose = goal;
    const auto line_start = [](int line) { return 2 + 2 * line; };
    const auto line_end = [](int line) { return 3 + 2 * line; };
    for (const auto& line : lines)
    {
        nodes.push_back(Node{make_pose(line.a, line_yaw(line)), {}});
        nodes.push_back(Node{make_pose(line.b, line_yaw(line)), {}});
    }
    for (size_t i = 0; i < lines.size(); ++i)
    {
        nodes[line_start(i)].edges.emplace_back(line_end(i), distance(lines[i].a, lines[i].b));
        for (const int next : lines[i].go_list)
        {
            if (next >= 0 && next < static_cast<int>(lines.size()))
            {
                nodes[line_end(i)].edges.emplace_back(line_start(next), distance(lines[i].b, lines[next].a));
            }
        }
    }

    const Point start_point{start.pose.position.x, start.pose.position.y};
    const Point goal_point{goal.pose.position.x, goal.pose.position.y};
    const auto start_access = find_access(start_point, true, is_free);
    const auto goal_access = find_access(goal_point, false, is_free);
    std::vector<int> goal_nodes;
    for (const auto& access : goal_access)
    {
        const int node = static_cast<int>(nodes.size());
        nodes.push_back(Node{make_pose(access.point, line_yaw(lines[access.line])), {{1, access.dist}}});
        nodes[line_start(access.line)].edges.emplace_back(node, distance(lines[access.line].a, access.point));
        goal_nodes.push_back(node);
    }
    for (const auto& access : start_access)
    {
        const int node = static_cast<int>(nodes.size());
        const double to_end = distance(access.point, lines[access.line].b);
        nodes.push_back(Node{make_pose(access.point, line_yaw(lines[access.line])), {{line_end(access.line), to_end}}});
        nodes[0].edges.emplace_back(node, access.dist);
        // 起点和终点在同一条车道上、并且终点在前面时可以直接过去
        for (size_t j = 0; j < goal_access.size(); ++j)
        {
            if (goal_access[j].line == access.line && distance(goal_access[j].point, lines[access.line].b) < to_end)
            {
                nodes[node].edges.emplace_back(goal_nodes[j], distance(access.point, goal_access[j].point));
            }
        }
    }

    for (const int node : dijkstra(nodes, 0, 1))
    {
        result.push_back(nodes[node].pose);
        result.back().header = goal.header;
    }
    return result;
}

// 返回从 start 到 goal 的节点序号，不包含 start
std::vector<int> HalfStructPlanner::dijkstra(const std::vector<Node>& nodes, int start, int goal)
{
    std::vector<double> cost(nodes.size(), std::numeric_limits<double>::max());
    std::vector<int> prev(nodes.size(), -1);
    using Item = std::pair<double, int>;
    std::priority_queue<Item, std::vector<Item>, std::greater<Item>> open_list;
    cost[start] = 0.0;
    open_list.emplace(0.0, start);
    while (!open_list.empty())
    {
        const auto [current_cost, current] = open_list.top();
        open_list.pop();
        if (current == goal)
        {
            break;
        }
        if (current_cost > cost[current])
        {
            continue;
        }
        for (const auto& [next, dist] : nodes[current].edges)
        {
            if (current_cost + dist < cost[next])
            {
                cost[next] = current_cost + dist;
                prev[next] = current;
                open_list.emplace(cost[next], next);
            }
        }
    }

    std::vector<int> result;
    if (prev[goal] < 0)
    {
        return result;
    }
    for (int node = goal; node != start; node = prev[node])
    {
        result.push_back(node);
    }
    std::reverse(result.begin(), result.end());
    return result;
}

visualization_msgs::msg::MarkerArray HalfStructPlanner::make_markers(const std::string& frame) const
{
    visualization_msgs::msg::MarkerArray marker_array;
    // 先清掉上一次画的
    visualization_msgs::msg::Marker clear;
    clear.header.frame_id = frame;
    clear.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(clear);

    auto to_msg = [](const Point& p)
    {
        geometry_msgs::msg::Point point;
        point.x = p.x;
        point.y = p.y;
        return point;
    };
    auto add_arrow = [&](const Point& from, const Point& to, double g, double b)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = frame;
        marker.ns = "arrow";
        marker.id = static_cast<int>(marker_array.markers.size());
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.08;
        marker.scale.y = 0.2;
        marker.scale.z = 0.4;
        marker.color.a = 0.5;
        marker.color.g = g;
        marker.color.b = b;
        marker.points = {to_msg(from), to_msg(to)};
        marker_array.markers.push_back(marker);
    };

    for (size_t i = 0; i < lines.size(); ++i)
    {
        add_arrow(lines[i].a, lines[i].b, 1.0, 0.0);
        for (const int next : lines[i].go_list)
        {
            if (next >= 0 && next < static_cast<int>(lines.size()))
            {
                add_arrow(lines[i].b, lines[next].a, 0.0, 1.0);
            }
        }
        visualization_msgs::msg::Marker text;
        text.header.frame_id = frame;
        text.ns = "text";
        text.id = static_cast<int>(marker_array.markers.size());
        text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
        text.action = visualization_msgs::msg::Marker::ADD;
        text.pose = make_pose(Point{(lines[i].a.x + lines[i].b.x) / 2, (lines[i].a.y + lines[i].b.y) / 2}, 0.0).pose;
        text.scale.z = 1.0;
        text.color.a = 0.5;
        text.text = std::to_string(i);
        marker_array.markers.push_back(text);
    }
    return marker_array;
}
} // namespace xju_pnc
