#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "xju_elevator/geometry_2d.hpp"

namespace xju_elevator
{
/*
    电梯的尺寸，单位 m
    ---电梯坐标系：原点是轿厢中心，x 轴朝门外，y 轴朝左。各层共用一套尺寸
*/
struct ElevatorSize
{
    double cabin_length = 1.6;      // 进深
    double cabin_width = 1.6;
    double door_width = 0.9;
    double door_inner = 0.12;       // 门所在的平面往里、往外各多厚算“门”，外面要包括厅门和门套
    double door_outer = 0.35;
    double cabin_door = 0.06;       // 门所在的平面往外多远是关着的轿门、厅门
    double hall_door = 0.15;
    double wall_margin = 0.12;      // 离墙、门套多近算墙，要比定位误差大
    double lobby_depth = 1.5;       // 门外多远算门口
    double lobby_margin = 0.2;      // 门口比门宽多少
    double robot_radius = 0.30;     // 机器人的半径，这个范围里的点当作自己身上的
    double robot_width = 0.4;       // 车宽
    double path_margin = 0.10;      // 过门时两边各要留多少
    double exit_depth = 0.8;        // 出门以后要空出多深

    double get_door_x() const
    {
        return cabin_length / 2.0;
    }

    // 整个机器人都在轿厢里，margin 是离轿厢壁的距离
    bool is_inside(const Pose2D& pose, double margin) const
    {
        return std::fabs(pose.x) < cabin_length / 2.0 - margin && std::fabs(pose.y) < cabin_width / 2.0 - margin;
    }
};

enum class DoorState
{
    UNKNOWN,
    CLOSED,
    OPEN
};

/*
    用激光看门、看人、看路
    ---门：激光能穿过门洞就是开着，在门的位置打到一个平面就是关着。有人站在门中间不是平面，不会当成门
       被人挡住的、离门近时斜着打到门套侧面的方向看不清，不算；看得清的太少就保持原来的判断
    ---人：轿厢里和门口除了墙以外的激光点。激光分不出人和东西，所以不动的也当作人
    ---路：进电梯、出电梯的通道上有没有障碍
*/
class DoorwayMonitor
{
public:
    struct Params
    {
        double min_seen = 0.35;          // 门洞至少有这么多看得清，才判断门
        double open_ratio = 0.5;         // 看得清的方向里，这么多能穿过去，是开着
        double closed_ratio = 0.8;       // 这么多被门挡住，是关着
        double door_flatness = 0.06;     // 门是平的，打在门上的点前后差不到这么多 m
        double compare_period = 0.4;     // 隔多久比较一次有没有动 s
        double move_distance = 0.10;     // 中心移动超过它，是在动 m
        int move_count = 4;              // 点数变化超过它，而且
        double move_ratio = 0.35;        // 超过这个比例，也是在动
        int min_points = 3;              // 少于它当作没有人
    };

    DoorwayMonitor() = default;

    DoorwayMonitor(const ElevatorSize& size, const Params& params, const Pose2D& park)
    : size(size), params(params), park(park)
    {
    }

    // 换了楼层、换了位置以后重新开始判断
    void reset()
    {
        door = DoorState::UNKNOWN;
        has_reference = false;
        moving = false;
    }

    // laser 和 robot 是电梯坐标系里的位姿，time 是秒
    void update(const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser, const Pose2D& robot, double time)
    {
        const double door_x = size.get_door_x();
        const double half_door = size.door_width / 2.0 - 0.05;
        const bool inside = laser.x < door_x;
        const int bins = std::max(1, static_cast<int>(std::lround(size.door_width / 0.1)));
        std::vector<char> through(bins, 0);
        std::vector<double> blocked(bins, 0.0);    // 打在门的位置的点，离轿厢中心多远，0 是没有
        std::vector<Point2D> points;

        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const double range = scan.ranges[i];
            const bool valid = std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
            const bool no_return = !valid && range > scan.range_min;
            const double angle = laser.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            const double dx = std::cos(angle);
            const double dy = std::sin(angle);
            const Point2D point{laser.x + range * dx, laser.y + range * dy};

            // 这条射线经过门洞的话，看它是穿过去了还是被门挡住了
            const double distance = std::fabs(dx) > 1e-3 ? (door_x - laser.x) / dx : -1.0;
            const double cross_y = laser.y + distance * dy;
            if (distance > 0.05 && std::fabs(cross_y) < half_door)
            {
                const int bin = std::clamp(
                    static_cast<int>((cross_y + size.door_width / 2.0) / size.door_width * bins), 0, bins - 1);
                if (valid && point.x > door_x - size.door_inner && point.x < door_x + size.door_outer)
                {
                    if (std::fabs(point.y) < size.door_width / 2.0 - 0.08)
                    {
                        blocked[bin] = point.x;
                    }
                }
                else if (no_return || (valid && (inside ? point.x >= door_x + size.door_outer
                                                        : point.x <= door_x - size.door_inner)))
                {
                    through[bin] = 1;
                }
            }
            if (valid && is_people_area(point) && std::hypot(point.x - robot.x, point.y - robot.y) > size.robot_radius)
            {
                points.push_back(point);
            }
        }

        update_door(through, blocked);
        if (door == DoorState::CLOSED)
        {
            // 关着的门板不是人
            points.erase(std::remove_if(points.begin(), points.end(), [&](const Point2D& p)
                                        { return p.x > door_x - size.door_inner && p.x < door_x + size.door_outer; }),
                         points.end());
        }

        update_people(points, time);
        const double half_path = size.robot_width / 2.0 + size.path_margin;
        const Point2D door_point{door_x, 0.0};
        const Point2D outside{door_x + size.exit_depth, 0.0};
        enter_clear =
            is_clear(points, outside, door_point, half_path) && is_clear(points, door_point, {park.x, park.y}, half_path);
        exit_clear =
            is_clear(points, {robot.x, robot.y}, door_point, half_path) && is_clear(points, door_point, outside, half_path);
    }

    DoorState get_door() const
    {
        return door;
    }

    bool is_people_present() const
    {
        return count >= params.min_points;
    }

    bool is_people_moving() const
    {
        return moving;
    }

    bool is_enter_clear() const
    {
        return enter_clear;
    }

    bool is_exit_clear() const
    {
        return exit_clear;
    }

private:
    // 轿厢里、门槛上、门外的门口，墙和门套不算
    bool is_people_area(const Point2D& point) const
    {
        const double door_x = size.get_door_x();
        if (point.x < door_x - size.door_inner)
        {
            return std::fabs(point.x) < size.cabin_length / 2.0 - size.wall_margin &&
                   std::fabs(point.y) < size.cabin_width / 2.0 - size.wall_margin;
        }
        if (point.x < door_x + size.door_outer + size.wall_margin)
        {
            return std::fabs(point.y) < size.door_width / 2.0 - size.wall_margin;
        }
        return point.x < door_x + size.lobby_depth && std::fabs(point.y) < size.door_width / 2.0 + size.lobby_margin;
    }

    void update_door(const std::vector<char>& through, const std::vector<double>& blocked)
    {
        const int bins = static_cast<int>(through.size());
        std::vector<double> hits;
        int through_count = 0;
        for (int i = 0; i < bins; ++i)
        {
            if (blocked[i] > 0.0)
            {
                hits.push_back(blocked[i]);
            }
            else
            {
                through_count += through[i];
            }
        }
        const int seen = through_count + static_cast<int>(hits.size());
        if (seen < params.min_seen * bins)
        {
            return;
        }
        if (through_count >= params.open_ratio * seen)
        {
            door = DoorState::OPEN;
            return;
        }
        std::nth_element(hits.begin(), hits.begin() + hits.size() / 2, hits.end());
        const double middle = hits[hits.size() / 2];
        const auto flat = std::count_if(hits.begin(), hits.end(),
                                        [&](double x) { return std::fabs(x - middle) < params.door_flatness; });
        if (flat >= params.closed_ratio * seen && flat >= params.min_seen * bins)
        {
            door = DoorState::CLOSED;
        }
    }

    void update_people(const std::vector<Point2D>& points, double time)
    {
        count = static_cast<int>(points.size());
        Point2D center;
        for (const auto& point : points)
        {
            center.x += point.x / count;
            center.y += point.y / count;
        }
        if (!has_reference)
        {
            // 刚开始观察，先当作在动，宁可多等一会儿
            has_reference = true;
            moving = true;
        }
        else if (time - reference_time < params.compare_period)
        {
            return;
        }
        else
        {
            const bool present = count >= params.min_points;
            const bool was_present = reference_count >= params.min_points;
            const double limit = std::max<double>(params.move_count, params.move_ratio * std::max(count, reference_count));
            moving = present != was_present ||
                     (present && (std::abs(count - reference_count) > limit ||
                                  std::hypot(center.x - reference.x, center.y - reference.y) > params.move_distance));
        }
        reference_time = time;
        reference_count = count;
        reference = center;
    }

    // 线段两侧 half_width 以内没有点
    static bool is_clear(const std::vector<Point2D>& points, const Point2D& a, const Point2D& b, double half_width)
    {
        const double vx = b.x - a.x;
        const double vy = b.y - a.y;
        const double length2 = std::max(vx * vx + vy * vy, 1e-9);
        for (const auto& point : points)
        {
            const double u = std::clamp(((point.x - a.x) * vx + (point.y - a.y) * vy) / length2, 0.0, 1.0);
            if (std::hypot(point.x - a.x - u * vx, point.y - a.y - u * vy) < half_width)
            {
                return false;
            }
        }
        return true;
    }

    ElevatorSize size;
    Params params;
    Pose2D park;
    DoorState door = DoorState::UNKNOWN;
    int count = 0;
    bool moving = false;
    bool enter_clear = false;
    bool exit_clear = false;
    bool has_reference = false;
    double reference_time = 0.0;
    int reference_count = 0;
    Point2D reference;
};
} // namespace xju_elevator
