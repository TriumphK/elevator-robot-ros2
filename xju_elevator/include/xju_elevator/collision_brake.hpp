#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "xju_elevator/geometry_2d.hpp"

namespace xju_elevator
{
/*
    身边有人时减速。看得到的障碍，导航会绕开；这里防的是突然走过来的人，导航来不及重新规划
    ---快碰上：按现在的速度往前推一小段时间，车体会碰到激光点的话就减速，至少留出 horizon 秒，越近越慢，最后停在
       margin 外面。已经贴得很近的，只拦越走越近的动作，可以走开
    ---有人走动：刚才还是空的地方，现在有了东西，就是有人在动。离得近时限速，他突然拐过来也停得住
    ---线速度和角速度一起降，走的路线不变
*/
class CollisionBrake
{
public:
    struct Params
    {
        double front = 0.30; // 车体从 base_link 往前、往后、往左右各多远 m
        double rear = 0.10;
        double side = 0.20;
        double margin = 0.05;         // 离障碍至少多远 m
        double horizon = 0.8;         // 往前推多久 s
        double step = 0.05;           // 每隔多久算一次 s
        double recovery = 1.0;        // 障碍走开以后，每秒恢复几成
        double person_distance = 0.6; // 有人在离车体这么近的地方走动 m
        double person_speed = 0.25;   // 就不能比这更快 m/s
        double compare_time = 0.3;    // 和多久以前的比 s
        double hold_time = 1.0;       // 没有看到人动以后，再慢多久 s
        int min_points = 3;           // 至少有几个点，才算有人在动
    };

    CollisionBrake() = default;

    explicit CollisionBrake(const Params& params): params(params)
    {
    }

    // 每来一帧激光调用一次。laser 是激光在 base_link 里的位姿，robot 是 base_link 在里程计坐标系里的位姿，time 是秒
    void set_scan(const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser, const Pose2D& robot, double time)
    {
        points.clear();
        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const double range = scan.ranges[i];
            if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max && range < 2.0)
            {
                const double angle = scan.angle_min + static_cast<double>(i) * scan.angle_increment;
                points.push_back(transform(laser, {range * std::cos(angle), range * std::sin(angle)}));
            }
        }
        if (!frames.empty() && time < frames.back().time)
        {
            frames.clear(); // 仿真重新开始了
        }
        while (frames.size() > 1 && time - frames[1].time >= params.compare_time)
        {
            frames.pop_front();
        }
        if (!frames.empty() && time - frames.front().time >= params.compare_time)
        {
            const Frame& old = frames.front();
            const int count = static_cast<int>(std::count_if(
                points.begin(), points.end(), [&](const Point2D& point)
                { return get_gap(point) < params.person_distance && was_empty(old, transform(robot, point)); }));
            if (count >= params.min_points)
            {
                moving_time = time;
            }
        }
        frames.push_back({time, compose(robot, laser), scan});
        scan_time = time;
    }

    // 要按 v、w 走，应该降到几成。只看会不会碰上
    double get_scale(double v, double w) const
    {
        if (std::fabs(v) < 1e-3 && std::fabs(w) < 1e-3)
        {
            return 1.0;
        }
        // 太远的碰不到，车体里面的点是自己，都不看。已经有比 margin 还近的，就不许比它更近
        const double reach = std::hypot(std::max(params.front, params.rear), params.side) + params.margin +
                             std::fabs(v) * params.horizon;
        double limit = params.margin;
        std::vector<Point2D> near;
        for (const Point2D& point : points)
        {
            const double gap = get_gap(point);
            if (gap > 0.0 && std::hypot(point.x, point.y) < reach)
            {
                near.push_back(point);
                limit = std::min(limit, gap - 1e-3);
            }
        }
        int steps = static_cast<int>(std::lround(params.horizon / params.step));
        const int all_steps = steps;
        for (const Point2D& point : near)
        {
            for (int i = 1; i <= steps; ++i)
            {
                if (get_gap(move(point, v, w, i * params.step)) < limit)
                {
                    steps = i - 1; // 这一步之前是安全的
                }
            }
        }
        return static_cast<double>(steps) / all_steps;
    }

    // 身边有没有人在走动
    bool is_someone_moving() const
    {
        return scan_time - moving_time < params.hold_time;
    }

    // 发速度之前调用，返回应该降到几成。减速马上生效，恢复慢慢来。dt 是离上一次多久
    double update(double v, double w, double dt)
    {
        double target = get_scale(v, w);
        if (is_someone_moving() && std::fabs(v) > params.person_speed)
        {
            target = std::min(target, params.person_speed / std::fabs(v));
        }
        scale = std::min(target, scale + params.recovery * dt);
        return scale;
    }

private:
    struct Frame
    {
        double time = 0.0;
        Pose2D laser; // 里程计坐标系
        sensor_msgs::msg::LaserScan scan;
    };

    // 离车体多远，在车体里面是 0
    double get_gap(const Point2D& p) const
    {
        return std::hypot(std::max({p.x - params.front, -params.rear - p.x, 0.0}),
                          std::max(std::fabs(p.y) - params.side, 0.0));
    }

    // 车走了 time 秒以后，这个点在车体坐标系里的哪里
    static Point2D move(const Point2D& point, double v, double w, double time)
    {
        const double yaw = w * time;
        const bool straight = std::fabs(w) < 1e-3;
        const Pose2D robot{straight ? v * time : v / w * std::sin(yaw), straight ? 0.0 : v / w * (1.0 - std::cos(yaw)),
                           yaw};
        const Pose2D moved = relative_to(robot, {point.x, point.y, 0.0});
        return {moved.x, moved.y};
    }

    // 那一帧里，激光能不能越过这个点看到更远的地方。旁边几条射线都要越过去，免得把墙角、门边当成新东西
    static bool was_empty(const Frame& frame, const Point2D& point)
    {
        const Pose2D p = relative_to(frame.laser, {point.x, point.y, 0.0});
        const double distance = std::hypot(p.x, p.y);
        const auto& scan = frame.scan;
        const double angle = normalize_angle(std::atan2(p.y, p.x) - scan.angle_min - M_PI) + M_PI;
        const int index = static_cast<int>(std::lround(angle / scan.angle_increment));
        const int side = std::max(2, static_cast<int>(std::ceil(0.06 / distance / scan.angle_increment)));
        if (index - side < 0 || index + side >= static_cast<int>(scan.ranges.size()))
        {
            return false;
        }
        for (int i = index - side; i <= index + side; ++i)
        {
            const float range = scan.ranges[i];
            if (std::isnan(range) || range < scan.range_min || range < distance + 0.15)
            {
                return false;
            }
        }
        return true;
    }

    Params params;
    std::vector<Point2D> points; // 最近一帧，base_link 坐标系
    std::deque<Frame> frames;    // 最近 compare_time 秒
    double scan_time = 0.0;
    double moving_time = -1e9; // 上次看到有人动
    double scale = 1.0;
};
} // namespace xju_elevator
