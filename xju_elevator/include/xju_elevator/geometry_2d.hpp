#pragma once

#include <cmath>

namespace xju_elevator
{
struct Point2D
{
    double x = 0.0;
    double y = 0.0;
};

struct Pose2D
{
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

inline double normalize_angle(double angle)
{
    return std::atan2(std::sin(angle), std::cos(angle));
}

// frame 坐标系里的点换算到 frame 所在的坐标系
inline Point2D transform(const Pose2D& frame, const Point2D& point)
{
    const double c = std::cos(frame.yaw);
    const double s = std::sin(frame.yaw);
    return {frame.x + c * point.x - s * point.y, frame.y + s * point.x + c * point.y};
}

// frame 坐标系里的位姿换算到 frame 所在的坐标系
inline Pose2D compose(const Pose2D& frame, const Pose2D& pose)
{
    const Point2D point = transform(frame, {pose.x, pose.y});
    return {point.x, point.y, normalize_angle(frame.yaw + pose.yaw)};
}

// 求 pose 在 frame 坐标系里的位姿
inline Pose2D relative_to(const Pose2D& frame, const Pose2D& pose)
{
    const double dx = pose.x - frame.x;
    const double dy = pose.y - frame.y;
    const double c = std::cos(frame.yaw);
    const double s = std::sin(frame.yaw);
    return {c * dx + s * dy, -s * dx + c * dy, normalize_angle(pose.yaw - frame.yaw)};
}
} // namespace xju_elevator
