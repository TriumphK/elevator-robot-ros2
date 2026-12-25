#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "opencv2/imgproc.hpp"

namespace xju_slam
{
// map 坐标系到 carto_map 坐标系的平面变换：p_map = R(theta) * p_carto + (x, y)
struct MapTransform
{
    double x;
    double y;
    double theta;
};

struct MapLine
{
    cv::Vec4i pixel; // 图像坐标 x0 y0 x1 y1
    double length;   // 像素
    double theta;    // 把这条线转成水平要旋转的角度
};

// 两条直线方向的夹角，直线没有正反，差 180 度算同一方向
inline double line_angle_diff(double a, double b)
{
    return std::abs(std::remainder(a - b, M_PI));
}

// 占据栅格转灰度图，图像第 0 行对应地图最上面一行
inline cv::Mat map_to_image(const nav_msgs::msg::OccupancyGrid& map)
{
    const int width = static_cast<int>(map.info.width);
    const int height = static_cast<int>(map.info.height);
    cv::Mat mat(height, width, CV_8U);
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            const int value = map.data[static_cast<size_t>(height - r - 1) * width + c];
            mat.at<uchar>(r, c) = value < 75 ? 0 : static_cast<uchar>(value);
        }
    }
    return mat;
}

// 找图里最长的直线，一般是最长的一面墙
inline std::optional<MapLine> find_longest_line(const cv::Mat& mat, double min_length)
{
    cv::Mat edge;
    cv::Canny(mat, edge, 75, 99, 3);
    std::vector<cv::Vec4i> lines;
    cv::HoughLinesP(edge, lines, 1, CV_PI / 180, 30, min_length, 10);
    if (lines.empty())
    {
        return std::nullopt;
    }
    auto length = [](const cv::Vec4i& line) { return std::hypot(line[2] - line[0], line[3] - line[1]); };
    auto longest = *std::max_element(lines.begin(), lines.end(),
                                     [&](const cv::Vec4i& a, const cv::Vec4i& b) { return length(a) < length(b); });
    return MapLine{longest, length(longest), std::atan2(longest[3] - longest[1], longest[2] - longest[0])};
}

// 绕地图中心旋转占据栅格，返回旋转后的地图，transform 是对应的坐标变换
inline nav_msgs::msg::OccupancyGrid rotate_map(const nav_msgs::msg::OccupancyGrid& map, double theta,
                                               MapTransform& transform)
{
    const double cos_t = std::cos(theta);
    const double sin_t = std::sin(theta);
    const double resolution = map.info.resolution;
    const int width_old = static_cast<int>(map.info.width);
    const int height_old = static_cast<int>(map.info.height);
    const double origin_x = map.info.origin.position.x;
    const double origin_y = map.info.origin.position.y;
    const double center_x = origin_x + width_old * resolution / 2.0;
    const double center_y = origin_y + height_old * resolution / 2.0;
    const int width = static_cast<int>(std::abs(width_old * cos_t) + std::abs(height_old * sin_t));
    const int height = static_cast<int>(std::abs(width_old * sin_t) + std::abs(height_old * cos_t));

    nav_msgs::msg::OccupancyGrid result;
    result.header = map.header;
    result.info = map.info;
    result.info.width = width;
    result.info.height = height;
    result.info.origin.position.x = center_x - width * resolution / 2.0;
    result.info.origin.position.y = center_y - height * resolution / 2.0;
    result.data.assign(static_cast<size_t>(width) * height, -1);
    for (int j = 0; j < height; ++j)
    {
        for (int i = 0; i < width; ++i)
        {
            // 新地图的格子中心反向旋转回旧地图，取旧地图那一格的值
            const double dx = result.info.origin.position.x + (i + 0.5) * resolution - center_x;
            const double dy = result.info.origin.position.y + (j + 0.5) * resolution - center_y;
            const int ii = static_cast<int>(std::floor((center_x + dx * cos_t + dy * sin_t - origin_x) / resolution));
            const int jj = static_cast<int>(std::floor((center_y - dx * sin_t + dy * cos_t - origin_y) / resolution));
            if (ii >= 0 && ii < width_old && jj >= 0 && jj < height_old)
            {
                result.data[static_cast<size_t>(j) * width + i] = map.data[static_cast<size_t>(jj) * width_old + ii];
            }
        }
    }
    transform.x = center_x - center_x * cos_t + center_y * sin_t;
    transform.y = center_y - center_x * sin_t - center_y * cos_t;
    transform.theta = theta;
    return result;
}
} // namespace xju_slam
