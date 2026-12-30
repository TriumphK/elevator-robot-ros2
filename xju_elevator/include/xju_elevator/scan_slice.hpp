#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>

#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2/LinearMath/Transform.h"

namespace xju_elevator
{
/*
    把三维激光的点云、深度图切成一层，做成和二维激光一样的 LaserScan，二维激光坏了时顶上
    ---只取离地 min_height 到 max_height 的点，每个方向保留最近的一个
    ---看得到更远处的方向填 inf，表示 range_max 以内没有东西；一个点都没有的方向填 nan，表示不知道
    ---输出坐标系要求水平
*/
struct SliceParams
{
    double min_height = 0.10; // 离地高度 m
    double max_height = 1.20;
    double base_height = 0.07; // base_link 离地多高 m
    double range_min = 0.2;
    double range_max = 20.0;
    int bins = 720;
};

class ScanSlice
{
public:
    explicit ScanSlice(const SliceParams& params): params(params)
    {
        scan.angle_min = -M_PI;
        scan.angle_max = M_PI - 2.0 * M_PI / params.bins;
        scan.angle_increment = 2.0 * M_PI / params.bins;
        scan.range_min = params.range_min;
        scan.range_max = params.range_max;
        scan.ranges.assign(params.bins, std::numeric_limits<float>::quiet_NaN());
    }

    // in_base 是点在 base_link 里的位置，in_scan 是在输出坐标系里的
    void add(const tf2::Vector3& in_base, const tf2::Vector3& in_scan)
    {
        const double height = in_base.z() + params.base_height;
        const double range = std::hypot(in_scan.x(), in_scan.y());
        if (height < params.min_height || height > params.max_height || range < params.range_min)
        {
            return;
        }
        const int index =
            static_cast<int>(std::lround((std::atan2(in_scan.y(), in_scan.x()) + M_PI) / scan.angle_increment));
        float& value = scan.ranges[index >= params.bins ? 0 : index];
        if (range > params.range_max)
        {
            value = std::isnan(value) ? std::numeric_limits<float>::infinity() : value;
        }
        else if (!(value <= range))
        {
            value = static_cast<float>(range);
        }
    }

    sensor_msgs::msg::LaserScan scan;

private:
    SliceParams params;
};

// sensor_to_base：点云坐标系到 base_link。base_to_scan：base_link 到输出坐标系
inline sensor_msgs::msg::LaserScan slice_cloud(const sensor_msgs::msg::PointCloud2& cloud,
                                               const tf2::Transform& sensor_to_base, const tf2::Transform& base_to_scan,
                                               const SliceParams& params)
{
    ScanSlice slice(params);
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z)
    {
        if (std::isfinite(*x) && std::isfinite(*y) && std::isfinite(*z))
        {
            const tf2::Vector3 in_base = sensor_to_base * tf2::Vector3(*x, *y, *z);
            slice.add(in_base, base_to_scan * in_base);
        }
    }
    slice.scan.header.stamp = cloud.header.stamp;
    return slice.scan;
}

// 深度图，支持 32FC1（m）和 16UC1（mm）。每隔 stride 行、列取一个点
// 按 REP 118，inf 是太远了没有返回，nan 和 0 是没有测出来
inline sensor_msgs::msg::LaserScan slice_depth(const sensor_msgs::msg::Image& image,
                                               const sensor_msgs::msg::CameraInfo& info,
                                               const tf2::Transform& optical_to_base,
                                               const tf2::Transform& base_to_scan, const SliceParams& params,
                                               int stride = 3)
{
    ScanSlice slice(params);
    const bool is_float = image.encoding == "32FC1";
    const size_t pixel_size = is_float ? sizeof(float) : sizeof(uint16_t);
    for (uint32_t row = 0; row < image.height; row += stride)
    {
        const uint8_t* line = image.data.data() + static_cast<size_t>(row) * image.step;
        for (uint32_t col = 0; col < image.width; col += stride)
        {
            double depth = 0.0;
            if (is_float)
            {
                float value = 0.0F;
                std::memcpy(&value, line + col * pixel_size, pixel_size);
                depth = value;
            }
            else
            {
                uint16_t value = 0;
                std::memcpy(&value, line + col * pixel_size, pixel_size);
                depth = value * 0.001;
            }
            if (std::isnan(depth) || depth <= 0.0)
            {
                continue;
            }
            depth = std::min(depth, 1.1 * params.range_max); // inf 当作刚好超出范围
            const tf2::Vector3 point((col - info.k[2]) / info.k[0] * depth, (row - info.k[5]) / info.k[4] * depth,
                                     depth);
            const tf2::Vector3 in_base = optical_to_base * point;
            slice.add(in_base, base_to_scan * in_base);
        }
    }
    slice.scan.header.stamp = image.header.stamp;
    return slice.scan;
}

// 切好的一层变成点云，给代价地图用。没有东西的方向放一个刚好在 range_max 的点，用来清掉路上的障碍，
// 代价地图的 obstacle_max_range 要比 range_max 小，不然会当成障碍
inline sensor_msgs::msg::PointCloud2 to_cloud(const sensor_msgs::msg::LaserScan& scan)
{
    sensor_msgs::msg::PointCloud2 cloud;
    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(static_cast<size_t>(std::count_if(scan.ranges.begin(), scan.ranges.end(),
                                                      [](float range) { return !std::isnan(range); })));
    sensor_msgs::PointCloud2Iterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> z(cloud, "z");
    for (size_t i = 0; i < scan.ranges.size(); ++i)
    {
        if (!std::isnan(scan.ranges[i]))
        {
            const float range = std::min(scan.ranges[i], scan.range_max);
            const float angle = scan.angle_min + static_cast<float>(i) * scan.angle_increment;
            *x = range * std::cos(angle);
            *y = range * std::sin(angle);
            *z = 0.0F;
            ++x;
            ++y;
            ++z;
        }
    }
    cloud.header = scan.header;
    return cloud;
}
} // namespace xju_elevator
