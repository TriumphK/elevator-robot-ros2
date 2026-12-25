#pragma once

#include <utility>
#include <vector>

#include "pcl/point_cloud.h"
#include "pcl/point_types.h"

namespace xju_perception
{
using PointCloud = pcl::PointCloud<pcl::PointXYZI>;

// 保留水平距离在 [min_range, max_range] 以内的点，并去掉打在自己车身上的点（激光周围 car_size 见方）
PointCloud remove_by_range(const PointCloud& cloud, double min_range, double max_range, double car_size);

struct GroundParam
{
    double sensor_height = 0.68;    // 激光离地高度
    double clip_height = 1.0;       // 比激光高出这么多的点不要
    double min_distance = 0.2;      // 太近的点不要
    double radial_angle = 0.18;     // 按水平角度分扇区，单位度
    double general_max_slope = 5.0; // 整个地面的最大坡度，单位度
    double local_max_slope = 8.0;   // 相邻两点之间的最大坡度，单位度
    double min_height = 0.05;       // 相邻两点的高度差小于它都算同一个面
    double reclass_distance = 0.2;  // 离前一个点超过它时重新判断
};

/*
    地面分割：每个扇区里的点从近到远排好，逐个和前一个点比较坡度，坡度小的是地面
    ---点云要在激光坐标系下，返回 {地面, 非地面}
*/
class GroundFilter
{
public:
    explicit GroundFilter(const GroundParam& param): param(param)
    {
    }

    std::pair<PointCloud, PointCloud> process(const PointCloud& cloud) const;

private:
    struct RadialPoint
    {
        double radius;
        double height;
        size_t index;
    };

    void classify(const std::vector<RadialPoint>& points, std::vector<bool>& is_ground) const;

    GroundParam param;
};
} // namespace xju_perception
