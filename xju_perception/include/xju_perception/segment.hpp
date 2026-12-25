#pragma once

#include <vector>

#include "xju_perception/point_cloud_filter.hpp"

namespace xju_perception
{
/*
    密度聚类：水平距离小于 eps 的点连成一片，一片里至少有一个点周围有 min_pts 个邻居才算一个物体
    ---和标准 DBSCAN 不同的是，非核心点也会继续往外连，这一点和原来的实现保持一致
    ---先把点放进小方格，同一格里的点一定互相连着，所以只要格子之间比较，点云很密时也不慢
*/
std::vector<PointCloud> db_scan(const PointCloud& cloud, double eps, int min_pts);
} // namespace xju_perception
