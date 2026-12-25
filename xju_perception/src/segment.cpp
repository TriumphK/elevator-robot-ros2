#include "xju_perception/segment.hpp"

#include <cmath>
#include <numeric>
#include <unordered_map>

namespace xju_perception
{
namespace
{
// 并查集
int find_root(std::vector<int>& parent, int i)
{
    while (parent[i] != i)
    {
        parent[i] = parent[parent[i]];
        i = parent[i];
    }
    return i;
}

bool is_near(const pcl::PointXYZI& a, const pcl::PointXYZI& b, float eps2)
{
    return (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) < eps2;
}
} // namespace

std::vector<PointCloud> db_scan(const PointCloud& cloud, double eps, int min_pts)
{
    const float eps2 = static_cast<float>(eps * eps);
    // 格子边长取 eps / 1.5，对角线比 eps 短；相邻两格以内的点才可能连上
    const double size = eps / 1.5;
    std::unordered_map<int64_t, int> grid_index;
    std::vector<std::vector<int>> grids;
    std::vector<std::pair<int, int>> grid_xy;
    std::vector<int> point_grid(cloud.size());
    auto key = [](int x, int y) { return (static_cast<int64_t>(x) << 32) ^ static_cast<uint32_t>(y); };
    for (size_t i = 0; i < cloud.size(); ++i)
    {
        const int x = static_cast<int>(std::floor(cloud[i].x / size));
        const int y = static_cast<int>(std::floor(cloud[i].y / size));
        const auto [it, inserted] = grid_index.try_emplace(key(x, y), static_cast<int>(grids.size()));
        if (inserted)
        {
            grids.emplace_back();
            grid_xy.emplace_back(x, y);
        }
        grids[it->second].push_back(static_cast<int>(i));
        point_grid[i] = it->second;
    }

    std::vector<int> parent(grids.size());
    std::iota(parent.begin(), parent.end(), 0);
    std::vector<int> neighbor_num(cloud.size(), 0);
    for (size_t g = 0; g < grids.size(); ++g)
    {
        // 格子里的点够多，每个点都是核心点，不用再数
        const bool dense = static_cast<int>(grids[g].size()) > min_pts;
        for (const int i : grids[g])
        {
            neighbor_num[i] = static_cast<int>(grids[g].size()) - 1;
        }
        for (int dx = -2; dx <= 2; ++dx)
        {
            for (int dy = -2; dy <= 2; ++dy)
            {
                const auto it = grid_index.find(key(grid_xy[g].first + dx, grid_xy[g].second + dy));
                if ((dx == 0 && dy == 0) || it == grid_index.end())
                {
                    continue;
                }
                const int other = it->second;
                bool connected = find_root(parent, static_cast<int>(g)) == find_root(parent, other);
                if (dense && connected)
                {
                    continue;
                }
                for (const int i : grids[g])
                {
                    for (const int j : grids[other])
                    {
                        if (!is_near(cloud[i], cloud[j], eps2))
                        {
                            continue;
                        }
                        ++neighbor_num[i];
                        if (!connected)
                        {
                            parent[find_root(parent, static_cast<int>(g))] = find_root(parent, other);
                            connected = true;
                        }
                        if (dense)
                        {
                            break;
                        }
                    }
                    if (dense && connected)
                    {
                        break;
                    }
                }
            }
        }
    }

    // 有核心点的那几片才是物体，按第一个核心点出现的先后编号
    std::unordered_map<int, int> cluster_index;
    for (size_t i = 0; i < cloud.size(); ++i)
    {
        if (neighbor_num[i] >= min_pts)
        {
            cluster_index.try_emplace(find_root(parent, point_grid[i]), static_cast<int>(cluster_index.size()));
        }
    }
    std::vector<PointCloud> clusters(cluster_index.size());
    for (size_t i = 0; i < cloud.size(); ++i)
    {
        const auto it = cluster_index.find(find_root(parent, point_grid[i]));
        if (it != cluster_index.end())
        {
            clusters[it->second].push_back(cloud[i]);
        }
    }
    return clusters;
}
} // namespace xju_perception
