#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "map_msgs/msg/occupancy_grid_update.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace xju_pnc
{
/*
    全局代价地图的本地副本，从 Nav2 发布的 OccupancyGrid 换算回 0-255 的代价值
*/
class CostmapView
{
public:
    static constexpr int UNKNOWN = 255;
    static constexpr int INSCRIBED = 253;

    void set_map(const nav_msgs::msg::OccupancyGrid& msg)
    {
        grid = msg;
    }

    void update_map(const map_msgs::msg::OccupancyGridUpdate& msg)
    {
        const int width = static_cast<int>(grid.info.width);
        const int height = static_cast<int>(grid.info.height);
        if (msg.x < 0 || msg.y < 0 || msg.x + static_cast<int>(msg.width) > width ||
            msg.y + static_cast<int>(msg.height) > height ||
            msg.data.size() != static_cast<size_t>(msg.width) * msg.height)
        {
            return; // 还没收到整张地图，或者地图刚换过大小
        }
        for (unsigned int y = 0; y < msg.height; ++y)
        {
            std::copy_n(msg.data.begin() + y * msg.width, msg.width, grid.data.begin() + (msg.y + y) * width + msg.x);
        }
    }

    bool empty() const
    {
        return grid.data.empty();
    }

    // 地图外面按未知处理
    int cost(double x, double y) const
    {
        const int i = static_cast<int>(std::floor((x - grid.info.origin.position.x) / grid.info.resolution));
        const int j = static_cast<int>(std::floor((y - grid.info.origin.position.y) / grid.info.resolution));
        if (empty() || i < 0 || j < 0 || i >= static_cast<int>(grid.info.width) ||
            j >= static_cast<int>(grid.info.height))
        {
            return UNKNOWN;
        }
        return to_cost(grid.data[static_cast<size_t>(j) * grid.info.width + i]);
    }

    // Nav2 发布时把 1-252 压缩到 1-98，253 变成 99，254 变成 100，255 变成 -1，这里反过来
    static int to_cost(int8_t value)
    {
        if (value < 0)
        {
            return UNKNOWN;
        }
        if (value == 0)
        {
            return 0;
        }
        return value >= 99 ? 154 + value : 1 + (value - 1) * 251 / 97;
    }

private:
    nav_msgs::msg::OccupancyGrid grid;
};
} // namespace xju_pnc
