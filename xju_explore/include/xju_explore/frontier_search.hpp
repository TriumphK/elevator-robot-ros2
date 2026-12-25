#pragma once

#include <optional>
#include <vector>

#include "geometry_msgs/msg/pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "opencv2/core.hpp"

namespace xju_explore
{
struct Frontier
{
    double x;
    double y;
    double yaw;
    double cost; // 越小越先去
};

struct FrontierParam
{
    double frontier_reso = 2.0; // 去过的边界点周围这么大范围内不再去第二次，单位 m
    double min_length = 1.2;    // 边界太短说明机器人过不去，单位 m
    bool nearest_first = true;  // true 先去近的，false 先去远的
};

/*
    边界搜索：在地图里找已知空地和未知区域的分界线，每段分界线给出一个可以去的点
*/
class FrontierSearch
{
public:
    explicit FrontierSearch(const FrontierParam& param): param(param)
    {
    }

    // 地图转成只有 100（障碍）、0（空地）、-1（未知）三种值
    void set_map(const nav_msgs::msg::OccupancyGrid& msg);

    const nav_msgs::msg::OccupancyGrid& get_map() const
    {
        return map;
    }

    // 下一个要去的点，返回空说明探索完了。不知道机器人在哪里时先去最靠近地图边缘的点
    std::optional<Frontier> get_frontier_point(const std::optional<geometry_msgs::msg::Pose>& pose);

    const std::vector<Frontier>& get_open_list() const
    {
        return open_list;
    }

private:
    void find_frontier_point();
    void check_current_frontier();
    void add_frontier_point(const cv::Point& pixel);
    cv::Mat frontier_img() const;
    // 自己是空地，周围有足够多的未知格子、没有障碍物
    bool frontier_valid(const Frontier& point) const;
    // 挪到附近离未知区域最远的空地上，朝向未知区域
    bool frontier_optimize(Frontier& point) const;
    double frontier_cost(const Frontier& point) const;
    // 地图外面返回 -2
    int cell(int i, int j) const;
    int to_cells(double length) const;

    FrontierParam param;
    nav_msgs::msg::OccupancyGrid map;
    std::optional<geometry_msgs::msg::Pose> current_pose;
    std::vector<Frontier> open_list;
    std::vector<Frontier> close_list;
};
} // namespace xju_explore
