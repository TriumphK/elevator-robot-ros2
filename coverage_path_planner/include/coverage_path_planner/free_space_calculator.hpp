#pragma once

#include <vector>

#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/path.hpp"
#include "opencv2/core.hpp"
#include "rclcpp/logging.hpp"

namespace coverage_path_planner
{
inline rclcpp::Logger logger()
{
    return rclcpp::get_logger("coverage_path_planner");
}

struct CellIndex
{
    int row = 0;
    int col = 0;
    double theta = 0.0;
};

struct SimpleCellIndex
{
    int row = 0;
    int col = 0;
};

enum class InPolygonState : int
{
    out_of_polygon = -1,
    in_border = 1, // 在边界
    in_polygon = 2 // 在多边形内部，不包含边界
};

/*
    把地图按 model_size_cell 分成 cell，找出区域里能走的 cell
*/
class FreeSpaceCalculator
{
public:
    // free_threshold：代价不超过它的栅格才能走；border_cost：能走的栅格里有代价超过它的，就贴着障碍物走
    FreeSpaceCalculator(int free_threshold, int model_size_cell, int border_cost):
        free_threshold(free_threshold),
        model_size_cell(model_size_cell),
        border_cost(border_cost)
    {
    }

    // src 是整张地图，des 是分成 cell 之后的地图（只有 FREE_SPACE 和 LETHAL_OBSTACLE 两种值）
    void get_free_cell_in_polygon(const cv::Mat& src, cv::Mat& des, std::vector<CellIndex>& free_cells,
                                  const nav_msgs::msg::Path& planning_polygon,
                                  const nav2_costmap_2d::Costmap2D& rotated_costmap);

    const std::vector<std::vector<SimpleCellIndex>>& get_cells_poses() const
    {
        return cells_poses;
    }

    static bool in_line_cell(const CellIndex& cell, int x0, int y0, int x1, int y1);

    // 在 cell 分辨率下看，一个 cell 是否在多边形中
    static InPolygonState in_polygon_cell(const CellIndex& cell, const std::vector<CellIndex>& polygon);

private:
    // 在地图分辨率下看，一个 cell 的中心点是否在多边形中
    InPolygonState in_polygon_map(const CellIndex& cell, const nav_msgs::msg::Path& planning_polygon,
                                  const nav2_costmap_2d::Costmap2D& rotated_costmap) const;

    // 从 cell 里能走的栅格中选一个走
    SimpleCellIndex choose_pose(const cv::Mat& src, const CellIndex& cell,
                                const std::vector<SimpleCellIndex>& free_grids, bool in_border) const;

    int free_threshold;
    int model_size_cell;
    int border_cost;
    std::vector<std::vector<SimpleCellIndex>> cells_poses;
};
} // namespace coverage_path_planner
