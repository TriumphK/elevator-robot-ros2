#include "coverage_path_planner/free_space_calculator.hpp"

#include <algorithm>
#include <tuple>

namespace coverage_path_planner
{
void FreeSpaceCalculator::get_free_cell_in_polygon(const cv::Mat& src, cv::Mat& des, std::vector<CellIndex>& free_cells,
                                                   const nav_msgs::msg::Path& planning_polygon,
                                                   const nav2_costmap_2d::Costmap2D& rotated_costmap)
{
    const int rows = (src.rows + model_size_cell - 1) / model_size_cell;
    const int cols = (src.cols + model_size_cell - 1) / model_size_cell;
    des = cv::Mat(rows, cols, CV_8U, cv::Scalar(nav2_costmap_2d::LETHAL_OBSTACLE));
    free_cells.clear();
    cells_poses.assign(rows, std::vector<SimpleCellIndex>(cols, SimpleCellIndex{-1, -1}));

    // 多边形顶点换算成 cell，去掉重复的
    std::vector<CellIndex> polygon;
    for (const auto& pose : planning_polygon.poses)
    {
        int mx, my;
        rotated_costmap.worldToMapEnforceBounds(pose.pose.position.x, pose.pose.position.y, mx, my);
        const CellIndex corner{(src.rows - my - 1) / model_size_cell, mx / model_size_cell, 0.0};
        const bool duplicated = std::any_of(polygon.begin(), polygon.end(), [&](const CellIndex& p)
                                            { return p.row == corner.row && p.col == corner.col; });
        if (!duplicated)
        {
            polygon.push_back(corner);
        }
    }
    if (polygon.size() < 3)
    {
        RCLCPP_ERROR(logger(), "Zone is too small, it covers less than 3 cells.");
        return;
    }

    for (int r = 0; r < rows; ++r)
    {
        for (int c = 0; c < cols; ++c)
        {
            const CellIndex cell{r, c, 0.0};
            const auto state = in_polygon_cell(cell, polygon);
            const bool in_border = state == InPolygonState::in_border;
            // 压在边界上的 cell，中心点在多边形里才算
            if (state == InPolygonState::out_of_polygon ||
                (in_border && in_polygon_map(cell, planning_polygon, rotated_costmap) != InPolygonState::in_polygon))
            {
                continue;
            }

            std::vector<SimpleCellIndex> free_grids;
            for (int i = 0; i < model_size_cell && r * model_size_cell + i < src.rows; ++i)
            {
                for (int j = 0; j < model_size_cell && c * model_size_cell + j < src.cols; ++j)
                {
                    if (src.at<uchar>(r * model_size_cell + i, c * model_size_cell + j) <= free_threshold)
                    {
                        free_grids.push_back(SimpleCellIndex{i, j});
                    }
                }
            }
            if (free_grids.empty())
            {
                continue;
            }
            free_cells.push_back(cell);
            des.at<uchar>(r, c) = nav2_costmap_2d::FREE_SPACE;
            cells_poses[r][c] = choose_pose(src, cell, free_grids, in_border);
        }
    }
    RCLCPP_INFO(logger(), "Zone has %zu free cells.", free_cells.size());
}

SimpleCellIndex FreeSpaceCalculator::choose_pose(const cv::Mat& src, const CellIndex& cell,
                                                 const std::vector<SimpleCellIndex>& free_grids, bool in_border) const
{
    const int middle = model_size_cell / 2;
    auto cost = [&](const SimpleCellIndex& p)
    { return static_cast<int>(src.at<uchar>(cell.row * model_size_cell + p.row, cell.col * model_size_cell + p.col)); };

    // 附近没有障碍物，或者是边沿 cell，默认走中间；中间本身在障碍物里就不能走
    const bool middle_free = std::any_of(free_grids.begin(), free_grids.end(),
                                         [&](const SimpleCellIndex& p) { return p.row == middle && p.col == middle; });
    const bool near_obstacle = std::any_of(free_grids.begin(), free_grids.end(),
                                           [&](const SimpleCellIndex& p) { return cost(p) > border_cost; });
    if (middle_free && (in_border || !near_obstacle))
    {
        return SimpleCellIndex{middle, middle};
    }

    // 中间行能走时，在中间三行里挑代价最大的，也就是最贴近障碍物的，这样柱子周围也能覆盖到；代价相同时挑离中心近的
    std::vector<SimpleCellIndex> middle_grids;
    if (std::any_of(free_grids.begin(), free_grids.end(), [&](const SimpleCellIndex& p) { return p.row == middle; }))
    {
        std::copy_if(free_grids.begin(), free_grids.end(), std::back_inserter(middle_grids),
                     [&](const SimpleCellIndex& p) { return std::abs(p.row - middle) <= 1; });
    }
    const auto& candidates = middle_grids.empty() ? free_grids : middle_grids;
    auto key = [&](const SimpleCellIndex& p)
    {
        const int row_offset = std::abs(p.row - middle);
        return std::make_tuple(cost(p), -(row_offset + std::abs(p.col - middle)), -row_offset);
    };
    return *std::max_element(candidates.begin(), candidates.end(),
                             [&](const SimpleCellIndex& a, const SimpleCellIndex& b) { return key(a) < key(b); });
}

InPolygonState FreeSpaceCalculator::in_polygon_map(const CellIndex& cell, const nav_msgs::msg::Path& planning_polygon,
                                                   const nav2_costmap_2d::Costmap2D& rotated_costmap) const
{
    const int mx = cell.col * model_size_cell + model_size_cell / 2;
    const int my =
        static_cast<int>(rotated_costmap.getSizeInCellsY()) - (cell.row * model_size_cell + model_size_cell / 2) - 1;
    std::vector<CellIndex> polygon;
    for (const auto& pose : planning_polygon.poses)
    {
        int px, py;
        rotated_costmap.worldToMapEnforceBounds(pose.pose.position.x, pose.pose.position.y, px, py);
        polygon.push_back(CellIndex{py, px, 0.0});
    }
    return in_polygon_cell(CellIndex{my, mx, 0.0}, polygon);
}

bool FreeSpaceCalculator::in_line_cell(const CellIndex& cell, int x0, int y0, int x1, int y1)
{
    const int px = cell.row;
    const int py = cell.col;
    if (px > std::max(x0, x1) || px < std::min(x0, x1) || py > std::max(y0, y1) || py < std::min(y0, y1))
    {
        return false;
    }
    return (py - y0) * (x1 - x0) - (px - x0) * (y1 - y0) == 0;
}

InPolygonState FreeSpaceCalculator::in_polygon_cell(const CellIndex& cell, const std::vector<CellIndex>& polygon)
{
    if (polygon.size() < 3)
    {
        return InPolygonState::out_of_polygon;
    }
    const int p_x = cell.row;
    const int p_y = cell.col;
    int counter = 0;
    int p1_x = polygon.back().row;
    int p1_y = polygon.back().col;
    for (const auto& point : polygon)
    {
        const int p2_x = point.row;
        const int p2_y = point.col;
        if (in_line_cell(cell, p1_x, p1_y, p2_x, p2_y))
        {
            return InPolygonState::in_border;
        }
        // 从 cell 引一条射线，数和边的交点
        if (p1_y != p2_y && p_y >= std::min(p1_y, p2_y) && p_y < std::max(p1_y, p2_y) && p_x <= std::max(p1_x, p2_x))
        {
            const double x_inters = static_cast<double>((p_y - p1_y) * (p2_x - p1_x)) / (p2_y - p1_y) + p1_x;
            if (p1_x == p2_x || p_x <= x_inters)
            {
                ++counter;
            }
        }
        p1_x = p2_x;
        p1_y = p2_y;
    }
    return counter % 2 != 0 ? InPolygonState::in_polygon : InPolygonState::out_of_polygon;
}
} // namespace coverage_path_planner
