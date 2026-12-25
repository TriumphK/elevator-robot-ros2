#pragma once

#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/path.hpp"
#include "opencv2/imgproc.hpp"

#include "coverage_path_planner/bezier_trajectory_generator_waypoint.hpp"
#include "coverage_path_planner/free_space_calculator.hpp"

namespace coverage_path_planner
{
struct CoverageParam
{
    int size_of_cell = 7;    // 一个 cell 有几个栅格宽，等于覆盖路径的行距
    int free_threshold = 75; // 代价不超过它的栅格才能走（0-254）
    int border_cost =
        nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE; // 能走的栅格里有代价超过它的，就贴着障碍物走，默认不开启
    std::string debug_path; // 不为空时把中间结果写到 <debug_path>origin.txt 等文件
};

/*
    全覆盖路径规划
    ---把区域外接矩形的长边转到水平方向，按 size_of_cell 分成 cell，再依次走遍所有能走的 cell
    ---弓字形按行走，回字形从外圈往里绕；拐角用贝塞尔曲线平滑
*/
class CoveragePathPlanner
{
    // 1：直线中点，需要删除；2：间断点，该点前后的点属于不同组
    enum class CoarsePathSeparate : int
    {
        delete_point = 1,
        break_point = 2
    };

    enum class CleanAreaType : uint8_t
    {
        zigzag = 0,
        backshaped = 1
    };

public:
    CoveragePathPlanner(const nav_msgs::msg::OccupancyGrid& grid, const nav_msgs::msg::Path& polygon,
                        uint8_t clean_area_type, const CoverageParam& param);

    // 第一条是沿边界的路径（边界上没有障碍物时才有），后面是区域内的覆盖路径
    std::vector<nav_msgs::msg::Path> get_path_interface();

private:
    using StartPoint = std::tuple<double, double, uint32_t, uint32_t, CellIndex>;

    bool initialize_mats();
    void initialize_neural_mat(const cv::Mat& src, cv::Mat& des) const;
    std::optional<std::vector<CellIndex>> get_zigzag_indexed_path();
    std::optional<std::vector<CellIndex>> get_backshaped_indexed_path();
    // 当前 cell 周围没有可走的 cell 时，跳到最近的一个
    std::optional<CellIndex> get_nearest_cell(const CellIndex& cur_point) const;
    std::vector<nav_msgs::msg::Path> split_to_way_points();
    void rotate_back(std::vector<nav_msgs::msg::Path>& paths) const;
    nav_msgs::msg::Path get_bezier_optimized_path(const nav_msgs::msg::Path& path) const;
    void adjust_border(const nav_msgs::msg::Path& cover, nav_msgs::msg::Path& border) const;
    bool save_border(nav_msgs::msg::Path& border) const;
    std::optional<StartPoint> get_start_point() const;
    double calculate_polygon_inclination(const nav_msgs::msg::Path& polygon) const;
    nav_msgs::msg::Path polygon_cutter(const nav_msgs::msg::Path& polygon) const;
    void rotate_map_polygon();
    std::shared_ptr<nav2_costmap_2d::Costmap2D> grid2costmap(const nav_msgs::msg::OccupancyGrid& grid) const;
    cv::Mat costmap2cv_mat(const nav2_costmap_2d::Costmap2D& costmap) const;
    // 起点在区域中心下方时优先向上走，反之优先向下
    void change_weight_tiny(uint32_t first_y);
    bool is_clockwise(const nav_msgs::msg::Path& path) const;
    void save_debug(const std::string& name, const std::vector<nav_msgs::msg::Path>& paths) const;

    static double dist2(const geometry_msgs::msg::PoseStamped& p1, const geometry_msgs::msg::PoseStamped& p2)
    {
        return std::pow(p1.pose.position.x - p2.pose.position.x, 2) +
               std::pow(p1.pose.position.y - p2.pose.position.y, 2);
    }

    CleanAreaType clean_area_type;
    CoverageParam param;

    std::vector<CellIndex> free_cells;
    std::vector<nav_msgs::msg::Path> coarse_path;
    std::vector<nav_msgs::msg::Path> fine_path;
    // 每个 cell 实际要走的栅格：远离障碍物时是 cell 中心，靠近障碍物时是代价最大的可走栅格，完全在障碍物里是 (-1, -1)
    std::vector<std::vector<SimpleCellIndex>> cells_poses;

    nav_msgs::msg::Path planning_polygon; // 旋转之后的区域
    nav_msgs::msg::Path border_polygon;   // 旋转之前的区域

    std::shared_ptr<nav2_costmap_2d::Costmap2D> origin_costmap;
    std::shared_ptr<nav2_costmap_2d::Costmap2D> rotated_costmap;

    cv::Point2d center;
    cv::Mat rotated_mat;
    cv::Mat scale_mat;
    cv::Mat neural_mat;

    bool initialized = false;
    float weight_tiny;
    double angle = 0.0;
    double resolution = 0.0;
};
} // namespace coverage_path_planner
