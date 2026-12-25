#include "coverage_path_planner/coverage_path_planner.hpp"

#include <algorithm>
#include <cfloat>
#include <climits>
#include <fstream>

namespace coverage_path_planner
{
using nav2_costmap_2d::FREE_SPACE;
using nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
using nav2_costmap_2d::LETHAL_OBSTACLE;
using nav2_costmap_2d::NO_INFORMATION;

namespace
{
const int LOOP_MAX = 9000;
const long CHECK_MAX = 20;
const double ZERO = 1E-5;
const double AMPLIFY = 2.0;
const double CHECK_DIST = 2.0;
const float C_0 = 50;
const float OUT_SCORE = -250;
const float WEIGHT_TINY = -1;
const double PATH_STEP = 0.05;

// OccupancyGrid 的 0-100 换算回代价值，是 Nav2 发布代价地图时那张换算表的逆运算
unsigned char to_cost(int8_t value)
{
    if (value < 0)
    {
        return NO_INFORMATION;
    }
    if (value == 0)
    {
        return FREE_SPACE;
    }
    if (value >= 100)
    {
        return LETHAL_OBSTACLE;
    }
    if (value == 99)
    {
        return INSCRIBED_INFLATED_OBSTACLE;
    }
    return static_cast<unsigned char>(1 + (value - 1) * 251 / 97);
}
} // namespace

CoveragePathPlanner::CoveragePathPlanner(const nav_msgs::msg::OccupancyGrid& grid, const nav_msgs::msg::Path& polygon,
                                         uint8_t clean_area_type, const CoverageParam& param):
    clean_area_type(static_cast<CleanAreaType>(clean_area_type)),
    param(param),
    weight_tiny(WEIGHT_TINY)
{
    if (polygon.poses.size() < 3 || grid.data.empty() || param.size_of_cell <= 0)
    {
        RCLCPP_ERROR(logger(), "Need a costmap and a zone with at least 3 points.");
        return;
    }
    origin_costmap = grid2costmap(grid);
    planning_polygon = polygon_cutter(polygon);
    border_polygon = planning_polygon;
    angle = calculate_polygon_inclination(planning_polygon);
    rotate_map_polygon();
    initialized = initialize_mats();
}

std::vector<nav_msgs::msg::Path> CoveragePathPlanner::get_path_interface()
{
    coarse_path.clear();
    fine_path.clear();
    if (!initialized)
    {
        RCLCPP_ERROR(logger(), "uninitialized!");
        return {};
    }

    const auto cells =
        clean_area_type == CleanAreaType::backshaped ? get_backshaped_indexed_path() : get_zigzag_indexed_path();
    if (!cells)
    {
        return {};
    }

    // cell 序号换算成旋转后地图里的坐标，相邻两点离得太远就断开成两条
    const double dist_threshold = std::pow(AMPLIFY * resolution * param.size_of_cell, 2);
    const auto size_y = rotated_costmap->getSizeInCellsY();
    nav_msgs::msg::Path path_pool;
    for (const auto& cell : cells.value())
    {
        geometry_msgs::msg::PoseStamped pose;
        const auto& cell_pose = cells_poses[cell.row][cell.col];
        rotated_costmap->mapToWorld(static_cast<uint32_t>(cell.col * param.size_of_cell + cell_pose.col),
                                    static_cast<uint32_t>(size_y - (cell.row * param.size_of_cell + cell_pose.row) - 1),
                                    pose.pose.position.x, pose.pose.position.y);
        if (!path_pool.poses.empty() && dist2(pose, path_pool.poses.back()) > dist_threshold)
        {
            coarse_path.push_back(path_pool);
            path_pool.poses.clear();
        }
        path_pool.poses.push_back(pose);
    }
    coarse_path.push_back(path_pool);

    // 后面用 orientation.z 存方向角、orientation.x 存 CoarsePathSeparate 标记，最后再换成四元数
    for (auto& path : coarse_path)
    {
        for (size_t i = 0; i + 1 < path.poses.size(); ++i)
        {
            const auto& from = path.poses[i].pose.position;
            const auto& to = path.poses[i + 1].pose.position;
            path.poses[i].pose.orientation.z = std::atan2(to.y - from.y, to.x - from.x);
        }
        if (path.poses.size() > 1)
        {
            path.poses.back().pose.orientation.z = path.poses[path.poses.size() - 2].pose.orientation.z;
        }
    }
    save_debug("origin.txt", coarse_path);

    auto way_points = split_to_way_points();
    save_debug("cutdown.txt", way_points);
    rotate_back(way_points);
    save_debug("rotateback.txt", way_points);

    // 每一小段用贝塞尔曲线连起来
    std::vector<nav_msgs::msg::Path> smooth_paths;
    for (size_t i = 0; i < way_points.size(); ++i)
    {
        auto smooth = get_bezier_optimized_path(way_points[i]);
        if (smooth.poses.size() < 2)
        {
            continue;
        }
        if (i != way_points.size() - 1)
        {
            smooth.poses.pop_back(); // 和下一段的起点重复
        }
        smooth_paths.push_back(smooth);
    }

    nav_msgs::msg::Path border;
    if (save_border(border))
    {
        RCLCPP_INFO(logger(), "Save border.");
        adjust_border(way_points.front(), border);
        fine_path.push_back(border);
    }
    else
    {
        RCLCPP_WARN(logger(), "Border is not free.");
    }

    // 首尾相接的小段合并成一条
    nav_msgs::msg::Path path_temp;
    for (size_t i = 0; i < smooth_paths.size(); ++i)
    {
        path_temp.poses.insert(path_temp.poses.end(), smooth_paths[i].poses.begin(), smooth_paths[i].poses.end());
        if (i + 1 < smooth_paths.size() && dist2(smooth_paths[i].poses.back(), smooth_paths[i + 1].poses.front()) > 0.1)
        {
            fine_path.push_back(path_temp);
            path_temp.poses.clear();
        }
    }
    if (!path_temp.poses.empty())
    {
        fine_path.push_back(path_temp);
    }
    save_debug("optimize.txt", fine_path);
    RCLCPP_INFO(logger(), "Generate %zu paths.", fine_path.size());
    return fine_path;
}

// 删掉直线中间的点，在拐角前后断开
std::vector<nav_msgs::msg::Path> CoveragePathPlanner::split_to_way_points()
{
    const double delete_point = static_cast<double>(CoarsePathSeparate::delete_point);
    const double break_point = static_cast<double>(CoarsePathSeparate::break_point);
    std::vector<nav_msgs::msg::Path> result;
    for (auto& path : coarse_path)
    {
        auto& poses = path.poses;
        const int size = static_cast<int>(poses.size());
        auto theta = [&](int i) { return poses[i].pose.orientation.z; };
        auto mark = [&](int i) -> double& { return poses[i].pose.orientation.x; };
        mark(size - 1) = break_point; // 每条路径的终点都是间断点
        for (int i = 1; i < size - 1; ++i)
        {
            // 掉头
            if (std::abs(std::abs(theta(i - 1) - theta(i)) - M_PI) < ZERO && theta(i) == theta(i + 1))
            {
                mark(i - 1) = delete_point;
                mark(i + 1) = break_point;
            }
            // 直 直
            if (theta(i - 1) == theta(i) && theta(i) == theta(i + 1) && mark(i) != break_point)
            {
                mark(i) = delete_point;
            }
            // 弯 直 直
            if (i >= 2 && theta(i - 2) != theta(i - 1) && theta(i - 1) == theta(i) && theta(i) == theta(i + 1))
            {
                mark(i) = break_point;
            }
            // 直 直 弯
            if (i >= 2 && theta(i - 2) == theta(i - 1) && theta(i - 1) == theta(i) && theta(i) != theta(i + 1))
            {
                mark(i) = break_point;
            }
            if (size > 5 && i >= 2 && theta(i - 1) != theta(i) && mark(i - 2) != break_point)
            {
                mark(i - 1) = break_point;
            }
        }

        nav_msgs::msg::Path segment;
        for (const auto& pose : poses)
        {
            if (pose.pose.orientation.x != delete_point)
            {
                segment.poses.push_back(pose);
            }
            if (pose.pose.orientation.x == break_point)
            {
                result.push_back(segment);
                segment.poses.clear();
                segment.poses.push_back(pose);
            }
        }
        result.push_back(segment);
    }
    return result;
}

void CoveragePathPlanner::rotate_back(std::vector<nav_msgs::msg::Path>& paths) const
{
    if (angle == 0.0)
    {
        return;
    }
    const double cos_an = std::cos(-angle);
    const double sin_an = std::sin(-angle);
    for (auto& path : paths)
    {
        for (auto& pose : path.poses)
        {
            const double dx = pose.pose.position.x - center.x;
            const double dy = pose.pose.position.y - center.y;
            pose.pose.position.x = center.x + dx * cos_an - dy * sin_an;
            pose.pose.position.y = center.y + dx * sin_an + dy * cos_an;
        }
    }
}

bool CoveragePathPlanner::initialize_mats()
{
    rotated_mat = costmap2cv_mat(*rotated_costmap);
    if (rotated_mat.empty())
    {
        return false;
    }
    FreeSpaceCalculator calculator(param.free_threshold, param.size_of_cell, param.border_cost);
    calculator.get_free_cell_in_polygon(rotated_mat, scale_mat, free_cells, planning_polygon, *rotated_costmap);
    cells_poses = calculator.get_cells_poses();
    neural_mat = cv::Mat(scale_mat.rows, scale_mat.cols, CV_32F);
    initialize_neural_mat(scale_mat, neural_mat);
    return !neural_mat.empty();
}

void CoveragePathPlanner::initialize_neural_mat(const cv::Mat& src, cv::Mat& des) const
{
    for (int i = 0; i < des.rows; ++i)
    {
        for (int j = 0; j < des.cols; ++j)
        {
            if (src.at<uchar>(i, j) == LETHAL_OBSTACLE)
            {
                des.at<float>(i, j) = -FLT_MAX;
            }
            else
            {
                des.at<float>(i, j) = C_0 - static_cast<float>(j) / static_cast<float>(des.cols);
            }
        }
    }
}

std::optional<CellIndex> CoveragePathPlanner::get_nearest_cell(const CellIndex& cur_point) const
{
    int min_dist = INT_MAX;
    std::optional<CellIndex> nearest;
    for (const auto& cell : free_cells)
    {
        if (neural_mat.at<float>(cell.row, cell.col) <= 0)
        {
            continue;
        }
        const int dist = (cur_point.row - cell.row) * (cur_point.row - cell.row) +
                         (cur_point.col - cell.col) * (cur_point.col - cell.col);
        if (dist < min_dist)
        {
            min_dist = dist;
            nearest = cell;
        }
    }
    if (nearest)
    {
        nearest->theta = std::atan2(nearest->col - cur_point.col, nearest->row - cur_point.row) / M_PI * 180;
        if (nearest->theta < 0)
        {
            nearest->theta += 360;
        }
        RCLCPP_DEBUG(logger(), "Jump from [%d, %d] to [%d, %d].", cur_point.row, cur_point.col, nearest->row,
                     nearest->col);
    }
    return nearest;
}

std::optional<std::vector<CellIndex>> CoveragePathPlanner::get_zigzag_indexed_path()
{
    if (free_cells.empty())
    {
        RCLCPP_ERROR(logger(), "No free space!");
        return std::nullopt;
    }
    const auto start = get_start_point();
    if (!start)
    {
        RCLCPP_ERROR(logger(), "Failed to set initial pose in map!");
        return std::nullopt;
    }
    change_weight_tiny(std::get<3>(start.value()));

    std::vector<CellIndex> indexed_path;
    CellIndex cur_point = std::get<4>(start.value());
    indexed_path.push_back(cur_point);
    // 处理起点在右侧或者右侧有障碍物的情况
    cur_point.theta =
        (cur_point.col == neural_mat.cols - 1 || neural_mat.at<float>(cur_point.row, cur_point.col + 1) == -FLT_MAX)
            ? 180
            : 0;

    // 只往右（0 度）和左（180 度）走，走不动了就跳到最近的 cell
    const std::vector<float> theta_vec = {0, 180};
    for (int loop = 0; loop < LOOP_MAX; ++loop)
    {
        neural_mat.at<float>(cur_point.row, cur_point.col) = OUT_SCORE;
        size_t max_index = 0;
        float max_v = OUT_SCORE - 1;
        for (size_t id = 0; id < theta_vec.size(); ++id)
        {
            float delta_theta = std::abs(theta_vec[id] - static_cast<float>(cur_point.theta));
            if (delta_theta > 180)
            {
                delta_theta = 360 - delta_theta;
            }
            const float e = 1 - delta_theta / 180;
            float v = -FLT_MAX;
            if (id == 0 && cur_point.col != neural_mat.cols - 1)
            {
                v = neural_mat.at<float>(cur_point.row, cur_point.col + 1) + C_0 * e;
            }
            if (id == 1 && cur_point.col != 0)
            {
                v = neural_mat.at<float>(cur_point.row, cur_point.col - 1) + C_0 * e + weight_tiny;
            }
            if (v > max_v || (v == max_v && id > max_index))
            {
                max_v = v;
                max_index = id;
            }
        }

        if (max_v > 0)
        {
            cur_point.col += max_index == 0 ? 1 : -1;
            cur_point.theta = theta_vec[max_index];
        }
        else
        {
            const auto nearest = get_nearest_cell(cur_point);
            if (!nearest)
            {
                RCLCPP_INFO(logger(), "The program has gone through %zu steps.", indexed_path.size());
                return indexed_path;
            }
            cur_point = nearest.value();
        }
        indexed_path.push_back(cur_point);
    }

    RCLCPP_WARN(logger(), "Zone is too big, loop reaches max(%d).", LOOP_MAX);
    return indexed_path;
}

std::optional<std::vector<CellIndex>> CoveragePathPlanner::get_backshaped_indexed_path()
{
    if (free_cells.empty())
    {
        RCLCPP_ERROR(logger(), "No free space!");
        return std::nullopt;
    }
    const auto start = get_start_point();
    if (!start)
    {
        RCLCPP_ERROR(logger(), "Failed to set initial pose in map!");
        return std::nullopt;
    }

    // 八个方向：序号 x 45 度、行增量、列增量，逆时针排列
    using dir_t = std::tuple<int, int, int>;
    std::vector<dir_t> directs{{0, 0, 1},  {1, -1, 1}, {2, -1, 0}, {3, -1, -1},
                               {4, 0, -1}, {5, 1, -1}, {6, 1, 0},  {7, 1, 1}};
    const bool clockwise = is_clockwise(border_polygon);
    if (clockwise)
    {
        std::reverse(directs.begin(), directs.end());
    }

    std::vector<CellIndex> indexed_path;
    CellIndex cur_point = std::get<4>(start.value());
    cur_point.theta = clockwise ? 180 : 0;
    indexed_path.push_back(cur_point);
    int current_theta = clockwise ? 4 : 0;

    // 每走一步都会把一个 cell 标成走过，所以一定会结束
    while (true)
    {
        neural_mat.at<float>(cur_point.row, cur_point.col) = OUT_SCORE;
        // 从当前方向的正后方开始，依次看八个方向，这样总是贴着外圈走
        const int size = static_cast<int>(directs.size());
        const auto it = std::find_if(directs.begin(), directs.end(),
                                     [&](const dir_t& a) { return current_theta == std::get<0>(a); });
        const int rotate_dist = (static_cast<int>(std::distance(directs.begin(), it)) - size / 2 + size) % size;
        std::rotate(directs.begin(), directs.begin() + rotate_dist, directs.end());

        bool find_near = false;
        for (const auto& [index, dr, dc] : directs)
        {
            const int r = cur_point.row + dr;
            const int c = cur_point.col + dc;
            if (r >= 0 && r < neural_mat.rows && c >= 0 && c < neural_mat.cols && neural_mat.at<float>(r, c) > 0)
            {
                find_near = true;
                cur_point.row = r;
                cur_point.col = c;
                cur_point.theta = index * 45;
                current_theta = index;
                break;
            }
        }
        if (!find_near)
        {
            const auto nearest = get_nearest_cell(cur_point);
            if (!nearest)
            {
                RCLCPP_INFO(logger(), "The program has gone through %zu steps.", indexed_path.size());
                return indexed_path;
            }
            cur_point = nearest.value();
            current_theta = clockwise ? 4 : 0;
        }
        indexed_path.push_back(cur_point);
    }
}

nav_msgs::msg::Path CoveragePathPlanner::get_bezier_optimized_path(const nav_msgs::msg::Path& path) const
{
    return BezierTrajectoryGeneratorWaypoint(PATH_STEP).calculate_optimized_path(path);
}

// 边界是一圈闭合路径，把起点换到离覆盖路径起点最近的地方，走完边界正好接着走里面
void CoveragePathPlanner::adjust_border(const nav_msgs::msg::Path& cover, nav_msgs::msg::Path& border) const
{
    if (cover.poses.empty() || border.poses.empty())
    {
        return;
    }
    auto nearest =
        std::min_element(border.poses.begin(), border.poses.end(),
                         [&](const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b)
                         { return dist2(a, cover.poses.front()) < dist2(b, cover.poses.front()); });
    std::rotate(border.poses.begin(), nearest, border.poses.end());
}

// 生成沿边界走一圈的路径，边界上有障碍物时返回 false
bool CoveragePathPlanner::save_border(nav_msgs::msg::Path& border) const
{
    const auto& corners = border_polygon.poses;
    for (size_t i = 0; i < corners.size(); ++i)
    {
        nav_msgs::msg::Path edge;
        edge.poses.push_back(corners[i]);
        edge.poses.push_back(corners[(i + 1) % corners.size()]);
        auto smooth = get_bezier_optimized_path(edge);
        smooth.poses.pop_back();
        border.poses.insert(border.poses.end(), smooth.poses.begin(), smooth.poses.end());
    }
    // 顶点多说明是开着车录下来的，一定能走
    if (corners.size() > 4)
    {
        return true;
    }

    int non_free = 0;
    for (const auto& pose : border.poses)
    {
        unsigned int mx, my;
        const bool in_map = origin_costmap->worldToMap(pose.pose.position.x, pose.pose.position.y, mx, my);
        if ((!in_map || origin_costmap->getCost(mx, my) >= INSCRIBED_INFLATED_OBSTACLE) && ++non_free > 3)
        {
            return false;
        }
    }
    return true;
}

// 离区域第一个顶点最近的可走 cell
std::optional<CoveragePathPlanner::StartPoint> CoveragePathPlanner::get_start_point() const
{
    double x = planning_polygon.poses.front().pose.position.x;
    double y = planning_polygon.poses.front().pose.position.y;
    unsigned int mx, my;
    if (!rotated_costmap->worldToMap(x, y, mx, my))
    {
        return std::nullopt;
    }
    // cell 从图像左上角开始数，地图从左下角开始数
    const int size_y = static_cast<int>(rotated_costmap->getSizeInCellsY());
    const int r0 = (size_y - static_cast<int>(my) - 1) / param.size_of_cell;
    const int c0 = static_cast<int>(mx) / param.size_of_cell;
    int min_dist = INT_MAX;
    CellIndex nearest;
    for (const auto& cell : free_cells)
    {
        const int dist = std::abs(cell.row - r0) + std::abs(cell.col - c0);
        if (dist < min_dist)
        {
            min_dist = dist;
            nearest = CellIndex{cell.row, cell.col, 0};
        }
    }
    mx = static_cast<unsigned int>(nearest.col * param.size_of_cell + param.size_of_cell / 2);
    my = static_cast<unsigned int>(std::max(0, size_y - nearest.row * param.size_of_cell - param.size_of_cell / 2 - 1));
    rotated_costmap->mapToWorld(mx, my, x, y);
    RCLCPP_INFO(logger(), "Start point is [%.3f, %.3f].", x, y);
    return StartPoint{x, y, mx, my, nearest};
}

double CoveragePathPlanner::calculate_polygon_inclination(const nav_msgs::msg::Path& polygon) const
{
    std::vector<cv::Point2f> cv_polygon;
    for (const auto& pose : polygon.poses)
    {
        cv_polygon.emplace_back(pose.pose.position.x, pose.pose.position.y);
    }
    const auto rect = cv::minAreaRect(cv_polygon);
    const bool vertical = rect.size.height > rect.size.width;
    const double result = -(vertical ? 90 + rect.angle : rect.angle) / 180.0 * M_PI;
    RCLCPP_INFO(logger(), "Longest edge = %.2f m, angle = %.2f deg.", std::max(rect.size.height, rect.size.width),
                result * 180.0 / M_PI);
    return result;
}

// 录制的区域首尾可能重叠一段，去掉多出来的尾巴
nav_msgs::msg::Path CoveragePathPlanner::polygon_cutter(const nav_msgs::msg::Path& polygon) const
{
    nav_msgs::msg::Path cut_polygon = polygon;
    auto& poses = cut_polygon.poses;
    const double check_dist2 = CHECK_DIST * CHECK_DIST;
    if (static_cast<long>(poses.size()) <= CHECK_MAX || dist2(poses.back(), poses.front()) >= check_dist2)
    {
        return cut_polygon;
    }
    auto nearest =
        std::min_element(poses.end() - CHECK_MAX, poses.end(),
                         [&](const geometry_msgs::msg::PoseStamped& a, const geometry_msgs::msg::PoseStamped& b)
                         { return dist2(a, poses.front()) < dist2(b, poses.front()); });
    poses.erase(nearest, poses.end());
    return cut_polygon;
}

void CoveragePathPlanner::rotate_map_polygon()
{
    resolution = origin_costmap->getResolution();
    if (angle == 0.0)
    {
        rotated_costmap = origin_costmap;
        return;
    }

    const double cos_p = std::cos(angle);
    const double sin_p = std::sin(angle);
    const auto width_cell_old = origin_costmap->getSizeInCellsX();
    const auto height_cell_old = origin_costmap->getSizeInCellsY();
    const auto width_cell =
        static_cast<unsigned int>(std::abs(width_cell_old * cos_p) + std::abs(height_cell_old * sin_p));
    const auto height_cell =
        static_cast<unsigned int>(std::abs(width_cell_old * sin_p) + std::abs(height_cell_old * cos_p));
    center.x = origin_costmap->getOriginX() + width_cell_old * resolution / 2;
    center.y = origin_costmap->getOriginY() + height_cell_old * resolution / 2;
    rotated_costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(width_cell, height_cell, resolution,
                                                                   center.x - width_cell * resolution / 2,
                                                                   center.y - height_cell * resolution / 2);

    // 新地图的每个栅格转回旧地图取值
    for (unsigned int i = 0; i < width_cell; ++i)
    {
        for (unsigned int j = 0; j < height_cell; ++j)
        {
            double wx, wy;
            rotated_costmap->mapToWorld(i, j, wx, wy);
            const double wx_old = center.x + (wx - center.x) * cos_p + (wy - center.y) * sin_p;
            const double wy_old = center.y - (wx - center.x) * sin_p + (wy - center.y) * cos_p;
            unsigned int ii, jj;
            const bool in_map = origin_costmap->worldToMap(wx_old, wy_old, ii, jj);
            rotated_costmap->setCost(i, j, in_map ? origin_costmap->getCost(ii, jj) : NO_INFORMATION);
        }
    }
    for (auto& pose : planning_polygon.poses)
    {
        const double dx = pose.pose.position.x - center.x;
        const double dy = pose.pose.position.y - center.y;
        pose.pose.position.x = center.x + dx * cos_p - dy * sin_p;
        pose.pose.position.y = center.y + dx * sin_p + dy * cos_p;
    }
    RCLCPP_INFO(logger(), "Rotated map is [%u, %u], resolution %.2f.", width_cell, height_cell, resolution);
}

std::shared_ptr<nav2_costmap_2d::Costmap2D> CoveragePathPlanner::grid2costmap(
    const nav_msgs::msg::OccupancyGrid& grid) const
{
    auto costmap = std::make_shared<nav2_costmap_2d::Costmap2D>(grid.info.width, grid.info.height, grid.info.resolution,
                                                                grid.info.origin.position.x,
                                                                grid.info.origin.position.y, NO_INFORMATION);
    for (unsigned int y = 0; y < grid.info.height; ++y)
    {
        for (unsigned int x = 0; x < grid.info.width; ++x)
        {
            costmap->setCost(x, y, to_cost(grid.data[y * grid.info.width + x]));
        }
    }
    return costmap;
}

// 地图原点在左下角，图像原点在左上角
cv::Mat CoveragePathPlanner::costmap2cv_mat(const nav2_costmap_2d::Costmap2D& costmap) const
{
    const int width = static_cast<int>(costmap.getSizeInCellsX());
    const int height = static_cast<int>(costmap.getSizeInCellsY());
    cv::Mat mat(height, width, CV_8U);
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            mat.at<uchar>(r, c) = costmap.getCost(c, height - r - 1);
        }
    }
    return mat;
}

void CoveragePathPlanner::change_weight_tiny(uint32_t first_y)
{
    double y = 0.0;
    for (const auto& pose : planning_polygon.poses)
    {
        y += pose.pose.position.y / static_cast<double>(planning_polygon.poses.size());
    }
    int mx, my;
    rotated_costmap->worldToMapEnforceBounds(planning_polygon.poses.front().pose.position.x, y, mx, my);
    weight_tiny = my > static_cast<int>(first_y) ? WEIGHT_TINY : -WEIGHT_TINY;
}

bool CoveragePathPlanner::is_clockwise(const nav_msgs::msg::Path& path) const
{
    const size_t n = path.poses.size();
    int count = 0;
    for (size_t i = 0; i < n; ++i)
    {
        const auto& a = path.poses[i].pose.position;
        const auto& b = path.poses[(i + 1) % n].pose.position;
        const auto& c = path.poses[(i + 2) % n].pose.position;
        const double z = (b.x - a.x) * (c.y - b.y) - (b.y - a.y) * (c.x - b.x);
        count += z > 0 ? 1 : (z < 0 ? -1 : 0);
    }
    RCLCPP_INFO(logger(), "Zone is %s.", count < 0 ? "clockwise" : "anticlockwise");
    return count < 0;
}

void CoveragePathPlanner::save_debug(const std::string& name, const std::vector<nav_msgs::msg::Path>& paths) const
{
    if (param.debug_path.empty())
    {
        return;
    }
    std::ofstream file(param.debug_path + name, std::ios::trunc | std::ios::out);
    for (const auto& path : paths)
    {
        for (const auto& pose : path.poses)
        {
            file << pose.pose.position.x << "," << pose.pose.position.y << "," << pose.pose.orientation.z << std::endl;
        }
    }
}
} // namespace coverage_path_planner
