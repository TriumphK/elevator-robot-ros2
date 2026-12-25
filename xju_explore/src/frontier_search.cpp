#include "xju_explore/frontier_search.hpp"

#include <algorithm>
#include <cmath>

#include "opencv2/imgproc.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace xju_explore
{
namespace
{
const int OBS = 100;
const int FREE = 0;
const int UNKNOWN = -1;

const double MIN_GAP = 0.3;      // 间隔比它小的两段边界连成一段
const double INFLATION = 0.2;    // 障碍物膨胀，墙边零碎的边界不要
const double SEARCH_RANGE = 0.3; // 边界点附近的检查范围
} // namespace

int FrontierSearch::to_cells(double length) const
{
    return std::max(1, static_cast<int>(std::lround(length / map.info.resolution)));
}

int FrontierSearch::cell(int i, int j) const
{
    if (i < 0 || j < 0 || i >= static_cast<int>(map.info.width) || j >= static_cast<int>(map.info.height))
    {
        return -2;
    }
    return map.data[static_cast<size_t>(j) * map.info.width + i];
}

void FrontierSearch::set_map(const nav_msgs::msg::OccupancyGrid& msg)
{
    map = msg;
    for (auto& value : map.data)
    {
        value = value > 50 ? OBS : (value < 0 ? UNKNOWN : FREE);
    }
}

std::optional<Frontier> FrontierSearch::get_frontier_point(const std::optional<geometry_msgs::msg::Pose>& pose)
{
    current_pose = pose;
    check_current_frontier();
    find_frontier_point();
    if (open_list.empty())
    {
        return std::nullopt;
    }
    auto next = std::min_element(open_list.begin(), open_list.end(), [&](const Frontier& a, const Frontier& b)
                                 { return param.nearest_first ? a.cost < b.cost : a.cost > b.cost; });
    const Frontier frontier = *next;
    open_list.erase(next);
    close_list.push_back(frontier);
    return frontier;
}

// 上次没去的点，现在可能已经不在边界上了
void FrontierSearch::check_current_frontier()
{
    open_list.erase(std::remove_if(open_list.begin(), open_list.end(),
                                   [&](const Frontier& point) { return !frontier_valid(point); }),
                    open_list.end());
    for (auto& point : open_list)
    {
        point.cost = frontier_cost(point);
    }
}

void FrontierSearch::find_frontier_point()
{
    if (map.data.empty())
    {
        return;
    }
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(frontier_img(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);

    // 首尾离得近的轮廓连起来
    const double min_gap = to_cells(MIN_GAP);
    for (size_t i = 0; i + 1 < contours.size();)
    {
        if (cv::norm(contours[i + 1].front() - contours[i].back()) < min_gap)
        {
            contours[i].insert(contours[i].end(), contours[i + 1].begin(), contours[i + 1].end());
            contours.erase(contours.begin() + i + 1);
        }
        else
        {
            ++i;
        }
    }

    for (const auto& contour : contours)
    {
        const auto rect = cv::minAreaRect(contour);
        if (std::max(rect.size.width, rect.size.height) <= to_cells(param.min_length))
        {
            continue;
        }
        // 取边界上离重心最近的点。边界是弯的时候，外接矩形的中点可能离边界很远
        cv::Point2d sum(0, 0);
        for (const auto& pixel : contour)
        {
            sum += cv::Point2d(pixel);
        }
        const cv::Point2d center = sum / static_cast<double>(contour.size());
        add_frontier_point(
            *std::min_element(contour.begin(), contour.end(), [&](const cv::Point& p1, const cv::Point& p2)
                              { return cv::norm(cv::Point2d(p1) - center) < cv::norm(cv::Point2d(p2) - center); }));
    }
}

void FrontierSearch::add_frontier_point(const cv::Point& pixel)
{
    Frontier point;
    point.x = map.info.origin.position.x + (pixel.x + 0.5) * map.info.resolution;
    point.y = map.info.origin.position.y + (map.info.height - pixel.y - 0.5) * map.info.resolution;
    point.yaw = 0.0;
    if (!frontier_optimize(point))
    {
        return;
    }
    point.cost = frontier_cost(point);
    auto near = [&](const Frontier& p)
    { return std::abs(p.x - point.x) < param.frontier_reso && std::abs(p.y - point.y) < param.frontier_reso; };
    if (std::any_of(open_list.begin(), open_list.end(), near) ||
        std::any_of(close_list.begin(), close_list.end(), near))
    {
        return;
    }
    open_list.push_back(point);
}

// 紧挨着未知区域的空地是 255，其他是 0
cv::Mat FrontierSearch::frontier_img() const
{
    const int width = static_cast<int>(map.info.width);
    const int height = static_cast<int>(map.info.height);
    cv::Mat img = cv::Mat::zeros(height, width, CV_8U);
    cv::Mat obstacle = cv::Mat::zeros(height, width, CV_8U);
    for (int r = 0; r < height; ++r)
    {
        for (int c = 0; c < width; ++c)
        {
            const int j = height - r - 1; // 图像第 0 行是地图最上面一行
            const int value = cell(c, j);
            if (value == OBS)
            {
                obstacle.at<uchar>(r, c) = 255;
            }
            else if (value == FREE && (cell(c - 1, j) == UNKNOWN || cell(c + 1, j) == UNKNOWN ||
                                       cell(c, j - 1) == UNKNOWN || cell(c, j + 1) == UNKNOWN))
            {
                img.at<uchar>(r, c) = 255;
            }
        }
    }
    const int size = 2 * to_cells(INFLATION) + 1;
    cv::dilate(obstacle, obstacle, cv::getStructuringElement(cv::MORPH_RECT, cv::Size(size, size)));
    img.setTo(0, obstacle);
    return img;
}

bool FrontierSearch::frontier_valid(const Frontier& point) const
{
    const int x = static_cast<int>(std::floor((point.x - map.info.origin.position.x) / map.info.resolution));
    const int y = static_cast<int>(std::floor((point.y - map.info.origin.position.y) / map.info.resolution));
    if (cell(x, y) != FREE)
    {
        return false;
    }
    const int range = to_cells(SEARCH_RANGE);
    int unknown = 0;
    for (int i = -range; i <= range; ++i)
    {
        for (int j = -range; j <= range; ++j)
        {
            const int value = cell(x + i, y + j);
            if (value == OBS)
            {
                return false;
            }
            unknown += value == UNKNOWN;
        }
    }
    return unknown > range;
}

bool FrontierSearch::frontier_optimize(Frontier& point) const
{
    const int x = static_cast<int>(std::floor((point.x - map.info.origin.position.x) / map.info.resolution));
    const int y = static_cast<int>(std::floor((point.y - map.info.origin.position.y) / map.info.resolution));
    const int range = to_cells(SEARCH_RANGE);
    int max = -1;
    const double old_x = point.x;
    const double old_y = point.y;
    for (int i = -range; i <= range; ++i)
    {
        for (int j = -range; j <= range; ++j)
        {
            const int distance = std::abs(i) + std::abs(j);
            if (distance == 0 || distance < max || cell(x + i, y + j) != FREE)
            {
                continue;
            }
            max = distance;
            point.x = map.info.origin.position.x + (x + i + 0.5) * map.info.resolution;
            point.y = map.info.origin.position.y + (y + j + 0.5) * map.info.resolution;
            point.yaw = std::atan2(old_y - point.y, old_x - point.x);
        }
    }
    return max > 0 || cell(x, y) == FREE;
}

double FrontierSearch::frontier_cost(const Frontier& point) const
{
    if (!current_pose)
    {
        // 离地图中心越远代价越小
        const double center_x = map.info.origin.position.x + map.info.width * map.info.resolution / 2;
        const double center_y = map.info.origin.position.y + map.info.height * map.info.resolution / 2;
        return -(std::abs(center_x - point.x) + std::abs(center_y - point.y));
    }
    // 距离加上要转的角度
    const double dx = point.x - current_pose->position.x;
    const double dy = point.y - current_pose->position.y;
    const double turn = std::remainder(std::atan2(dy, dx) - tf2::getYaw(current_pose->orientation), 2.0 * M_PI);
    return std::hypot(dx, dy) + std::abs(turn);
}
} // namespace xju_explore
