#pragma once

#include <algorithm>
#include <cmath>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "xju_elevator/geometry_2d.hpp"

namespace xju_elevator
{
/*
    激光和地图的吻合程度
    ---先算好每个栅格到最近的障碍物表面的距离，激光点落在表面附近得分高，离得远得分低
       只算表面，因为激光打不到墙的里面；墙的内部也算的话，往厚墙里挪几厘米得分不变，位姿就不准
    ---用来判断在哪一层、定位可不可信，以及在轿厢里重新定位
*/
class ScanMatcher
{
public:
    struct Match
    {
        Pose2D pose;
        double score = 0.0;
    };

    ScanMatcher() = default;

    // extra 是地图上没有、另外补上去的障碍物，地图坐标，比如关着的电梯门
    explicit ScanMatcher(const nav_msgs::msg::OccupancyGrid& map, const std::vector<Point2D>& extra = {},
                         double sigma = 0.1):
        sigma(sigma),
        width(map.info.width),
        height(map.info.height),
        resolution(map.info.resolution),
        origin_x(map.info.origin.position.x),
        origin_y(map.info.origin.position.y)
    {
        // 两遍一维的距离变换，得到到最近障碍物的距离的平方（单位是栅格）
        const double infinity = 1e12;
        std::vector<double> square(static_cast<size_t>(width) * height);
        for (int y = 0; y < height; ++y)
        {
            for (int x = 0; x < width; ++x)
            {
                square[static_cast<size_t>(y) * width + x] = is_surface(map, x, y) ? 0.0 : infinity;
            }
        }
        for (const auto& point : extra)
        {
            const int x = static_cast<int>(std::floor((point.x - origin_x) / resolution));
            const int y = static_cast<int>(std::floor((point.y - origin_y) / resolution));
            if (x >= 0 && y >= 0 && x < width && y < height)
            {
                square[static_cast<size_t>(y) * width + x] = 0.0;
            }
        }
        std::vector<double> line;
        for (int y = 0; y < height; ++y)
        {
            line.assign(square.begin() + static_cast<long>(y) * width,
                        square.begin() + static_cast<long>(y + 1) * width);
            transform_line(line);
            std::copy(line.begin(), line.end(), square.begin() + static_cast<long>(y) * width);
        }
        line.resize(height);
        for (int x = 0; x < width; ++x)
        {
            for (int y = 0; y < height; ++y)
            {
                line[y] = square[static_cast<size_t>(y) * width + x];
            }
            transform_line(line);
            for (int y = 0; y < height; ++y)
            {
                square[static_cast<size_t>(y) * width + x] = line[y];
            }
        }
        scores.resize(square.size());
        for (size_t i = 0; i < square.size(); ++i)
        {
            scores[i] = static_cast<float>(std::exp(-0.5 * square[i] * resolution * resolution / (sigma * sigma)));
        }
    }

    bool is_ready() const
    {
        return !scores.empty();
    }

    // points 是机器人坐标系里的激光点，返回平均得分，0 到 1
    double get_score(const std::vector<Point2D>& points, const Pose2D& pose) const
    {
        if (points.empty() || scores.empty())
        {
            return 0.0;
        }
        const double c = std::cos(pose.yaw) / resolution;
        const double s = std::sin(pose.yaw) / resolution;
        const double x0 = (pose.x - origin_x) / resolution;
        const double y0 = (pose.y - origin_y) / resolution;
        double sum = 0.0;
        for (const auto& point : points)
        {
            const int x = static_cast<int>(std::floor(x0 + c * point.x - s * point.y));
            const int y = static_cast<int>(std::floor(y0 + s * point.x + c * point.y));
            if (x >= 0 && y >= 0 && x < width && y < height)
            {
                sum += scores[static_cast<size_t>(y) * width + x];
            }
        }
        return sum / static_cast<double>(points.size());
    }

    /*
        在 center 附近找得分最高的位姿，先粗后细，离 center 不超过 range 和 yaw_range
        ---离 center 越远扣一点分，最多扣 0.03。只看得到一面墙时，沿着墙挪得分都一样，这时候应该留在原地
        ---离墙太远的点多半打在人身上，找的时候不用它们，免得对歪。返回的得分还是按全部的点算
    */
    Match search(const std::vector<Point2D>& points, const Pose2D& center, double range, double yaw_range) const
    {
        const double max_range = range;
        const double max_yaw = yaw_range;
        const std::vector<Point2D> used = get_wall_points(points, center, max_range + 0.15);
        Match best{center, get_score(used, center)};
        double best_value = best.score;
        double step = 0.1;
        double yaw_step = 0.1;
        Pose2D middle = center;
        for (int level = 0; level < 4; ++level)
        {
            const int n = static_cast<int>(std::ceil(range / step));
            const int m = static_cast<int>(std::ceil(yaw_range / yaw_step));
            for (int i = -m; i <= m; ++i)
            {
                for (int j = -n; j <= n; ++j)
                {
                    for (int k = -n; k <= n; ++k)
                    {
                        const Pose2D pose{middle.x + j * step, middle.y + k * step,
                                          normalize_angle(middle.yaw + i * yaw_step)};
                        const double shift = std::hypot(pose.x - center.x, pose.y - center.y) / max_range;
                        const double turn = normalize_angle(pose.yaw - center.yaw) / max_yaw;
                        if (shift > 1.001 || std::fabs(turn) > 1.001)
                        {
                            continue;
                        }
                        const double score = get_score(used, pose);
                        const double value = score - 0.015 * (shift * shift + turn * turn);
                        if (value > best_value)
                        {
                            best = {pose, score};
                            best_value = value;
                        }
                    }
                }
            }
            middle = best.pose;
            range = step;
            yaw_range = yaw_step;
            step /= 3.0;
            yaw_step /= 3.0;
        }
        best.score = get_score(points, best.pose);
        return best;
    }

private:
    // 离障碍物表面不超过 distance 的点。剩下不到一半时，可能是 pose 差得远，就全部都用
    std::vector<Point2D> get_wall_points(const std::vector<Point2D>& points, const Pose2D& pose, double distance) const
    {
        const double limit = std::exp(-0.5 * distance * distance / (sigma * sigma));
        std::vector<Point2D> result;
        for (const auto& point : points)
        {
            if (get_score({point}, pose) > limit)
            {
                result.push_back(point);
            }
        }
        return result.size() * 2 < points.size() ? points : result;
    }

    // 障碍物的表面：自己是障碍物，周围 8 格里有空地
    static bool is_surface(const nav_msgs::msg::OccupancyGrid& map, int x, int y)
    {
        const int width = static_cast<int>(map.info.width);
        const int height = static_cast<int>(map.info.height);
        if (map.data[static_cast<size_t>(y) * width + x] < 65)
        {
            return false;
        }
        for (int j = std::max(0, y - 1); j <= std::min(height - 1, y + 1); ++j)
        {
            for (int i = std::max(0, x - 1); i <= std::min(width - 1, x + 1); ++i)
            {
                const int value = map.data[static_cast<size_t>(j) * width + i];
                if (value >= 0 && value < 25)
                {
                    return true;
                }
            }
        }
        return false;
    }

    // 一维距离变换（Felzenszwalb 和 Huttenlocher 的抛物线下包络）
    static void transform_line(std::vector<double>& line)
    {
        const int n = static_cast<int>(line.size());
        std::vector<int> vertex(n);
        std::vector<double> border(n + 1);
        const std::vector<double> value = line;
        int k = 0;
        vertex[0] = 0;
        border[0] = -1e20;
        border[1] = 1e20;
        for (int q = 1; q < n; ++q)
        {
            double s = cross(value, q, vertex[k]);
            while (s <= border[k])
            {
                --k;
                s = cross(value, q, vertex[k]);
            }
            ++k;
            vertex[k] = q;
            border[k] = s;
            border[k + 1] = 1e20;
        }
        k = 0;
        for (int q = 0; q < n; ++q)
        {
            while (border[k + 1] < q)
            {
                ++k;
            }
            line[q] = static_cast<double>(q - vertex[k]) * (q - vertex[k]) + value[vertex[k]];
        }
    }

    static double cross(const std::vector<double>& value, int q, int v)
    {
        return ((value[q] + static_cast<double>(q) * q) - (value[v] + static_cast<double>(v) * v)) / (2.0 * (q - v));
    }

    double sigma = 0.1; // 离障碍物表面这么远时，得分是 0.6 m
    int width = 0;
    int height = 0;
    double resolution = 0.05;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::vector<float> scores;
};
} // namespace xju_elevator
