#include <gtest/gtest.h>

#include <random>

#include "nav2_map_server/map_io.hpp"
#include "xju_elevator/floor_estimator.hpp"
#include "xju_elevator/scan_matcher.hpp"

using namespace xju_elevator;

namespace
{
const std::vector<double> HEIGHTS{0.0, 4.5, 8.1};

// 电梯在各层地图里的位姿，和 config/elevator.yaml 一致
const Pose2D ELEVATORS[] = {{8.0, 0.0, 3.1416}, {-1.0, -6.0, 1.5708}, {9.294, 1.902, -2.6180}};

nav_msgs::msg::OccupancyGrid load_map(int floor)
{
    nav_msgs::msg::OccupancyGrid map;
    nav2_map_server::loadMapFromYaml(std::string(MAP_DIR) + "/elevator_f" + std::to_string(floor + 1) + ".yaml", map);
    return map;
}

// 在地图里投射激光，返回机器人坐标系里的点。激光装在车头，前后各看 111 度
std::vector<Point2D> cast_rays(const nav_msgs::msg::OccupancyGrid& map, const Pose2D& robot, std::mt19937& random)
{
    std::normal_distribution<double> noise(0.0, 0.01);
    const Pose2D laser = compose(robot, {0.29, 0.0, 0.0});
    std::vector<Point2D> points;
    for (double angle = -1.93; angle <= 1.93; angle += 0.02)
    {
        for (double range = 0.1; range < 20.0; range += 0.02)
        {
            const int x = static_cast<int>(std::floor(
                (laser.x + range * std::cos(laser.yaw + angle) - map.info.origin.position.x) / map.info.resolution));
            const int y = static_cast<int>(std::floor(
                (laser.y + range * std::sin(laser.yaw + angle) - map.info.origin.position.y) / map.info.resolution));
            if (x < 0 || y < 0 || x >= static_cast<int>(map.info.width) || y >= static_cast<int>(map.info.height))
            {
                break;
            }
            if (map.data[y * map.info.width + x] >= 65)
            {
                const double r = range + noise(random);
                points.push_back({0.29 + r * std::cos(angle), r * std::sin(angle)});
                break;
            }
        }
    }
    return points;
}
} // namespace

TEST(FloorEstimator, Height)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({8.0}, 0.2);
    EXPECT_EQ(estimator.get_best(), 2);
    EXPECT_GT(estimator.get_probability(2), 0.95);
    EXPECT_EQ(estimator.get_source(), "height");
    estimator.move({-3.7}, 0.2);
    EXPECT_EQ(estimator.get_best(), 1);
    EXPECT_GT(estimator.get_probability(1), 0.95);
}

// 楼层多的时候，光凭高度也要能定下来
TEST(FloorEstimator, TallBuilding)
{
    for (const int count : {2, 5, 12, 40})
    {
        std::vector<double> heights;
        for (int i = 0; i < count; ++i)
        {
            heights.push_back(3.0 * i);
        }
        FloorEstimator estimator(heights, FloorEstimator::Params());
        estimator.set_floor(0, 0.999, "start");
        estimator.move({heights.back() + 0.1}, 0.3);
        EXPECT_EQ(estimator.get_best(), count - 1);
        EXPECT_GT(estimator.get_probability(count - 1), 0.95) << count;
    }
}

// 高度在两层中间，或者标准差太大，不能下结论
TEST(FloorEstimator, NotSure)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({6.3}, 0.3);
    EXPECT_LT(estimator.get_probability(estimator.get_best()), 0.95);
    estimator.set_floor(0, 0.999, "start");
    estimator.move({4.5}, 3.0);
    EXPECT_LT(estimator.get_probability(estimator.get_best()), 0.95);
}

// 高度算错了，标签看到三次就能纠正
TEST(FloorEstimator, TagCorrectsHeight)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({4.5}, 0.2);
    estimator.add_tag(2);
    estimator.add_tag(2);
    estimator.add_tag(2);
    EXPECT_EQ(estimator.get_best(), 2);
    EXPECT_GT(estimator.get_probability(2), 0.95);
    EXPECT_EQ(estimator.get_source(), "tag");
}

// IMU 和气压计对不上：两个楼层都有可能，标签或激光来定
TEST(FloorEstimator, TwoHeights)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({8.1, 4.4}, 0.6);
    EXPECT_LT(estimator.get_probability(estimator.get_best()), 0.8);
    EXPECT_LT(estimator.get_probability(0), 0.05);
    for (int i = 0; i < 3; ++i)
    {
        estimator.add_match({0.2, 0.3, 0.8});
    }
    EXPECT_EQ(estimator.get_best(), 2);
    EXPECT_GT(estimator.get_probability(2), 0.95);
}

// IMU 和气压计都没有：三层一样可能，看到标签就知道
TEST(FloorEstimator, Unknown)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({}, 1.0);
    EXPECT_NEAR(estimator.get_probability(1), 1.0 / 3.0, 1e-6);
    estimator.add_tag(1);
    estimator.add_tag(1);
    EXPECT_GT(estimator.get_probability(1), 0.95);
}

// 电梯报告了楼层，IMU 和气压计都坏了也知道是几楼
TEST(FloorEstimator, ElevatorTellsFloor)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({}, 1.0);
    estimator.add_elevator(2);
    EXPECT_EQ(estimator.get_best(), 2);
    EXPECT_GT(estimator.get_probability(2), 0.95);
    EXPECT_EQ(estimator.get_source(), "elevator");
    // 同一次停靠只算一次，反复报告不会越来越确定
    const double before = estimator.get_probability(2);
    estimator.add_elevator(2);
    EXPECT_DOUBLE_EQ(estimator.get_probability(2), before);
}

// 电梯报告的楼层和自己测的高度对不上：谁也不信，看标签
TEST(FloorEstimator, ElevatorDisagrees)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.move({4.5}, 0.3);
    estimator.add_elevator(2);
    EXPECT_LT(estimator.get_probability(estimator.get_best()), 0.95);
    estimator.add_tag(1);
    estimator.add_tag(1);
    EXPECT_EQ(estimator.get_best(), 1);
    EXPECT_GT(estimator.get_probability(1), 0.95);
}

// 门关了又开，没有测到升降：还是原来那层，但是标签可以推翻它
TEST(FloorEstimator, Doubt)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.set_floor(0, 0.999, "start");
    estimator.doubt(0.1);
    EXPECT_GT(estimator.get_probability(0), 0.9);
    estimator.add_tag(1);
    estimator.add_tag(1);
    estimator.add_tag(1);
    EXPECT_GT(estimator.get_probability(1), 0.95);
}

// 同一次停靠，标签反复看到只算几次
TEST(FloorEstimator, RepeatedTag)
{
    FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
    estimator.reset();
    for (int i = 0; i < 100; ++i)
    {
        estimator.add_tag(1);
    }
    EXPECT_GT(estimator.get_probability(0), 1e-9);
}

// 距离场和暴力计算的结果一样
TEST(ScanMatcher, DistanceField)
{
    nav_msgs::msg::OccupancyGrid map;
    map.info.width = 40;
    map.info.height = 30;
    map.info.resolution = 0.05;
    map.data.assign(40 * 30, 0);
    std::mt19937 random(3);
    std::vector<std::pair<int, int>> walls;
    for (int i = 0; i < 12; ++i)
    {
        walls.emplace_back(random() % 40, random() % 30);
        map.data[walls.back().second * 40 + walls.back().first] = 100;
    }
    const ScanMatcher matcher(map, {}, 0.1);
    for (int y = 0; y < 30; ++y)
    {
        for (int x = 0; x < 40; ++x)
        {
            double best = 1e9;
            for (const auto& [wx, wy] : walls)
            {
                best = std::min(best, std::hypot(wx - x, wy - y) * 0.05);
            }
            const Point2D point{(x + 0.5) * 0.05, (y + 0.5) * 0.05};
            EXPECT_NEAR(matcher.get_score({point}, Pose2D()), std::exp(-0.5 * best * best / 0.01), 1e-5);
        }
    }
}

// 在轿厢里停偏了也能对准，误差不超过 4 cm、1.5 度
TEST(ScanMatcher, LocateInCabin)
{
    std::mt19937 random(5);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    for (int floor = 0; floor < 3; ++floor)
    {
        const auto map = load_map(floor);
        const ScanMatcher matcher(map);
        for (int i = 0; i < 10; ++i)
        {
            const Pose2D rel{-0.15 + 0.15 * uniform(random), 0.15 * uniform(random), 0.2 * uniform(random)};
            const Pose2D truth = compose(ELEVATORS[floor], rel);
            const auto points = cast_rays(map, truth, random);
            const Pose2D guess{truth.x + 0.2 * uniform(random), truth.y + 0.2 * uniform(random),
                               truth.yaw + 0.25 * uniform(random)};
            const auto match = matcher.search(points, guess, 0.3, 0.35);
            EXPECT_GT(match.score, 0.7);
            EXPECT_LT(std::hypot(match.pose.x - truth.x, match.pose.y - truth.y), 0.04);
            EXPECT_LT(std::fabs(normalize_angle(match.pose.yaw - truth.yaw)), 0.026);
        }
    }
}

// 有人站在车前面，挡住了三成多的激光，也不能对歪
TEST(ScanMatcher, PersonInView)
{
    std::mt19937 random(7);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    for (int i = 0; i < 30; ++i)
    {
        const int floor = i % 3;
        const auto map = load_map(floor);
        const ScanMatcher matcher(map);
        const Pose2D truth = compose(ELEVATORS[floor], {-0.15, 0.05 * uniform(random), 0.05 * uniform(random)});
        const Point2D person{0.75 + 0.15 * uniform(random), 0.35 * uniform(random)};
        std::vector<Point2D> points;
        int hits = 0;
        for (const auto& point : cast_rays(map, truth, random))
        {
            // 光线先碰到人的，点落在人身上
            const double range = std::hypot(point.x, point.y);
            const double along = (point.x * person.x + point.y * person.y) / range;
            const double side2 = person.x * person.x + person.y * person.y - along * along;
            const bool hit = along > 0.0 && side2 < 0.2 * 0.2 && along - std::sqrt(0.04 - side2) < range;
            const double scale = hit ? (along - std::sqrt(0.04 - side2)) / range : 1.0;
            hits += hit;
            // 人这一面的点多算一份，相当于视野窄的深度相机
            points.push_back({point.x * scale, point.y * scale});
            if (hit)
            {
                points.push_back(points.back());
            }
        }
        const Pose2D guess{truth.x + 0.05 * uniform(random), truth.y + 0.05 * uniform(random),
                           truth.yaw + 0.03 * uniform(random)};
        const auto match = matcher.search(points, guess, 0.1, 0.1);
        EXPECT_LT(std::hypot(match.pose.x - truth.x, match.pose.y - truth.y), 0.06) << i << " " << hits;
        EXPECT_LT(std::fabs(normalize_angle(match.pose.yaw - truth.yaw)), 0.05) << i;
    }
}

// 从门口看出去，和哪一层的地图最像
TEST(ScanMatcher, TellFloor)
{
    std::mt19937 random(6);
    std::uniform_real_distribution<double> uniform(-1.0, 1.0);
    std::vector<nav_msgs::msg::OccupancyGrid> maps;
    std::vector<ScanMatcher> matchers;
    for (int floor = 0; floor < 3; ++floor)
    {
        maps.push_back(load_map(floor));
        matchers.emplace_back(maps.back());
    }
    for (int i = 0; i < 30; ++i)
    {
        const int floor = i % 3;
        const Pose2D rel{-0.15 + 0.1 * uniform(random), 0.1 * uniform(random), 0.1 * uniform(random)};
        std::vector<Point2D> outside;
        for (const auto& point : cast_rays(maps[floor], compose(ELEVATORS[floor], rel), random))
        {
            if (transform(rel, point).x > 1.25)
            {
                outside.push_back(point);
            }
        }
        ASSERT_GT(outside.size(), 15U);
        FloorEstimator estimator(HEIGHTS, FloorEstimator::Params());
        std::vector<double> scores;
        for (int k = 0; k < 3; ++k)
        {
            const Pose2D guess{rel.x + 0.03 * uniform(random), rel.y + 0.03 * uniform(random),
                               rel.yaw + 0.02 * uniform(random)};
            scores.push_back(matchers[k].search(outside, compose(ELEVATORS[k], guess), 0.1, 0.06).score);
        }
        for (int k = 0; k < 3; ++k)
        {
            estimator.add_match(scores);
        }
        EXPECT_EQ(estimator.get_best(), floor);
        EXPECT_GT(estimator.get_probability(floor), 0.95) << scores[0] << " " << scores[1] << " " << scores[2];
    }
}
