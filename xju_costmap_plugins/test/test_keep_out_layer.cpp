#include <gtest/gtest.h>

#include <queue>

#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"

#include "xju_costmap_plugins/keep_out_layer.hpp"

using KeepOutZone = xju_interfaces::srv::KeepOutZone;
using xju_costmap_plugins::Point2D;

namespace
{
const double kRes = 0.05;
const double kInscribed = 0.2;
const double kInflation = 0.36;

std::vector<geometry_msgs::msg::PointStamped> make_points(const std::vector<Point2D>& points,
                                                          const std::string& frame = "map")
{
    std::vector<geometry_msgs::msg::PointStamped> result;
    for (const auto& point : points)
    {
        geometry_msgs::msg::PointStamped p;
        p.header.frame_id = frame;
        p.point.x = point.x;
        p.point.y = point.y;
        result.push_back(p);
    }
    return result;
}
} // namespace

class KeepOutLayerTest: public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }
    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }

    // 10 m x 10 m 的代价地图，机器人是 0.4 m 见方
    void create(const std::string& frame, bool rolling, bool track_unknown = false, bool fill_zones = true)
    {
        rclcpp::NodeOptions options;
        options.parameter_overrides({{"keep_out_layer.inflation_radius", kInflation},
                                     {"keep_out_layer.cost_scaling_factor", 2.61},
                                     {"keep_out_layer.fill_zones", fill_zones}});
        node = std::make_shared<nav2_util::LifecycleNode>("test_costmap", "", options);
        buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
        buffer->setUsingDedicatedThread(true);
        costmap = std::make_unique<nav2_costmap_2d::LayeredCostmap>(frame, rolling, track_unknown);
        costmap->resizeMap(200, 200, kRes, -5.0, -5.0);
        layer = std::make_shared<xju_costmap_plugins::KeepOutLayer>();
        layer->initialize(costmap.get(), "keep_out_layer", buffer.get(), node, nullptr);
        costmap->addPlugin(layer);
        std::vector<geometry_msgs::msg::Point> footprint(4);
        footprint[0].x = footprint[3].x = kInscribed;
        footprint[1].x = footprint[2].x = -kInscribed;
        footprint[0].y = footprint[1].y = kInscribed;
        footprint[2].y = footprint[3].y = -kInscribed;
        costmap->setFootprint(footprint);
    }

    KeepOutZone::Response call(uint8_t command, const std::vector<geometry_msgs::msg::PointStamped>& points = {},
                               uint8_t option = 0, uint8_t cost = 0, uint32_t id = 0)
    {
        auto request = std::make_shared<KeepOutZone::Request>();
        auto response = std::make_shared<KeepOutZone::Response>();
        request->command = command;
        request->zone = points;
        request->option = option;
        request->cost = cost;
        request->id = id;
        layer->handle_zone(request, response);
        return *response;
    }

    int cost_at(double x, double y)
    {
        unsigned int i, j;
        EXPECT_TRUE(costmap->getCostmap()->worldToMap(x, y, i, j));
        return costmap->getCostmap()->getCost(i, j);
    }

    int count(int low)
    {
        int number = 0;
        for (unsigned int j = 0; j < 200; ++j)
        {
            for (unsigned int i = 0; i < 200; ++i)
            {
                number += costmap->getCostmap()->getCost(i, j) >= low;
            }
        }
        return number;
    }

    // 从 (x0, y0) 出发，走 8 邻域、不碰禁行格子，能不能到 (x1, y1)
    bool reachable(double x0, double y0, double x1, double y1)
    {
        unsigned int si, sj, gi, gj;
        costmap->getCostmap()->worldToMap(x0, y0, si, sj);
        costmap->getCostmap()->worldToMap(x1, y1, gi, gj);
        std::vector<bool> visited(200 * 200, false);
        std::queue<std::pair<int, int>> queue;
        queue.emplace(si, sj);
        visited[sj * 200 + si] = true;
        while (!queue.empty())
        {
            const auto [i, j] = queue.front();
            queue.pop();
            if (i == static_cast<int>(gi) && j == static_cast<int>(gj))
            {
                return true;
            }
            for (int k = 0; k < 9; ++k)
            {
                const int a = i + k % 3 - 1;
                const int b = j + k / 3 - 1;
                if (a < 0 || b < 0 || a >= 200 || b >= 200 || visited[b * 200 + a] ||
                    costmap->getCostmap()->getCost(a, b) >= 254)
                {
                    continue;
                }
                visited[b * 200 + a] = true;
                queue.emplace(a, b);
            }
        }
        return false;
    }

    nav2_util::LifecycleNode::SharedPtr node;
    std::shared_ptr<tf2_ros::Buffer> buffer;
    std::unique_ptr<nav2_costmap_2d::LayeredCostmap> costmap;
    std::shared_ptr<xju_costmap_plugins::KeepOutLayer> layer;
};

TEST(ZoneShape, distance)
{
    using namespace xju_costmap_plugins;
    const std::vector<Point2D> square = {{0, 0}, {2, 0}, {2, 2}, {0, 2}};
    EXPECT_DOUBLE_EQ(distance_to_zone({1, 1}, square, true), 0.0);
    EXPECT_DOUBLE_EQ(distance_to_zone({1, 1}, square, false), 1.0);
    EXPECT_DOUBLE_EQ(distance_to_zone({3, 1}, square, true), 1.0);
    EXPECT_NEAR(distance_to_zone({3, 3}, square, true), std::sqrt(2.0), 1e-9);
    // 凹多边形的缺口在外面
    const std::vector<Point2D> concave = {{0, 0}, {4, 0}, {4, 4}, {2, 1}, {0, 4}};
    EXPECT_FALSE(point_in_polygon({2, 3}, concave));
    EXPECT_TRUE(point_in_polygon({0.5, 2}, concave));
    // 虚拟墙只有两个点
    EXPECT_DOUBLE_EQ(distance_to_zone({1, 1}, {{0, 0}, {2, 0}}, true), 1.0);
}

TEST_F(KeepOutLayerTest, add_and_remove)
{
    create("map", false);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(count(1), 0);

    const auto first = call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 1}, {2, 2}, {1, 2}}));
    ASSERT_TRUE(first.success);
    EXPECT_EQ(first.id, 0u);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.5, 1.5), 254);
    EXPECT_EQ(cost_at(0.85, 1.5), 253);  // 离边 0.15 m，在内切半径里
    const int near = cost_at(0.74, 1.5); // 离边约 0.27 m，按距离衰减
    EXPECT_GT(near, 100);
    EXPECT_LT(near, 253);
    EXPECT_EQ(cost_at(0.5, 1.5), 0); // 超出膨胀半径

    const auto second = call(KeepOutZone::Request::ADD, make_points({{-3, -3}, {-2, -3}, {-2, -2}}));
    EXPECT_EQ(second.id, 1u);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(-2.2, -2.8), 254);

    // 删掉第一个，它的代价要清干净，第二个还在；空出来的 id 会被重新使用
    EXPECT_TRUE(call(KeepOutZone::Request::REMOVE, {}, 0, 0, first.id).success);
    EXPECT_FALSE(call(KeepOutZone::Request::REMOVE, {}, 0, 0, 99).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.5, 1.5), 0);
    EXPECT_EQ(cost_at(0.74, 1.5), 0);
    EXPECT_EQ(cost_at(-2.2, -2.8), 254);
    EXPECT_EQ(call(KeepOutZone::Request::ADD, make_points({{3, 3}, {4, 4}})).id, 0u);

    EXPECT_TRUE(call(KeepOutZone::Request::CLEAR).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(count(1), 0);
}

TEST_F(KeepOutLayerTest, inflation_options)
{
    create("map", false);
    std::vector<int> cells;
    for (uint8_t option : {1, 2, 3, 4})
    {
        call(KeepOutZone::Request::CLEAR);
        ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 1}, {2, 2}, {1, 2}}), option).success);
        costmap->updateMap(0, 0, 0);
        cells.push_back(count(1));
        EXPECT_EQ(cost_at(1.5, 1.5), 254);
    }
    // NONE < LESS < NORM < MORE
    EXPECT_LT(cells[0], cells[1]);
    EXPECT_LT(cells[1], cells[2]);
    EXPECT_LT(cells[2], cells[3]);
    EXPECT_EQ(cost_at(0.72, 1.5), 253); // MORE 向外多扩两格
}

// 任意角度的虚拟墙和只画边线的多边形都不能漏缝
TEST_F(KeepOutLayerTest, no_gap)
{
    create("map", false, false, false);
    for (double angle = 0.0; angle < 1.6; angle += 0.13)
    {
        call(KeepOutZone::Request::CLEAR);
        const double c = std::cos(angle);
        const double s = std::sin(angle);
        ASSERT_TRUE(call(KeepOutZone::Request::ADD,
                         make_points({{c - s, s + c}, {-c - s, -s + c}, {-c + s, -s - c}, {c + s, s - c}}), 1)
                        .success);
        costmap->updateMap(0, 0, 0);
        EXPECT_EQ(cost_at(0, 0), 0); // fill_zones 为 false，里面不填
        EXPECT_FALSE(reachable(0, 0, 3, 3)) << "angle " << angle;
    }
    call(KeepOutZone::Request::CLEAR);
    ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{-4.99, -2.3}, {4.99, 1.7}}), 1).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_FALSE(reachable(0, 3, 0, -3));
}

TEST_F(KeepOutLayerTest, soft_zone)
{
    create("map", false);
    ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 1}, {2, 2}, {1, 2}}), 0, 100).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.5, 1.5), 100);
    EXPECT_EQ(cost_at(0.85, 1.5), 0);
    // 两个区域重叠时取大的
    ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{1.5, 1}, {3, 1}, {3, 2}, {1.5, 2}}), 1).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.8, 1.5), 254);
    EXPECT_EQ(cost_at(1.2, 1.5), 100);
}

TEST_F(KeepOutLayerTest, unknown_space)
{
    create("map", false, true);
    ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 1}, {2, 2}, {1, 2}})).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.5, 1.5), 254);
    EXPECT_EQ(cost_at(0.85, 1.5), 253);
    EXPECT_EQ(cost_at(0.74, 1.5), 255); // 未知区域不写衰减部分
}

// 局部代价地图在 odom 下滚动，区域在 map 下，位置要跟着 TF 走
TEST_F(KeepOutLayerTest, rolling_window)
{
    create("odom", true);
    ASSERT_TRUE(call(KeepOutZone::Request::ADD, make_points({{3, 0}, {4, 0}, {4, 1}, {3, 1}})).success);
    // 没有 TF 时画不了，图层要报告自己不可用
    costmap->updateMap(0, 0, 0);
    EXPECT_FALSE(layer->isCurrent());

    geometry_msgs::msg::TransformStamped ts;
    ts.header.frame_id = "map";
    ts.child_frame_id = "odom";
    ts.transform.translation.x = 1.0;
    ts.transform.translation.y = 2.0;
    ts.transform.rotation.z = std::sin(M_PI / 4);
    ts.transform.rotation.w = std::cos(M_PI / 4);
    buffer->setTransform(ts, "test", true);
    // map (3.5, 0.5) 在 odom 下是 (-1.5, -2.5)
    costmap->updateMap(0, 0, 0);
    EXPECT_TRUE(layer->isCurrent());
    EXPECT_EQ(cost_at(-1.5, -2.5), 254);
    EXPECT_EQ(cost_at(1.5, 2.5), 0);

    // 窗口滚动之后，世界坐标不变
    costmap->updateMap(-2, -1, 0);
    EXPECT_EQ(cost_at(-1.5, -2.5), 254);
    // 定位修正（TF 变化）之后，旧位置要清掉
    ts.transform.translation.x = 2.0;
    buffer->setTransform(ts, "test", true);
    costmap->updateMap(-2, -1, 0);
    EXPECT_EQ(cost_at(-1.5, -1.5), 254);
    EXPECT_EQ(cost_at(-1.5, -2.9), 0);
}

TEST_F(KeepOutLayerTest, record_zone)
{
    create("map", false);
    auto click = [this](double x, double y)
    {
        auto msg = std::make_shared<geometry_msgs::msg::PointStamped>(make_points({{x, y}}).front());
        layer->point_cb(msg);
    };
    click(0, 0); // 没开始录，忽略
    EXPECT_TRUE(call(KeepOutZone::Request::START_RECORD).success);
    click(1, 1);
    EXPECT_FALSE(call(KeepOutZone::Request::STOP_RECORD).success); // 只有一个点
    EXPECT_TRUE(call(KeepOutZone::Request::START_RECORD).success);
    click(1, 1);
    click(2, 1);
    click(2, 2);
    EXPECT_TRUE(call(KeepOutZone::Request::STOP_RECORD).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(cost_at(1.8, 1.2), 254);
}

TEST_F(KeepOutLayerTest, bad_request)
{
    create("map", false);
    EXPECT_FALSE(call(KeepOutZone::Request::ADD, make_points({{1, 1}})).success);
    EXPECT_FALSE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 2}}), 0, 253).success);
    EXPECT_FALSE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 2}}), 9).success);
    EXPECT_FALSE(call(KeepOutZone::Request::ADD, make_points({{1, 1}, {2, 2}}, "no_such_frame")).success);
    EXPECT_FALSE(call(77).success);
    costmap->updateMap(0, 0, 0);
    EXPECT_EQ(count(1), 0);
}
