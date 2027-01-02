#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"

/*
    config/controllers、config/planners 里的每一种规划器，都真的装上用一次，保证启动时换哪一种都能走
    ---参数文件和启动时一样，叠加在 nav2.yaml 后面
    ---全局规划：隔着一堵墙，墙上有一个 1.2 m 宽的门，要找出一条从门里过去的路
    ---局部规划：照着一条路从门里穿过去，要走到头，不能碰到墙。走三趟：不限速，限到 0.3 m/s，再放开
*/
namespace
{
constexpr double WALL_X = 2.0; // 墙在 x = 2 的地方，门从 y = 1 到 y = 2.2
constexpr double DOOR_MIN = 1.0;
constexpr double DOOR_MAX = 2.2;

bool is_wall(double x, double y)
{
    return std::abs(x - WALL_X) < 0.1 && (y < DOOR_MIN || y > DOOR_MAX);
}

// 目录里有哪些规划器，名字就是文件名
std::vector<std::string> get_names(const std::string& folder)
{
    std::vector<std::string> names;
    for (const auto& entry : std::filesystem::directory_iterator(std::string(CONFIG_DIR) + "/" + folder))
    {
        if (entry.path().extension() == ".yaml")
        {
            names.push_back(entry.path().stem().string());
        }
    }
    std::sort(names.begin(), names.end());
    return names;
}

geometry_msgs::msg::PoseStamped get_pose(double x, double y, double yaw)
{
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = "map";
    pose.pose.position.x = x;
    pose.pose.position.y = y;
    pose.pose.orientation.z = std::sin(yaw / 2);
    pose.pose.orientation.w = std::cos(yaw / 2);
    return pose;
}

// 用 createUnmanagedInstance，动态库以后都不再卸载。不然规划器先卸载了，节点里还记着它的发布者，节点析构时会崩溃；
// 同一个库卸载以后再加载，pluginlib 也会找不到里面的插件
template <typename T>
std::shared_ptr<T> create_plugin(const std::string& base, const std::string& plugin)
{
    static pluginlib::ClassLoader<T> loader("nav2_core", base);
    return std::shared_ptr<T>(loader.createUnmanagedInstance(plugin));
}
} // namespace

// 把墙画进代价地图，代替地图和激光
class WallLayer: public nav2_costmap_2d::Layer
{
public:
    void updateBounds(double, double, double, double* min_x, double* min_y, double* max_x, double* max_y) override
    {
        *min_x = *min_y = -100;
        *max_x = *max_y = 100;
    }

    void updateCosts(nav2_costmap_2d::Costmap2D& costmap, int min_i, int min_j, int max_i, int max_j) override
    {
        for (int j = min_j; j < max_j; j++)
        {
            for (int i = min_i; i < max_i; i++)
            {
                double x, y;
                costmap.mapToWorld(i, j, x, y);
                costmap.setCost(i, j, is_wall(x, y) ? nav2_costmap_2d::LETHAL_OBSTACLE : nav2_costmap_2d::FREE_SPACE);
            }
        }
    }

    void reset() override
    {
    }

    bool isClearable() override
    {
        return false;
    }
};

// 代价地图自己有一个线程。线程还没有转起来就关掉，会一直卡在那里，所以先等它处理过一次定时器
class Costmap: public nav2_costmap_2d::Costmap2DROS
{
public:
    using Costmap2DROS::Costmap2DROS;

    void wait_for_thread()
    {
        std::atomic<bool> is_running{false};
        auto timer = create_wall_timer(std::chrono::milliseconds(1), [&is_running] { is_running = true; }, callback_group_);
        while (!is_running)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        timer->cancel();
    }
};

class PlannerPluginsTest: public testing::TestWithParam<std::string>
{
protected:

    // 每种规划器的参数不一样，所以每次都从头初始化
    void init(const std::string& folder)
    {
        const std::string config_dir = CONFIG_DIR;
        rclcpp::InitOptions options;
        options.auto_initialize_logging(false);
        const std::vector<std::string> args{"test", "--ros-args", "--params-file", config_dir + "/nav2.yaml",
                                            "--params-file", config_dir + "/" + folder + "/" + GetParam() + ".yaml",
                                            "-p", "GridBased.lattice_filepath:=" + config_dir + "/xjureso005.json"};
        std::vector<const char*> argv;
        for (const auto& arg : args)
        {
            argv.push_back(arg.c_str());
        }
        rclcpp::init(static_cast<int>(argv.size()), argv.data(), options);
    }

    void TearDown() override
    {
        rclcpp::shutdown();
    }

    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> make_node(const std::string& name)
    {
        auto node = std::make_shared<rclcpp_lifecycle::LifecycleNode>(name);
        node->configure();
        node->activate();
        return node;
    }

    std::shared_ptr<Costmap> make_costmap(const std::string& name)
    {
        auto costmap = std::make_shared<Costmap>(name, "/", name, false);
        costmap->configure();
        costmap->wait_for_thread();
        auto layer = std::make_shared<WallLayer>();
        auto layered = costmap->getLayeredCostmap();
        layer->initialize(layered, "wall", costmap->getTfBuffer().get(), costmap, nullptr);
        layered->getPlugins()->insert(layered->getPlugins()->begin(), layer); // 排在膨胀层前面
        return costmap;
    }

    // 小车现在在哪里
    void set_robot(Costmap& costmap, double x, double y, double yaw)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = costmap.now();
        transform.header.frame_id = "map";
        transform.child_frame_id = "odom";
        transform.transform.rotation.w = 1;
        costmap.getTfBuffer()->setTransform(transform, "test", true);
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        const auto pose = get_pose(x, y, yaw).pose;
        transform.transform.translation.x = x;
        transform.transform.translation.y = y;
        transform.transform.rotation = pose.orientation;
        costmap.getTfBuffer()->setTransform(transform, "test", true);
        costmap.getLayeredCostmap()->updateMap(x, y, yaw);
    }

    std::string get_plugin(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode>& node, const std::string& name)
    {
        return node->declare_parameter(name + ".plugin", rclcpp::ParameterType::PARAMETER_STRING).get<std::string>();
    }
};

class ControllerTest: public PlannerPluginsTest
{
protected:
    double follow_path(double speed_limit);

    std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
    std::shared_ptr<Costmap> costmap_;
    std::shared_ptr<nav2_core::GoalChecker> goal_checker_;
    std::shared_ptr<nav2_core::Controller> controller_;
};

class PlannerTest: public PlannerPluginsTest
{
};

TEST_P(PlannerTest, FindsTheDoor)
{
    init("planners");
    auto node = make_node("planner_server");
    auto costmap = make_costmap("global_costmap");
    costmap->getLayeredCostmap()->resizeMap(200, 200, 0.05, -4, -4); // 10 m 见方
    set_robot(*costmap, 0, 0, 0);

    auto planner = create_plugin<nav2_core::GlobalPlanner>("nav2_core::GlobalPlanner", get_plugin(node, "GridBased"));
    planner->configure(node, "GridBased", costmap->getTfBuffer(), costmap);
    planner->activate();

    const auto goal = get_pose(4, 0, 0);
    const auto path = planner->createPlan(get_pose(0, 0, 0), goal, [] { return false; });
    ASSERT_GT(path.poses.size(), 10U);
    const auto& start = path.poses.front().pose.position;
    const auto& end = path.poses.back().pose.position;
    EXPECT_LT(std::hypot(start.x, start.y), 0.1);
    EXPECT_LT(std::hypot(end.x - 4, end.y), 0.3);
    for (const auto& pose : path.poses)
    {
        EXPECT_FALSE(is_wall(pose.pose.position.x, pose.pose.position.y));
    }
    planner->deactivate();
    planner->cleanup();
    costmap->cleanup();
}

TEST_P(ControllerTest, FollowsThePath)
{
    init("controllers");
    node_ = make_node("controller_server");
    node_->declare_parameter("controller_frequency", 20.0);
    costmap_ = make_costmap("local_costmap");
    set_robot(*costmap_, 0, 0, 0);
    goal_checker_ = create_plugin<nav2_core::GoalChecker>("nav2_core::GoalChecker", get_plugin(node_, "goal_checker"));
    goal_checker_->initialize(node_, "goal_checker", costmap_);
    controller_ = create_plugin<nav2_core::Controller>("nav2_core::Controller", get_plugin(node_, "FollowPath"));
    controller_->configure(node_, "FollowPath", costmap_->getTfBuffer(), costmap_);
    controller_->activate();

    // 参数里写的最高速度是 1 m/s
    EXPECT_GT(follow_path(0.0), 0.8);
    // 限速，再放开。xju_elevator 的 sensor_guard_node 就是这样做的
    const double max_speed = follow_path(0.3);
    EXPECT_GT(max_speed, 0.2);
    EXPECT_LT(max_speed, 0.31);
    EXPECT_GT(follow_path(0.0), 0.8);

    controller_->deactivate();
    controller_->cleanup();
    costmap_->cleanup();
}

// 照着路走到头，返回路上最快走到多少
double ControllerTest::follow_path(double speed_limit)
{
    controller_->reset();
    goal_checker_->reset();
    controller_->setSpeedLimit(speed_limit, false);

    // 从 (0, 0.4) 斜着穿过门，走到 (4, 2.8)
    const double yaw = std::atan2(2.4, 4.0);
    const double length = std::hypot(2.4, 4.0);
    nav_msgs::msg::Path path;
    path.header.frame_id = "map";
    path.header.stamp = node_->now();
    for (double s = 0; s < length; s += 0.05)
    {
        path.poses.push_back(get_pose(s * std::cos(yaw), 0.4 + s * std::sin(yaw), yaw));
    }
    path.poses.push_back(get_pose(4, 2.8, yaw));
    set_robot(*costmap_, 0, 0.4, 0.3);
    controller_->setPlan(path);

    // 每步 0.05 s，加速度和 velocity_smoother 里的一样
    const double dt = 0.05;
    double x = 0, y = 0.4, heading = 0.3, v = 0, w = 0;
    double max_speed = 0;
    int steps = 0, failures = 0;
    bool reached = false;
    for (; steps < 800; steps++)
    {
        set_robot(*costmap_, x, y, heading);
        auto pose = get_pose(x, y, heading);
        pose.header.frame_id = "odom";
        pose.header.stamp = node_->now();
        geometry_msgs::msg::Twist velocity;
        velocity.linear.x = v;
        velocity.angular.z = w;
        if (goal_checker_->isGoalReached(pose.pose, path.poses.back().pose, velocity))
        {
            reached = true;
            break;
        }
        geometry_msgs::msg::Twist cmd;
        try
        {
            cmd = controller_->computeVelocityCommands(pose, velocity, goal_checker_.get()).twist;
        }
        catch (const nav2_core::NoValidControl&)
        {
            failures++; // 这一下算不出来，先停住，下一步再算
        }
        v += std::clamp(cmd.linear.x - v, -1.0 * dt, 0.5 * dt);
        w += std::clamp(cmd.angular.z - w, -1.0 * dt, 1.0 * dt);
        max_speed = std::max(max_speed, v);
        heading += w * dt;
        x += v * dt * std::cos(heading);
        y += v * dt * std::sin(heading);
        // 车体是 0.4 m × 0.4 m，四个角和侧边都不能碰到墙
        for (const double front : {-0.1, 0.1, 0.3})
        {
            for (const double side : {-0.2, 0.2})
            {
                EXPECT_FALSE(is_wall(x + front * std::cos(heading) - side * std::sin(heading),
                                     y + front * std::sin(heading) + side * std::cos(heading)))
                    << "碰到墙了，位置 " << x << ", " << y << ", " << heading;
            }
        }
    }
    EXPECT_TRUE(reached) << "停在 " << x << ", " << y << ", " << heading;
    EXPECT_LT(failures, 20);
    std::cout << GetParam() << ": " << steps * dt << " s, 最快 " << max_speed << " m/s, 算不出来 " << failures << " 次"
              << std::endl;
    return max_speed;
}

INSTANTIATE_TEST_SUITE_P(Config, PlannerTest, testing::ValuesIn(get_names("planners")),
                         [](const auto& info) { return info.param; });
INSTANTIATE_TEST_SUITE_P(Config, ControllerTest, testing::ValuesIn(get_names("controllers")),
                         [](const auto& info) { return info.param; });
