// 本机闭环：真的 Nav2 控制器（MPPI、RotationShim、xju 的 EitherEndController）、真的 NavFn、真的膨胀层，加一个二维的电梯和站着的人
// mppi_sim <back|front> <趟数> <起始种子> [v] --ros-args --params-file ...
#include <chrono>
#include <cstdio>
#include <random>
#include <sstream>
#include "nav2_core/controller.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/inflation_layer.hpp"
#include "pluginlib/class_loader.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "xju_elevator/collision_brake.hpp"
void dbg(nav2_core::Controller* c);
struct Circle { double x, y, r; };
struct Seg { double x1, y1, x2, y2; };
static double cast(const std::vector<Seg>& segs, const std::vector<Circle>& cs, double x, double y, double a)
{
    const double dx = std::cos(a), dy = std::sin(a); double best = 1e9;
    for (const Seg& s : segs) { const double ex = s.x2 - s.x1, ey = s.y2 - s.y1, d = dx * ey - dy * ex; if (std::fabs(d) < 1e-9) continue; const double t = ((s.x1 - x) * ey - (s.y1 - y) * ex) / d, u = ((s.x1 - x) * dy - (s.y1 - y) * dx) / d; if (t > 0.02 && u >= 0 && u <= 1) best = std::min(best, t); }
    for (const Circle& c : cs) { const double ox = x - c.x, oy = y - c.y, b = ox * dx + oy * dy, q = ox * ox + oy * oy - c.r * c.r, h = b * b - q; if (h < 0) continue; const double t = -b - std::sqrt(h); if (t > 0.02) best = std::min(best, t); }
    return best;
}
struct Walker
{
    std::vector<std::pair<double, double>> path; size_t k = 0; int side = 1;
    static bool walkable(double x, double y) { if (x < 0.62) return x > -0.62 && std::fabs(y) < 0.62; return x > 1.3 || std::fabs(y) < 0.27; }
    void step(Circle& p, double rx, double ry, double yaw, double dt)
    {
        if (k >= path.size()) return;
        auto gap = [&](double px, double py) { const double dx = px - rx, dy = py - ry, x = std::cos(yaw) * dx + std::sin(yaw) * dy, y = -std::sin(yaw) * dx + std::cos(yaw) * dy; return std::hypot(std::max({-.1 - x, 0., x - .3}), std::max(std::fabs(y) - .2, 0.)) - .18; };
        const double dx = path[k].first - p.x, dy = path[k].second - p.y, d = std::hypot(dx, dy), len = std::min(d, 0.8 * dt), now = gap(p.x, p.y), h = std::atan2(dy, dx);
        auto ok = [&](double x, double y) { return walkable(x, y) && (gap(x, y) >= .12 || gap(x, y) > now + 1e-4); };
        if (d > 1e-6) { double nx = p.x + len * std::cos(h), ny = p.y + len * std::sin(h); bool go = ok(nx, ny); if (!go) { const int first = side; for (int s : {first, -first}) { for (double turn = .35; turn < 1.8 && !go; turn += .35) { nx = p.x + len * std::cos(h + s * turn); ny = p.y + len * std::sin(h + s * turn); if (ok(nx, ny)) { side = s; go = true; } } if (go) break; } } if (go) { p.x = nx; p.y = ny; } }
        const bool nearby = k + 1 < path.size() && d < .35 && gap(path[k].first, path[k].second) < .12; if (d - len < 1e-3 || nearby) ++k;
    }
};
class Grid : public nav2_costmap_2d::Layer
{
public:
    std::vector<unsigned char> occ;
    void updateBounds(double, double, double, double* a, double* b, double* c, double* d) override { *a = -1e3; *b = -1e3; *c = 1e3; *d = 1e3; }
    void updateCosts(nav2_costmap_2d::Costmap2D& m, int x0, int y0, int x1, int y1) override
    { for (int j = y0; j < y1; ++j) for (int i = x0; i < x1; ++i) m.setCost(i, j, occ[j * m.getSizeInCellsX() + i] ? 254 : 0); }
    void reset() override {}
    bool isClearable() override { return true; }
};
struct Map
{
    nav2_costmap_2d::LayeredCostmap layered; std::shared_ptr<Grid> grid = std::make_shared<Grid>(); std::shared_ptr<nav2_costmap_2d::InflationLayer> inflation = std::make_shared<nav2_costmap_2d::InflationLayer>();
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>();
    Map(const std::string& frame, rclcpp_lifecycle::LifecycleNode::SharedPtr node, tf2_ros::Buffer* tf, rclcpp::CallbackGroup::SharedPtr g, double pad) : layered(frame, false, false)
    {
        layered.resizeMap(120, 120, 0.05, -2.0, -3.0); grid->occ.assign(120 * 120, 0);
        layered.addPlugin(grid); layered.addPlugin(inflation);
        grid->initialize(&layered, "grid", tf, std::static_pointer_cast<nav2_util::LifecycleNode>(node), g); inflation->initialize(&layered, frame == "map" ? "inflation_global" : "inflation_layer", tf, std::static_pointer_cast<nav2_util::LifecycleNode>(node), g);
        std::vector<geometry_msgs::msg::Point> f; for (auto [x, y] : std::vector<std::pair<double, double>>{{.3, .15}, {.25, .2}, {-.1, .2}, {-.1, -.2}, {.25, -.2}, {.3, -.15}}) { geometry_msgs::msg::Point p; p.x = x; p.y = y; f.push_back(p); }
        nav2_costmap_2d::padFootprint(f, pad); layered.setFootprint(f); ros->layered = &layered; ros->global = frame;
    }
    void ray(double x, double y, double a, double r, bool hit)
    {
        auto* m = layered.getCostmap(); const double dx = std::cos(a), dy = std::sin(a); unsigned i, j; int last = -1; int h = -1;
        if (hit && m->worldToMap(x + r * dx, y + r * dy, i, j)) h = j * 120 + i;
        for (double t = 0; t < r; t += 0.025) if (m->worldToMap(x + t * dx, y + t * dy, i, j)) { const int k = j * 120 + i; if (k != h && k != last) grid->occ[k] = 0; last = k; }
        if (h >= 0) marks.push_back(h);
    }
    std::vector<int> marks; std::vector<int> fixed;
    void update() { for (int k : marks) grid->occ[k] = 1; for (int k : fixed) grid->occ[k] = 1; marks.clear(); layered.updateMap(0, 0, 0); }
};
class Checker : public nav2_core::GoalChecker
{
public:
    void initialize(const rclcpp_lifecycle::LifecycleNode::WeakPtr&, const std::string&, const std::shared_ptr<nav2_costmap_2d::Costmap2DROS>) override {}
    void reset() override {}
    bool isGoalReached(const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Pose&, const geometry_msgs::msg::Twist&) override { return false; }
    bool getTolerances(geometry_msgs::msg::Pose& p, geometry_msgs::msg::Twist&) override { p.position.x = p.position.y = 0.2; tf2::Quaternion q; q.setRPY(0, 0, 0.1); p.orientation = tf2::toMsg(q); return true; }
};
int main(int argc, char** argv)
{
    rclcpp::init(argc, argv); auto args = rclcpp::remove_ros_arguments(argc, argv);
    const bool back = args[1] == "back"; const int runs = std::stoi(args[2]), seed0 = std::stoi(args[3]); const bool verbose = args.size() > 4;
    auto node = std::make_shared<nav2_util::LifecycleNode>("controller_server", "", rclcpp::NodeOptions().allow_undeclared_parameters(true).automatically_declare_parameters_from_overrides(true));
    (void)rcutils_logging_set_logger_level(node->get_logger().get_name(), RCUTILS_LOG_SEVERITY_ERROR); (void)rcutils_logging_set_logger_level("", RCUTILS_LOG_SEVERITY_ERROR);
    auto group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
    for (auto* k : {"inflation_layer.inflation_radius", "inflation_layer.cost_scaling_factor"}) if (!node->has_parameter(k)) node->declare_parameter(k, std::string(k).find("radius") != std::string::npos ? 0.36 : 2.61);
    node->declare_parameter("inflation_global.inflation_radius", std::getenv("GRAD") ? atof(std::getenv("GRAD")) : 0.36); node->declare_parameter("inflation_global.cost_scaling_factor", std::getenv("GSCALE") ? atof(std::getenv("GSCALE")) : 2.61); // 全局代价地图的膨胀
    auto tf = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    tf->setUsingDedicatedThread(true);
    auto put = [&](const char* parent, const char* child, double x, double y, double yaw) { geometry_msgs::msg::TransformStamped m; m.header.frame_id = parent; m.child_frame_id = child; m.header.stamp = node->now(); m.transform.translation.x = x; m.transform.translation.y = y; m.transform.rotation.z = std::sin(yaw / 2); m.transform.rotation.w = std::cos(yaw / 2); tf->setTransform(m, "sim", true); };
    put("map", "odom", 0, 0, 0);
    if (verbose) for (auto* k : {"CabinPath.vx_min", "CabinPath.vx_max", "FollowPath.vx_min", "FollowPath.vx_max", "CabinPath.batch_size", "inflation_layer.inflation_radius", "inflation_layer.cost_scaling_factor", "controller_frequency"}) printf("%s %s\n", k, node->has_parameter(k) ? node->get_parameter(k).value_to_string().c_str() : "没有");
    int ok = 0, slow = 0, bad = 0, nreset = 0, late = 0; double total = 0, nearest = 9; std::vector<double> times;
    std::shared_ptr<nav2_core::Controller> controller; std::shared_ptr<nav2_core::GlobalPlanner> planner;
    for (int run = 0; run < runs; ++run)
    {
        std::mt19937 rng(seed0 + run); auto noise = [&](double s) { return std::normal_distribution<double>(0, s)(rng); };
        Map local("odom", node, tf.get(), group, 0.0), global("map", node, tf.get(), group, 0.05);
        const std::string name = back ? "CabinPath" : "FollowPath";
        controller.reset(pluginlib::ClassLoader<nav2_core::Controller>("", "").createUnmanagedInstance(back ? "xju_pnc::EitherEndController" : "nav2_rotation_shim_controller::RotationShimController"));
        controller->configure(node, name, tf, local.ros); controller->activate();
        planner.reset(pluginlib::ClassLoader<nav2_core::GlobalPlanner>("", "").createUnmanagedInstance("nav2_navfn_planner::NavfnPlanner")); planner->configure(node, "GridBased", tf, global.ros); planner->activate();
        const std::vector<Seg> segs{{-.8, -.8, -.8, .8}, {-.8, .8, .8, .8}, {-.8, -.8, .8, -.8}, {.8, .4, .8, .8}, {.8, -.4, .8, -.8}, {.8, .4, 1.15, .4}, {.8, -.4, 1.15, -.4}, {1.15, .4, 1.15, 3.2}, {1.15, -.4, 1.15, -3.2}};
        const std::string scene = std::getenv("SCENE") ? std::getenv("SCENE") : "between";
        std::vector<Circle> people; double gx0 = -0.25, gy0 = 0; auto add = [&](double px, double py) { people.push_back({px + noise(.02), py + noise(.02), .18}); };
        if (scene == "between") add(-0.1, 0.6), add(-0.1, -0.6), add(0.44, 0.3);
        if (scene == "doorside") add(0.5, 0.45), gy0 = -0.32;           // 门边一个人，停到另一边
        if (scene == "rider") add(-0.5, -0.5), gy0 = 0.32;              // 角上一个人
        if (scene == "crowd") add(-0.55, 0.55), add(-0.55, -0.55), add(-0.55, 0), gx0 = 0.1, gy0 = -0.32;
        if (scene == "empty") gy0 = 0.32;
        const bool squeeze = scene == "squeeze"; const double turn_at = std::getenv("SQUEEZE") ? atof(std::getenv("SQUEEZE")) : 0.66; Walker w1, w2; int phase = 0; double swept = 0; if (squeeze) { people.push_back({-0.45, -0.5, .14}); people.push_back({-0.45, 0.5, .14}); gx0 = -0.25; gy0 = 0.0; w1.path = {{0.1, -0.35}}; w2.path = {{0.0, 0.3}}; }
        const bool step_out = scene == "step_out"; Walker walker; if (step_out) { people.push_back({-0.25, 0.54, .18}); add(-0.25, -0.54); gx0 = 0.26; gy0 = 0.0; walker.path = {{0.05, 0.57}, {0.5, 0.15}, {1.6, 0.0}, {2.3, -1.6}, {2.3, -2.6}}; } // 出去让人：他走到车头左前方就过不去了
        const bool free_scene = scene == "free"; if (const char* e = std::getenv("PEOPLE"); free_scene && e) { std::stringstream ss(e); std::string one; while (std::getline(ss, one, ';')) { double a, b; if (sscanf(one.c_str(), "%lf,%lf", &a, &b) == 2) add(a, b); } } // SCENE=free FROM=x,y,度 TO=x,y,度 PEOPLE="x,y;x,y"
        double x = 1.95 + noise(.04), y = noise(.03), yaw = (back ? 0 : M_PI) + 0.12 + noise(.05), v = 0, w = 0, cv = 0, cw = 0;
        double gx = gx0 + noise(.02), gy = gy0 + noise(.02), gyaw = std::atan2(-gy, 0.8 - gx);
        const bool out = std::getenv("OUT"); // 从停车位往外走，走到门外的 (2.4, 0)
        if (free_scene) { double a = 0, b = 0, c = 0; sscanf(std::getenv("FROM"), "%lf,%lf,%lf", &a, &b, &c); x = a + noise(.03); y = b + noise(.03); yaw = c / 57.3 + noise(.06); sscanf(std::getenv("TO"), "%lf,%lf,%lf", &a, &b, &c); if (std::string(std::getenv("TO")).rfind("here,", 0) == 0) { a = x; b = y; c = atof(std::getenv("TO") + 5); } gx = a; gy = b; gyaw = c / 57.3; }
        if (out) { x = gx + noise(.05); y = gy + noise(.05); yaw = gyaw + noise(.12); const char* gs = std::getenv("GOAL"); gx = step_out && !gs ? 2.2 : 2.4; gy = step_out && !gs ? (std::getenv("RIGHT") ? -0.9 : 0.9) : 0; gyaw = std::atan2(gy, 1.4) ; if (gs) { gx = 1.8; gy = atof(gs); gyaw = 0; } }
        if (step_out) for (int q = 0; q < (std::getenv("HEAD") ? atof(std::getenv("HEAD")) * 20 : 60); ++q) walker.step(people[0], x, y, yaw, 0.05); // 他先走，走到走不动；HEAD 是他走了多久机器人才动
        const double quick = std::getenv("QUICK") ? atof(std::getenv("QUICK")) : 0.0; double bx = x, by = y, ba = yaw, bt = 0; int resets = 0; // 这么久没有往前走，就清一次局部代价地图、控制器重新开始，和 Nav2 的行为树一样
        const double ls = std::getenv("LOC") ? atof(std::getenv("LOC")) : 1.0; double ea = noise(.025) * ls, ex = noise(.02) * ls, ey = noise(.02) * ls; auto to_map = [&](double px, double py) { const double dx = px - x, dy = py - y; return std::pair<double, double>{x + ex + std::cos(ea) * dx - std::sin(ea) * dy, y + ey + std::sin(ea) * dx + std::cos(ea) * dy}; };
        for (const Seg& q : segs) { const double n = std::hypot(q.x2 - q.x1, q.y2 - q.y1); for (double u = 0; u <= n; u += 0.02) { unsigned i, j; if (global.layered.getCostmap()->worldToMap(q.x1 + (q.x2 - q.x1) * u / n, q.y1 + (q.y2 - q.y1) * u / n, i, j)) global.fixed.push_back(j * 120 + i); } }
        int fails = 0; std::string why; std::vector<std::string> log;
        nav_msgs::msg::Path path; double still = 0, longest = 0, close = 9, done = -1; Checker checker; xju_elevator::CollisionBrake brake{xju_elevator::CollisionBrake::Params{}};
        bool force = false;
        for (int k = 0; k < 1200; ++k)
        {
            const double t = k * 0.05; if (k % 20 == 7) { ea = 0.6 * ea + noise(.02) * ls; ex = 0.6 * ex + noise(.016) * ls; ey = 0.6 * ey + noise(.016) * ls; }
            { const auto o = to_map(0, 0); put("map", "odom", o.first, o.second, ea); } put("odom", "base_link", x, y, yaw);
            if (k % 4 == 0)
            {
                const double c = std::cos(yaw), s = std::sin(yaw);
                auto scan = [&](double off, double from, double to, double step, double range, bool l, bool g) { for (double a = from; a <= to; a += step) { double r = cast(segs, people, x + off * c, y + off * s, yaw + a); const bool hit = r < range; r = std::min(r, range) + (hit ? noise(.01) : 0); if (l) local.ray(x + off * c, y + off * s, yaw + a, r, hit); if (g) { const auto o = to_map(x + off * c, y + off * s); global.ray(o.first, o.second, yaw + a + ea, r, hit); } } };
                scan(0.1, -M_PI, M_PI, M_PI / 360, 6, true, true); scan(0.29, -1.93, 1.93, 0.0056, 4.4, true, true); if (back) scan(-0.105, M_PI - 0.75, M_PI + 0.75, 0.0087, 4.4, true, true);
                local.update(); if (k % 10 == 0) global.update();
                sensor_msgs::msg::LaserScan m; m.angle_min = -M_PI; m.angle_increment = M_PI / 180; m.range_min = 0.1; m.range_max = 10; for (int i = 0; i < 360; ++i) m.ranges.push_back(cast(segs, people, x + 0.1 * c, y + 0.1 * s, yaw - M_PI + i * M_PI / 180) + noise(.01));
                brake.set_scan(m, {0.1, 0, 0}, {x, y, yaw}, t);
            }
            geometry_msgs::msg::PoseStamped pose; pose.header.frame_id = "odom"; pose.header.stamp = node->now(); pose.pose.position.x = x; pose.pose.position.y = y; pose.pose.orientation.z = std::sin(yaw / 2); pose.pose.orientation.w = std::cos(yaw / 2);
            if (k % 20 == 0 || force)
            {
                force = false;
                geometry_msgs::msg::PoseStamped a = pose, b = pose; a.header.frame_id = b.header.frame_id = "map"; { const auto o = to_map(x, y); a.pose.position.x = o.first; a.pose.position.y = o.second; a.pose.orientation.z = std::sin((yaw + ea) / 2); a.pose.orientation.w = std::cos((yaw + ea) / 2); } b.pose.position.x = gx; b.pose.position.y = gy; b.pose.orientation.z = std::sin(gyaw / 2); b.pose.orientation.w = std::cos(gyaw / 2);
                try { path = planner->createPlan(a, b, []() { return false; }); controller->setPlan(path); } catch (const std::exception& e) { if (verbose) printf("规划失败 %s\n", e.what()); }
            }
            double tv = 0, tw = 0; geometry_msgs::msg::Twist speed; speed.linear.x = v; speed.angular.z = w;
            if (verbose && args[4] == "path" && k < 2) { for (size_t i = 0; i < path.poses.size(); i += 10) printf("(%.2f %.2f) ", path.poses[i].pose.position.x, path.poses[i].pose.position.y); printf("\n"); }
            if (!path.poses.empty()) try { const auto cmd = controller->computeVelocityCommands(pose, speed, &checker); tv = cmd.twist.linear.x; tw = cmd.twist.angular.z; if (verbose && args[4] == "dbg" && k < 40 && k % 4 == 0) dbg(controller.get()); } catch (const std::exception& e) { ++fails; why = e.what(); if (verbose) printf("控制失败 %s\n", e.what()); }
            if (std::hypot(x - bx, y - by) > 0.15 || std::fabs(yaw - ba) > 0.3) { bx = x; by = y; ba = yaw; bt = t; }
            else if (quick > 0 && t - bt > quick) { bt = t; ++resets; std::fill(local.grid->occ.begin(), local.grid->occ.end(), 0); local.update(); controller->reset(); if (!path.poses.empty()) controller->setPlan(path); tv = tw = 0; if (verbose) printf("%.1f 没有往前走，清一次\n", t); }
            auto limit = [](double now, double want, double up, double down) { const double a = (std::fabs(want) > std::fabs(now) && want * now >= 0) ? up : down; return now + std::clamp(want - now, -a * 0.05, a * 0.05); };
            cv = limit(cv, std::clamp(tv, back ? -.6 : -.6, .6), 0.5, 1.0); cw = limit(cw, std::clamp(tw, -.8, .8), 1.0, 1.0);
            const double scale = brake.update(cv, cw, 0.05);
            v += (cv * scale - v) * 0.4; w += (cw * scale - w) * 0.4;
            x += v * std::cos(yaw) * 0.05; y += v * std::sin(yaw) * 0.05; yaw += w * 0.05;
            if (step_out) walker.step(people[0], x, y, yaw, 0.05);
            if (squeeze)
            {
                if (x < 1.45) { w1.step(people[0], x, y, yaw, 0.05); w2.step(people[1], x, y, yaw, 0.05); }
                if (phase == 0 && x < turn_at + (std::getenv("OTHER") ? 0.12 : 0.0)) { phase = 1; if (std::getenv("OTHER")) { gx = 0.1; gy = 0.32; gyaw = std::atan2(-gy, 0.7); force = true; } }
                if (phase == 1 && x < turn_at) { phase = 2; gx = 2.2; gy = rng() % 2 ? 0.9 : -0.9; gyaw = std::atan2(gy, 1.4); force = true; if (verbose) printf("%.1f 退出来，去 %.2f %.2f %.0f°\n", t, gx, gy, gyaw * 57.3); }
                if (phase == 2) swept += w * 0.05;
            }
            still = std::fabs(v) < 0.04 ? still + 0.05 : 0; longest = std::max(longest, still);
            for (const Circle& p : people) { const double dx = p.x - x, dy = p.y - y, px = dx * std::cos(yaw) + dy * std::sin(yaw), py = -dx * std::sin(yaw) + dy * std::cos(yaw); close = std::min(close, std::hypot(std::max({-.1 - px, 0., px - .3}), std::max(std::fabs(py) - .2, 0.)) - p.r); }
            if (verbose && args[4] == "map" && k == 20) { auto* m = local.layered.getCostmap(); std::vector<std::string> g; for (double u = 1.5; u > -0.9; u -= 0.05) { std::string l; for (double q = 1.05; q > -1.06; q -= 0.05) { unsigned i, j; m->worldToMap(u + .001, q + .001, i, j); const int c = m->getCost(i, j); char ch = c >= 254 ? '#' : c >= 253 ? '@' : c > 100 ? '+' : c > 0 ? '-' : ' '; for (auto& e : path.poses) if (std::fabs(e.pose.position.x - u) < .026 && std::fabs(e.pose.position.y - q) < .026) ch = 'o'; l += ch; } printf("%5.2f |%s|\n", u, l.c_str()); } printf("路径 %zu 点\n", path.poses.size()); }
            if (std::getenv("BAD") && k % 10 == 0) { char b[300]; snprintf(b, sizeof(b), "%5.1f x=%.2f y=%.2f yaw=%.0f v=%.2f w=%.2f cmd %.2f %.2f 失败 %d %s", t, x, y, yaw * 180 / M_PI, v, w, tv, tw, fails, why.c_str()); log.push_back(b); fails = 0; why.clear(); }
            if (verbose && k % 10 == 0) printf("%5.1f x=%.2f y=%.2f yaw=%.0f v=%.2f w=%.2f cmd %.2f %.2f 缩放 %.2f\n", t, x, y, yaw * 180 / M_PI, v, w, tv, tw, scale);
            { const auto o = to_map(x, y); if (free_scene) { swept += std::fabs(w) * 0.05; } if ((!squeeze || phase == 2) && std::hypot(o.first - gx, o.second - gy) < (out || squeeze ? 0.35 : 0.2) && (!free_scene || std::fabs(std::remainder(yaw + ea - gyaw, 2 * M_PI)) < 0.15)) { done = t; break; } }
        }
        ++(done < 0 ? bad : longest > 2.0 ? slow : ok); if (done >= 0) { total += done; times.push_back(done); } nearest = std::min(nearest, close);
        nreset += resets; if (done > 12) ++late;
        if (squeeze) { static int around = 0, touch = 0; around += std::fabs(swept) > 2.0; touch += close < 0; printf("种子 %d 转了 %.0f° 离人 %.2f%s｜到现在掉头 %d 碰到 %d\n", seed0 + run, swept * 57.3, close, std::fabs(swept) > 2.0 ? " 掉头了" : "", around, touch); }
        if (free_scene) { static double sum = 0, most = 0; sum += swept; most = std::max(most, swept); if (run + 1 == runs) printf("平均一共转了 %.0f°，最多 %.0f°\n", sum / runs * 57.3, most * 57.3); }
        if (verbose || runs <= 12) printf("种子 %d：%s %.1f s，最长停 %.1f s，离人最近 %.2f m\n", seed0 + run, done < 0 ? "没到" : "到了", done, longest, close);
        if (std::getenv("BAD") && (done < 0 || longest > 2.0)) printf("不顺利 种子 %d %.1f s 停 %.1f s 最后 (%.2f %.2f %.0f°)\n", seed0 + run, done, longest, x, y, yaw * 180 / M_PI);
        if (std::getenv("BAD") && (done < 0 || longest > 2.0)) { size_t from = 0, n = 0; for (size_t q = 0; q < log.size(); ++q) if (log[q].find("v=0.00") != std::string::npos || log[q].find("v=-0.0") != std::string::npos) { if (++n == 3) { from = q > 5 ? q - 5 : 0; break; } } else n = 0; for (size_t q = from; q < std::min(log.size(), from + 16); ++q) puts(("   " + log[q]).c_str());
            auto* m = local.layered.getCostmap(); for (double u = x + 0.6; u > x - 0.6; u -= 0.05) { std::string l; for (double q = 0.85; q > -0.86; q -= 0.05) { unsigned i, j; if (!m->worldToMap(u, q, i, j)) continue; const int c = m->getCost(i, j); char ch = c >= 254 ? '#' : c >= 253 ? '@' : c > 100 ? '+' : c > 0 ? '-' : ' '; const double dx = u - x, dy = q - y, px = dx * std::cos(yaw) + dy * std::sin(yaw), py = -dx * std::sin(yaw) + dy * std::cos(yaw); if (px > -.1 && px < .3 && std::fabs(py) < .2) ch = ch == '#' ? 'X' : 'B'; l += ch; } printf("   %5.2f |%s|\n", u, l.c_str()); } }
        fflush(stdout); controller->deactivate(); controller->cleanup();
    }
    std::sort(times.begin(), times.end());
    printf("%s %d 趟：顺利 %d，停过 2 s 以上 %d，60 s 没到 %d；到的平均 %.1f s，九成在 %.1f s 以内，最长 %.1f s，超过 12 s 的 %d；清过 %d 次；离人最近 %.2f m\n", args[1].c_str(), runs, ok, slow, bad, times.empty() ? 0 : total / times.size(), times.empty() ? 0 : times[times.size() * 9 / 10], times.empty() ? 0 : times.back(), late, nreset, nearest);
    fflush(stdout); _exit(0);
}
