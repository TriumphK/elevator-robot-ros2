// 一步一步地跑：控制器、规划器、代价地图用的都是 Nav2 真的插件，时间由这里推进，电脑快慢不影响结果
// 用法 lockstep <起点终点.json> <输出.json> <地图.yaml> [慢几倍] --ros-args --params-file ...
#include <array>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include <pluginlib/class_loader.hpp>
#include <rcl/time.h>
#include <rclcpp/rclcpp.hpp>
#include <unistd.h>
#include "nav2_core/controller.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_core/global_planner.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_core/progress_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "nav2_map_server/map_io.hpp"
#include "nav2_util/lifecycle_node.hpp"
#include "tf2_ros/buffer.h"
using json = nlohmann::json;
using namespace nav2_costmap_2d;
struct Person { double x, y, r; bool seen; double cx = 0, cy = 0, dx = 0, dy = 0, amp = 0, speed = 0, phase = 0, sx = 0, sy = 0, wait = 0; };   // amp > 0 的来回走；sx、sy 是上次看到的地方
struct World {
  nav_msgs::msg::OccupancyGrid m; std::vector<float> d; std::vector<Person> people;
  double R() const { return m.info.resolution; }
  bool occ(double x, double y) const { int i = std::floor((x - m.info.origin.position.x) / R()), j = std::floor((y - m.info.origin.position.y) / R()); if (i < 0 || j < 0 || i >= (int)m.info.width || j >= (int)m.info.height) return true; return m.data[j * m.info.width + i] > 50; }
  float dist(double x, double y) const { int i = std::floor((x - m.info.origin.position.x) / R()), j = std::floor((y - m.info.origin.position.y) / R()); if (i < 0 || j < 0 || i >= (int)m.info.width || j >= (int)m.info.height) return 0; return d[j * m.info.width + i]; }
  void edt() {   // 到最近的墙多远
    int W = m.info.width, H = m.info.height; const double INF = 1e12; std::vector<double> f(size_t(W) * H); for (size_t k = 0; k < f.size(); k++) f[k] = m.data[k] > 50 ? 0 : INF;
    auto pass = [&](int n, auto get, auto set) { std::vector<double> g(n), z(n + 1); std::vector<int> v(n); for (int q = 0; q < n; q++) g[q] = get(q); int k = 0; v[0] = 0; z[0] = -INF; z[1] = INF; for (int q = 1; q < n; q++) { double s; while (true) { s = ((g[q] + double(q) * q) - (g[v[k]] + double(v[k]) * v[k])) / (2.0 * q - 2.0 * v[k]); if (s <= z[k] && k > 0) k--; else break; } if (s <= z[k]) { v[0] = q; z[0] = -INF; z[1] = INF; k = 0; } else { k++; v[k] = q; z[k] = s; z[k + 1] = INF; } } k = 0; for (int q = 0; q < n; q++) { while (z[k + 1] < q) k++; set(q, double(q - v[k]) * (q - v[k]) + g[v[k]]); } };
    for (int i = 0; i < W; i++) pass(H, [&](int q) { return f[size_t(q) * W + i]; }, [&](int q, double v) { f[size_t(q) * W + i] = v; });
    for (int j = 0; j < H; j++) { std::vector<double> o(W); pass(W, [&](int q) { return f[size_t(j) * W + q]; }, [&](int q, double v) { o[q] = v; }); for (int i = 0; i < W; i++) f[size_t(j) * W + i] = o[i]; }
    d.resize(f.size()); for (size_t k = 0; k < f.size(); k++) d[k] = std::sqrt(f[k]) * R();
  }
  bool clearTo(double x, double y, double X, double Y, double r) const { double L = std::hypot(X - x, Y - y); if (L - r > 6.0) return false; for (double s = 0.1; s < L - r; s += 0.05) if (occ(x + (X - x) * s / L, y + (Y - y) * s / L)) return false; return true; }
  bool look(double x, double y) {   // 6 m 以内、没有被墙挡住就看得到
    bool fresh = false; for (auto & p : people) { if (clearTo(x, y, p.x, p.y, p.r)) { if (!p.seen || std::hypot(p.sx - p.x, p.sy - p.y) > 0.02) fresh = true; p.seen = true; p.sx = p.x; p.sy = p.y; } else if (p.seen && clearTo(x, y, p.sx, p.sy, p.r)) { p.seen = false; fresh = true; } } return fresh;
  }
};
static World G;
class Truth : public Layer {
public:
  void onInitialize() override { current_ = true; enabled_ = true; }
  void reset() override {}
  bool isClearable() override { return false; }
  bool full = true, window = false;
  void updateBounds(double x, double y, double, double * a, double * b, double * c, double * d) override { if (!window || full) { *a = *b = -1e5; *c = *d = 1e5; full = false; } else { *a = x - 7; *b = y - 7; *c = x + 7; *d = y + 7; } }
  void updateCosts(Costmap2D & m, int i0, int j0, int i1, int j1) override {
    for (int j = j0; j < j1; j++) for (int i = i0; i < i1; i++) { double x, y; m.mapToWorld(i, j, x, y); bool o = G.occ(x, y); for (auto & p : G.people) if (!o && p.seen && std::hypot(x - p.sx, y - p.sy) < p.r) o = true; if (o) m.setCost(i, j, LETHAL_OBSTACLE); }
  }
};
static double yawOf(const geometry_msgs::msg::Quaternion & q) { return 2 * std::atan2(q.z, q.w); }
static geometry_msgs::msg::PoseStamped P(double x, double y, double a) { geometry_msgs::msg::PoseStamped p; p.header.frame_id = "map"; p.pose.position.x = x; p.pose.position.y = y; p.pose.orientation.z = std::sin(a / 2); p.pose.orientation.w = std::cos(a / 2); return p; }
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv); auto args = rclcpp::remove_ros_arguments(argc, argv); if (args.size() < 4) return 1;
  json cases; std::ifstream(args[1]) >> cases; const double slow = args.size() > 4 ? std::stod(args[4]) : 1.0; const bool trace = getenv("TRACE") != nullptr, PEOPLE2 = getenv("PEOPLE2") != nullptr;
  if (nav2_map_server::loadMapFromYaml(args[3], G.m) != nav2_map_server::LOAD_MAP_SUCCESS) return 2;
  G.edt();
  auto ctl = std::make_shared<nav2_util::LifecycleNode>("controller_server", ""), pln = std::make_shared<nav2_util::LifecycleNode>("planner_server", "");
  auto local = std::make_shared<Costmap2DROS>("local_costmap", "/", "local_costmap", false), global = std::make_shared<Costmap2DROS>("global_costmap", "/", "global_costmap", false);
  std::vector<rclcpp::Clock::SharedPtr> clocks{ctl->get_clock(), pln->get_clock(), local->get_clock(), global->get_clock()};
  int64_t ms = 1000000; for (auto & c : clocks) (void)!rcl_enable_ros_time_override(c->get_clock_handle());
  auto setTime = [&] { for (auto & c : clocks) (void)!rcl_set_ros_time_override(c->get_clock_handle(), ms * 1000000LL); }; setTime();
  auto now = [&] { return ctl->now(); };
  double x = 1, y = 1, a = 0, v = 0, w = 0;
  auto setTf = [&] { for (auto & c : {local, global}) { geometry_msgs::msg::TransformStamped t; t.header.stamp = now(); t.header.frame_id = "map"; t.child_frame_id = "odom"; t.transform.rotation.w = 1; c->getTfBuffer()->setTransform(t, "sim", true); t.header.frame_id = "odom"; t.child_frame_id = "base_link"; t.transform.translation.x = x; t.transform.translation.y = y; t.transform.rotation.z = std::sin(a / 2); t.transform.rotation.w = std::cos(a / 2); c->getTfBuffer()->setTransform(t, "sim", true); } };
  std::shared_ptr<Truth> gtruth;
  for (auto & c : {local, global}) { c->configure(); auto t = std::make_shared<Truth>(); if (c == global) { t->window = true; gtruth = t; } auto L = c->getLayeredCostmap(); t->initialize(L, "truth", c->getTfBuffer().get(), c, nullptr); L->getPlugins()->insert(L->getPlugins()->begin(), t); }
  setTf(); for (auto & c : {local, global}) { c->updateMap(); c->activate(); }
  ctl->declare_parameter("controller_frequency", 20.0); ctl->declare_parameter("failure_tolerance", 0.0); const double tol = ctl->get_parameter("failure_tolerance").as_double();
  auto str = [](auto n, const std::string & k) { if (!n->has_parameter(k)) n->declare_parameter(k, rclcpp::ParameterType::PARAMETER_STRING); return n->get_parameter(k).as_string(); };
  pluginlib::ClassLoader<nav2_core::Controller> cl("nav2_core", "nav2_core::Controller"); pluginlib::ClassLoader<nav2_core::GlobalPlanner> pl("nav2_core", "nav2_core::GlobalPlanner"); pluginlib::ClassLoader<nav2_core::GoalChecker> gl("nav2_core", "nav2_core::GoalChecker"); pluginlib::ClassLoader<nav2_core::ProgressChecker> ql("nav2_core", "nav2_core::ProgressChecker");
  ctl->configure(); pln->configure(); ctl->activate(); pln->activate();
  auto gc = gl.createUniqueInstance(str(ctl, "goal_checker.plugin")); gc->initialize(ctl, "goal_checker", local); auto pc = ql.createUniqueInstance(str(ctl, "progress_checker.plugin")); pc->initialize(ctl, "progress_checker");
  auto c = cl.createUniqueInstance(str(ctl, "FollowPath.plugin")); c->configure(ctl, "FollowPath", local->getTfBuffer(), local); c->activate();
  auto p = pl.createUniqueInstance(str(pln, "GridBased.plugin")); p->configure(pln, "GridBased", global->getTfBuffer(), global); p->activate();
  auto num = [](const char * k, double d) { return getenv(k) ? std::atof(getenv(k)) : d; }; const double AV = 0.5, DV = 1.0, AW = 1.0, DW = 1.0, MV = num("MV", 0.6), MW = num("MW", 0.8);
  auto lim = [](double cur, double cmd, double acc, double dec) { double d = cmd - cur, m = (std::abs(cmd) >= std::abs(cur) && cur * cmd >= 0 ? acc : dec) / 20.0; return cur + std::clamp(d, -m, m); };
  json out = json::array(); int idx = 0;
  std::vector<std::array<double, 2>> fp; for (double u = -0.1; u <= 0.2501; u += 0.05) for (double s : {-0.2, 0.2}) fp.push_back({u, s}); for (double s = -0.15; s <= 0.1501; s += 0.05) { fp.push_back({0.3, s}); fp.push_back({-0.1, s}); }
  for (auto & L : cases["legs"]) {
    x = L["s"][0]; y = L["s"][1]; a = L["s"][2]; v = w = 0; G.people.clear(); if (!L["person"].is_null()) G.people.push_back(Person{L["person"][0], L["person"][1], L["person"][2], false});
    if (L.contains("walk") && !L["walk"].is_null()) { auto & q = L["walk"]; Person p{q[0], q[1], 0.25, false}; p.cx = q[0]; p.cy = q[1]; p.dx = q[2]; p.dy = q[3]; p.amp = q[4]; p.speed = q[5]; p.phase = q[6]; G.people.push_back(p); }
    if (L.contains("walks")) for (auto & q : L["walks"]) { Person p{q[0], q[1], 0.25, false}; p.cx = q[0]; p.cy = q[1]; p.dx = q[2]; p.dy = q[3]; p.amp = q[4]; p.speed = q[5]; p.phase = q[6]; G.people.push_back(p); }
    auto move = [&](double dt) { for (auto & p : G.people) { if (p.amp <= 0) continue; double c1 = std::cos(a), s1 = std::sin(a), near1 = 9; for (double u : {-0.1, 0.1, 0.3}) near1 = std::min(near1, std::hypot(x + c1 * u - p.x, y + s1 * u - p.y)); double T0 = 4 * p.amp, q0 = std::fmod(std::fmod(p.phase, T0) + T0, T0), sg = (q0 < p.amp || q0 >= 3 * p.amp) ? 1 : -1; const bool away = PEOPLE2 && sg * (p.dx * (p.x - x) + p.dy * (p.y - y)) > 0;
      if (near1 < 0.75 && !away) { p.wait += dt; if (PEOPLE2 && p.wait > 3.0) { p.phase = 2 * p.amp - q0; p.wait = 0; } continue; }   // 被机器人挡住就停下；PEOPLE2 时等 3 s 还过不去就掉头往回走，走开的时候不用停
      p.wait = 0; p.phase = q0 + p.speed * dt; double T = 4 * p.amp, q = std::fmod(p.phase, T), s = q < p.amp ? q : q < 3 * p.amp ? 2 * p.amp - q : q - T; p.x = p.cx + p.dx * s; p.y = p.cy + p.dy * s; } }; move(0);
    const auto goal = P(L["g"][0], L["g"][1], L["g"][2]); ms += 5000; setTime(); setTf(); G.look(x, y); gtruth->full = true; global->updateMap(); local->updateMap(); c->reset();
    double sv = 0, sw = 0, tv = 0, tw = 0, len = 0, turn = 0, jerk = 0, wall = 9, near = 9, cmax = 0, csum = 0, lastw = 0; int cn = 0, hits = 0, fails = 0, recov = 0, follow = 0, over = 0; bool ok = false, active = false, dirty = false; std::string why;
    const int64_t t0 = ms; int64_t nextc = ms, ready = -1, wait = -1, nextplan = ms; double rv = 0, rw = 0; rclcpp::Time valid = now(); geometry_msgs::msg::PoseStamped endp; json tr = json::array(), plans = json::array();
    auto plan = [&](bool first) -> bool { for (int k = 0; k < 2; k++) { try { auto q = p->createPlan(P(x, y, a), goal, [] { return false; }); if (q.poses.empty()) throw std::runtime_error("空路径"); q.header.frame_id = "map"; q.header.stamp = now(); for (auto & s : q.poses) { s.header.frame_id = "map"; s.header.stamp = now(); } c->setPlan(q); endp = q.poses.back(); gc->reset(); if (first) { pc->reset(); valid = now(); } return true; } catch (const std::exception & e) { why = std::string("规划 ") + e.what(); } } return false; };
    auto fail = [&](const std::string & e) { why = e; fails++; tv = tw = 0; ready = -1; c->reset(); active = false; if (++follow < 2) { active = plan(true); nextc = ms; } if (!active) { if (recov >= 2) { wait = -2; } else { recov++; follow = 0; wait = ms + 2000; } } };
    active = plan(true); nextplan = ms + 1000; if (!active) { recov++; wait = ms + 2000; }
    while (ms - t0 < 90000) {
      const int64_t k = ms - t0; setTime();
      move(0.01); if (k % 100 == 0 && G.look(x, y)) dirty = true;
      if (k % 500 == 0 && dirty) { setTf(); global->updateMap(); dirty = false; }
      if (k % 200 == 0) { setTf(); local->updateMap(); }
      if (wait == -2) break;
      if (!active && wait > 0 && ms >= wait) { wait = -1; active = plan(true); nextc = ms; nextplan = ms + 1000; if (!active) { if (recov >= 2) break; recov++; wait = ms + 2000; } }
      if (active && ms >= nextplan) { nextplan = ms + 1000; if (!plan(false)) { c->reset(); active = false; if (recov >= 2) break; recov++; fails++; wait = ms + 2000; tv = tw = 0; } }
      if (ready >= 0 && ms >= ready) { tv = rv; tw = rw; ready = -1; }
      if (active && ms >= nextc) {
        setTf(); auto pose = P(x, y, a); pose.header.frame_id = "odom"; pose.header.stamp = now(); geometry_msgs::msg::Twist vel; vel.linear.x = std::abs(v) < 0.001 ? 0 : v; vel.angular.z = std::abs(w) < 0.001 ? 0 : w; auto e = endp.pose;
        if (gc->isGoalReached(pose.pose, e, vel)) { ok = true; break; }
        if (!pc->check(pose)) { fail("没有进展"); }
        else {
          auto s0 = std::chrono::steady_clock::now(); bool dead = false; std::string err; geometry_msgs::msg::TwistStamped r;
          try { r = c->computeVelocityCommands(pose, vel, gc.get()); valid = now(); } catch (const nav2_core::NoValidControl & q) { r = geometry_msgs::msg::TwistStamped(); err = q.what(); if ((now() - valid).seconds() > tol) dead = true; } catch (const std::exception & q) { err = q.what(); dead = true; }
          const double c1 = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - s0).count(); cmax = std::max(cmax, c1); csum += c1; cn++; if (c1 * slow > 50) over++;
          if (!err.empty()) why = err;
          if (dead) fail(err); else { rv = r.twist.linear.x; rw = r.twist.angular.z; const int64_t d = std::ceil(c1 * slow / 10.0) * 10; ready = ms + d; nextc = ms + std::max<int64_t>(50, d); }
        }
      }
      if (k % 50 == 30) { double cv = std::clamp(tv, -MV, MV), cw = std::clamp(tw, -MW, MW); sv = lim(sv, cv, AV, DV); sw = lim(sw, cw, AW, DW); jerk += std::abs(sw - lastw); lastw = sw; }
      v = sv; w = sw; x += v * 0.01 * std::cos(a + w * 0.005); y += v * 0.01 * std::sin(a + w * 0.005); a += w * 0.01; len += std::abs(v) * 0.01; turn += std::abs(w) * 0.01;
      if (k % 50 == 0) { const double ca = std::cos(a), sa = std::sin(a); double m1 = 9, m2 = 9; for (auto & f : fp) { double X = x + ca * f[0] - sa * f[1], Y = y + sa * f[0] + ca * f[1]; m1 = std::min<double>(m1, G.dist(X, Y)); for (auto & q : G.people) m2 = std::min(m2, std::hypot(X - q.x, Y - q.y) - q.r); } wall = std::min(wall, m1); near = std::min(near, m2); if (m1 <= 0.0 || m2 <= 0.0) hits++; if (trace && k % 100 == 0) { json row = {x, y, a, v, w}; for (auto & q : G.people) { row.push_back(q.x); row.push_back(q.y); } tr.push_back(row); if (getenv("TRACE_PLAN") && k % 500 == 0) { json pl = json::array(); auto q = p->createPlan(P(x, y, a), goal, [] { return false; }); for (size_t z = 0; z < q.poses.size(); z += 3) pl.push_back({q.poses[z].pose.position.x, q.poses[z].pose.position.y}); plans.push_back({k, pl}); } } }
      ms += 10;
    }
    json q; q["i"] = idx; q["kind"] = L["kind"]; q["floor"] = L["floor"]; q["ok"] = ok; q["t"] = (ms - t0) / 1000.0; q["len"] = len; q["ref"] = L["ref"]; q["hits"] = hits; q["wall"] = wall; q["person"] = near; q["err"] = std::hypot(x - goal.pose.position.x, y - goal.pose.position.y); q["turn"] = turn; q["jerk"] = jerk; q["fails"] = fails; q["ms"] = cn ? csum / cn : 0; q["msmax"] = cmax; q["over"] = over; q["n"] = cn; q["why"] = ok ? "" : why; if (trace) { q["trace"] = tr; q["plans"] = plans; } out.push_back(q); idx++;
  }
  std::ofstream(args[2]) << out.dump(); double T = 0, M = 0; int n = 0, h = 0; for (auto & q : out) { if (q["ok"]) { n++; T += q["t"].get<double>(); } if (q["hits"] > 0) h++; M += q["ms"].get<double>(); }
  std::cout << "RESULT 到 " << n << "/" << out.size() << "，平均 " << (n ? T / n : 0) << " s，碰到的 " << h << "，每次算 " << M / out.size() << " ms" << std::endl; std::cout.flush(); _exit(0);
}
