// 跟着人看的小仿真：轿厢里停着机器人，三维激光装在半人高，人有身子有两条腿（和 Gazebo 里的一样），走法照 elevator_passenger_node 写。
// 看 DoorwayMonitor::track 有没有认出被挡住的人、有没有认错。用法：sim 场数 [种子] [打印哪一场]
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
#include <algorithm>
#include "xju_elevator/doorway_monitor.hpp"
using namespace xju_elevator;
struct P { double x, y; bool out = false; };
static const double R = 0.18, KEEP = 0.12, SPEED = 0.8;
struct World {
  Pose2D robot; std::vector<P> people; double door = 1.0;
  double gap_robot(double px, double py) const { const double dx = px - robot.x, dy = py - robot.y, c = std::cos(robot.yaw), s = std::sin(robot.yaw), x = c * dx + s * dy, y = -s * dx + c * dy; return std::hypot(std::max({-0.1 - x, 0.0, x - 0.3}), std::max(std::fabs(y) - 0.2, 0.0)) - R; }
  static bool walkable(double x, double y) { const double in = 0.8 - R; if (x < in) return x > -in && std::fabs(y) < in; return x > 1.3 || std::fabs(y) < 0.27; }
  // 一条水平方向的线打到墙的距离
  double wall(double x, double y, double a) const {
    const double c = std::cos(a), s = std::sin(a); double best = 12;
    auto seg = [&](double x1, double y1, double x2, double y2) { const double ex = x2 - x1, ey = y2 - y1, d = c * ey - s * ex; if (std::fabs(d) < 1e-9) return; const double t = ((x1 - x) * ey - (y1 - y) * ex) / d, u = ((x1 - x) * s - (y1 - y) * c) / d; if (t > 0 && u >= 0 && u <= 1) best = std::min(best, t); };
    seg(-0.8, -0.8, -0.8, 0.8); seg(-0.8, 0.8, 0.8, 0.8); seg(-0.8, -0.8, 0.8, -0.8); seg(0.8, 0.8, 0.8, 0.45); seg(0.8, -0.8, 0.8, -0.45); seg(0.8, 0.45, 1.1, 0.45); seg(0.8, -0.45, 1.1, -0.45); seg(1.1, 0.45, 1.1, 4); seg(1.1, -0.45, 1.1, -4); seg(7, -4, 7, 4); seg(1.1, 4, 7, 4); seg(1.1, -4, 7, -4);
    if (door < 0.99) { const double h = 0.45 * (1 - door); seg(0.9, 0.45, 0.9, 0.45 - h); seg(0.9, -0.45, 0.9, -0.45 + h); }
    return best;
  }
  static double circle(double x, double y, double a, double cx, double cy, double r) { const double c = std::cos(a), s = std::sin(a), dx = cx - x, dy = cy - y, along = dx * c + dy * s, off = std::fabs(-dx * s + dy * c); if (along < 0 || off >= r) return 1e9; return along - std::sqrt(r * r - off * off); }
  sensor_msgs::msg::LaserScan scan(std::mt19937& g) const {
    std::normal_distribution<double> n(0, 0.01); const Pose2D l = compose(robot, {0.1, 0, 0}); sensor_msgs::msg::LaserScan s; s.angle_min = -M_PI; s.angle_increment = 2 * M_PI / 720; s.range_min = 0.2; s.range_max = 20; s.ranges.assign(720, NAN);
    for (int i = 0; i < 360; ++i) { const double b = -M_PI + 2 * M_PI * i / 360, a = l.yaw + b, w = wall(l.x, l.y, a); double best = 1e9;
      for (int k = 0; k < 16; ++k) { const double t = std::tan((-15 + 2 * k) * M_PI / 180); double r = w; 
        for (auto& p : people) { for (double side : {-0.1, 0.1}) { const double q = circle(l.x, l.y, a, p.x, p.y + side, 0.07); if (q < r && 0.68 + q * t < 0.8) r = q; } const double q = circle(l.x, l.y, a, p.x, p.y, R); if (q < r && 0.68 + q * t >= 0.8) r = q; }
        const double z = 0.68 + r * t; if (z > 0.1 && z < 1.2) best = std::min(best, r + n(g)); }
      if (best < 1e8 && best > 0.2) s.ranges[2 * i] = best; }
    return s; }
};
struct Walker { std::vector<Point2D> path; size_t k = 0; int side = 1; size_t who = 0; double start = 0;
  bool step(World& w, double dt) { // 走不动返回 false
    if (k >= path.size()) return true;
    P& p = w.people[who]; const auto target = path[k]; const double dx = target.x - p.x, dy = target.y - p.y, d = std::hypot(dx, dy), len = std::min(d, SPEED * dt);
    auto gap = [&](double x, double y) { double g = w.gap_robot(x, y); for (size_t i = 0; i < w.people.size(); ++i) if (i != who) g = std::min(g, std::hypot(x - w.people[i].x, y - w.people[i].y) - 2 * R + KEEP); return g; }; // 人和人可以挨着
    const double now = gap(p.x, p.y); auto ok = [&](double x, double y) { return World::walkable(x, y) && (gap(x, y) >= KEEP || gap(x, y) > now + 1e-4); };
    bool moved = false; const double h = std::atan2(dy, dx);
    if (d > 1e-6) { double nx = p.x + len * std::cos(h), ny = p.y + len * std::sin(h); if (ok(nx, ny)) moved = true; else { const int first = side; for (int s : {first, -first}) { for (double turn = 0.35; turn < 1.8 && !moved; turn += 0.35) { nx = p.x + len * std::cos(h + s * turn); ny = p.y + len * std::sin(h + s * turn); if (ok(nx, ny)) { side = s; moved = true; } } if (moved) break; } } if (moved) { p.x = nx; p.y = ny; } }
    const bool nearby = k + 1 < path.size() && d < 0.35 && gap(target.x, target.y) < KEEP; if (d - len < 1e-3 || nearby) ++k; return moved || k >= path.size(); }
};
int main(int argc, char** argv) {
  const int N = argc > 1 ? atoi(argv[1]) : 1000; const int seed0 = argc > 2 ? atoi(argv[2]) : 1; const int show = argc > 3 ? atoi(argv[3]) : -1;
  const std::vector<Pose2D> spots{{-0.25, -0.32, 0}, {-0.25, 0.32, 0}, {0.1, -0.32, 0}, {0.1, 0.32, 0}, {0.15, 0, 0}, {-0.25, 0, 0}, {-0.05, -0.2, 0}, {-0.05, 0.2, 0}, {0.15, -0.18, 0}, {0.15, 0.18, 0}, {-0.1, 0, 0}, {0.28, 0, 0}};
  ElevatorSize size; int blocked = 0, missed = 0, slow = 0; double delay = 0; int neg[5] = {0}, wrong[5] = {0}; int al_n = 0, al_miss = 0, far_n = 0, far_miss = 0; std::vector<int> far_bad; auto left_of = [](const P& p) { return std::hypot(std::max(0.0, 0.8 - p.x), std::max(0.0, std::fabs(p.y) - 0.25)); }; std::vector<int> bad;
  for (int n = 0; n < N; ++n) {
    if (show >= 0 && n != show) continue;
    std::mt19937 g(seed0 * 100000 + n); std::uniform_real_distribution<double> u(0, 1); auto U = [&](double a, double b) { return a + (b - a) * u(g); };
    World w; Pose2D s = spots[g() % 12]; const bool nearDoor = s.x > -0.06; w.robot = {s.x + U(-0.03, 0.12), s.y * U(0.75, 1.0) + U(-0.04, 0.04), nearDoor ? U(-0.15, 0.15) : U(-0.4, 0.4)};
    auto place = [&](P& p) { for (int t = 0; t < 300; ++t) { p.x = U(-0.6, 0.6); p.y = U(-0.6, 0.6); bool ok = World::walkable(p.x, p.y) && w.gap_robot(p.x, p.y) > 0.08; for (auto& q : w.people) ok = ok && std::hypot(p.x - q.x, p.y - q.y) > 0.42; if (ok) return true; } return false; };
    int type = g() % 4; const int others = g() % 4; Walker walker; P me;
    // 0 要出去；1 走到门口站着等下一站；2 从外面进来；3 谁也不动
    if (type == 2) { me = {1.9, U(0, 1) < 0.5 ? 0.9 : -0.9}; w.people.push_back(me); } else { if (!place(me)) continue; if (type < 2 && me.x > 0.3) { me.x = U(-0.6, 0.2); if (w.gap_robot(me.x, me.y) < 0.08) continue; } w.people.push_back(me); }
    for (int i = 0; i < others; ++i) { P q; if (place(q)) w.people.push_back(q); }
    if (type == 0) walker.path = {{0.75, U(-0.2, 0.2)}, {1.6, 0}, {2.3, 1.6}, {2.3, 3.0}};
    if (type == 1) walker.path = {{U(0.4, 0.58), U(-0.3, 0.3)}};
    if (type == 2) { P q; if (!place(q)) continue; walker.path = {{1.6, 0.1}, {0.7, 0.1}, {q.x, q.y}}; }
    walker.start = 2.0; DoorwayMonitor m(size, DoorwayMonitor::Params(), spots); double t = 0, still = 0, hit = -1, last_x = 0, last_y = 0, stopped = -1; const double T = 14; bool exited = false; bool in_way = w.robot.x > -0.1 && std::fabs(w.robot.y) < 0.25, near = w.robot.x > -0.1;
    World empty = w; empty.robot = {-50, 0, 0}; // 没有机器人的话，他出不出得去
    if (type == 0) { Walker x = walker; double q = 0; while (q < 6 && empty.people[0].x < 1.2) { x.step(empty, 0.05); q += 0.05; } if (empty.people[0].x < 1.2) continue; }
    bool alone = false; if (type == 0) { World one = w; one.people.resize(1); Walker x = walker; double q = 0; while (q < 6 && one.people[0].x < 1.2) { x.step(one, 0.05); q += 0.05; } alone = one.people[0].x < 1.2; } // 没有别人，也出不去
    w.door = 0; const double left0 = left_of(w.people[0]); double left_min = left0;
    while (t < T) { w.door = std::clamp((t - 0.5) / 1.4, 0.0, 1.0);
      for (int i = 0; i < 2; ++i) if (t >= walker.start && type != 3) walker.step(w, 0.05);
      t += 0.1; const P& p = w.people[0]; if (std::hypot(p.x - last_x, p.y - last_y) > 0.02) { last_x = p.x; last_y = p.y; stopped = t; } if (p.x > 0.95) exited = true; left_min = std::min(left_min, left_of(p));
      m.track(w.scan(g), {0.1, 0, 0}, w.robot, w.robot, t < 0.5, t); const double st = m.get_stuck_time(); const bool yes = near && ((in_way && st > 0.3) || st > 2.0); if (yes && hit < 0 && (type == 0 || t < 6.9)) hit = t;
      if (show >= 0) printf("%.1f 门%.1f 人 %.2f %.2f 被挡 %.1f %s\n", t, w.door, p.x, p.y, st, yes ? "让" : ""); }
    (void)still;
    if (type == 0 && !exited && near) { ++blocked; const double d = hit < 0 ? 99 : hit - stopped; const bool far = left0 - left_min >= 0.25; far_n += far; al_n += far && alone; if (far && alone && d > 8) ++al_miss; if (d > 8) { ++missed; if (far) { ++far_miss; if (alone) far_bad.push_back(n); } } else { delay += std::max(0.0, d); slow += d > 3.0; } }
    else if (near) { const int k = type == 1 ? (0) : type; 
      // 走到门口站着的：他自己再往外走，走得出去才算没有被挡住
      bool can = true; if (type == 1) { World w2 = w; Walker x; x.who = 0; x.path = {{0.8, 0.0}, {1.6, 0}}; double q = 0; while (q < 4 && w2.people[0].x < 1.2) { x.step(w2, 0.05); q += 0.05; } can = w2.people[0].x >= 1.2; }
      const int c = type == 0 ? 1 : type == 1 ? (can ? 0 : 4) : type; (void)k; ++neg[c]; if (hit >= 0) { ++wrong[c]; if (c != 4 && show < 0) bad.push_back(-n - 1); } }
  }
  printf("真的被挡住 %d：没认出 %d (%.1f%%)，3 s 以上才认出 %d，平均停住后 %.2f s\n", blocked, missed, 100.0 * missed / std::max(1, blocked), slow, delay / std::max(1, blocked - missed));
  printf("其中往门口走近了 25 cm 以上的 %d：没认出 %d (%.1f%%)；其中没有别人也出不去的 %d：没认出 %d (%.1f%%)，看看", far_n, far_miss, 100.0 * far_miss / std::max(1, far_n), al_n, al_miss, 100.0 * al_miss / std::max(1, al_n)); for (size_t i = 0; i < far_bad.size() && i < 25; ++i) printf(" %d", far_bad[i]); printf("\n");
  const char* name[5] = {"走到门口站着，出得去", "自己走出去了", "从外面进来", "谁也不动", "走到门口站着，出不去"}; for (int i = 0; i < 5; ++i) printf("%s %d：说被挡住 %d (%.1f%%)\n", name[i], neg[i], wrong[i], 100.0 * wrong[i] / std::max(1, neg[i]));
  printf("看看"); int c = 0; for (int b : bad) if (c++ < 40) printf(" %d", b); printf("\n");
}
