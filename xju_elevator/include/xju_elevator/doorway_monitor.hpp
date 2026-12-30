#pragma once

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <limits>
#include <vector>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "xju_elevator/geometry_2d.hpp"
#include "xju_elevator/people_tracker.hpp"

namespace xju_elevator
{
/*
    电梯的尺寸，单位 m
    ---电梯坐标系：原点是轿厢中心，x 轴朝门外，y 轴朝左。各层共用一套尺寸
*/
struct ElevatorSize
{
    double cabin_length = 1.6; // 进深
    double cabin_width = 1.6;
    double door_width = 0.9;
    double door_inner = 0.12; // 门所在的平面往里、往外各多厚算“门”，外面要包括厅门和门套
    double door_outer = 0.35;
    double cabin_door = 0.06; // 门所在的平面往外多远是关着的轿门、厅门
    double hall_door = 0.15;
    double wall_margin = 0.12;  // 离墙、门套多近算墙，要比定位误差大
    double lobby_depth = 1.5;   // 门外多远算门口
    double lobby_margin = 0.2;  // 门口比门宽多少
    double robot_radius = 0.30; // 机器人的半径，这个范围里的点当作自己身上的
    double robot_width = 0.4;   // 车宽
    double path_margin = 0.10;  // 过门时两边各要留多少
    double exit_depth = 0.8;    // 出门以后要空出多深
    double spot_radius = 0.42;  // 停车位周围多大范围里不能有人，车在里面能原地掉头
    double body_center = 0.10;  // 车身中心在 base_link 前面多远
    double body_radius = 0.36;  // 倒着进不用在里面掉头，车身中心周围这么大范围里没有人就行

    double get_door_x() const
    {
        return cabin_length / 2.0;
    }

    // 整个机器人都在轿厢里，margin 是离轿厢壁的距离
    bool is_inside(const Pose2D& pose, double margin) const
    {
        return std::fabs(pose.x) < cabin_length / 2.0 - margin && std::fabs(pose.y) < cabin_width / 2.0 - margin;
    }

    // 在轿厢里，而且整个车身都过了门口，门关上也碰不到。车头朝着门时，base_link 要再往里一些才算
    bool is_clear_of_door(const Pose2D& pose) const
    {
        const double front = robot_radius * std::cos(pose.yaw);
        const double rear = (2.0 * body_center - robot_radius) * std::cos(pose.yaw);
        const double side = robot_width / 2.0 * std::fabs(std::sin(pose.yaw));
        return is_inside(pose, 0.0) && pose.x + std::max(front, rear) + side < get_door_x() - path_margin / 2.0;
    }
};

enum class DoorState
{
    UNKNOWN,
    CLOSED,
    OPEN
};

// 轿厢里一个停车位的情况
enum class SpotState
{
    UNSEEN, // 看不到
    FREE,
    TAKEN // 有人，或者去那里的路上有人
};

/*
    用激光看门、看人、看路
    ---门：激光能穿过门洞就是开着，在门的位置打到一个够宽的平面就是关着。有人站在门中间不会当成门
       被人挡住的、离门近时斜着打到门套侧面的方向看不清，不算；看得清的太少就保持原来的判断，
       一直看不清（比如转过去按按钮了）就算不知道，这期间门可能已经关了又开了
    ---人：轿厢里和门口除了墙以外的激光点。激光分不出人和东西，所以不动的也当作人
       从里面往外走的、走到一半过不来的，由 PeopleTracker 跟着看
    ---位置：轿厢里有几个可以停车的地方，还有按钮面板前面，哪些空着、哪些有人、哪些看不到
    ---路：进电梯、出电梯的通道上有没有障碍。门的正中间站着人，就看能不能从旁边过；直着走不通，就看拐一下行不行
    ---可以同时用几个传感器看：背对着门的时候，前面的激光看不到门，要靠后面的相机和三维激光
*/
class DoorwayMonitor
{
public:
    // 一个传感器看到的。laser 是它在电梯坐标系里的位姿
    struct View
    {
        const sensor_msgs::msg::LaserScan* scan = nullptr;
        Pose2D laser;
    };

    struct Params
    {
        double min_seen = 0.35;      // 门洞至少有这么多看得清，才判断门
        double open_ratio = 0.5;     // 看得清的方向里，这么多能穿过去，是开着
        double closed_ratio = 0.8;   // 这么多被门挡住，是关着
        double door_flatness = 0.06; // 门是平的，打在门上的点前后差不到这么多 m
        double door_span = 0.45;     // 而且左右至少有这么宽 m
        double door_memory = 3.0;    // 这么久没有看清门，就算不知道 s
        double compare_period = 0.4; // 隔多久比较一次有没有动 s
        double move_distance = 0.10; // 中心移动超过它，是在动 m
        int move_count = 4;          // 点数变化超过它，而且
        double move_ratio = 0.35;    // 超过这个比例，也是在动
        int min_points = 3;          // 少于它当作没有人
        double spot_seen = 0.6;      // 停车位的范围里至少有这么多看得到，才敢说是空的
        double front_gain = 0.3;     // 离门近这么多，才值得往门口挪 m
        double own_distance = 0.10;  // 自己挪了这么远，或者 m
        double own_angle = 0.12;     // 转了这么多，就是自己在动 rad
        double person_half = 0.17;   // 人有多宽的一半 m
        double person_gap = 0.10;    // 从机器人旁边过，至少要隔这么远 m
        double person_depth = 0.10;  // 激光照到的那一面，离身子的中心多远 m
        double person_size = 0.30;   // 离他这么近的，是他自己的另一段 m
        double cart_half = 0.28;     // 推着车、坐轮椅的，有多宽的一半 m
        double cart_time = 4.0;      // 人过得去、车过不去的，多等这么久才算被挡住 s
    };

    DoorwayMonitor() = default;

    // panel 是按轿厢里的按钮时停在哪里
    DoorwayMonitor(const ElevatorSize& size, const Params& params, const std::vector<Pose2D>& spots,
                   const Pose2D& panel = Pose2D()):
        size(size),
        params(params),
        spots(spots),
        spot_states(spots.size(), SpotState::UNSEEN),
        panel(panel)
    {
        PeopleTracker::Params tracking;
        tracking.door_x = size.get_door_x();
        tracking.door_inner = size.door_inner;
        tracking.min_points = params.min_points;
        tracker = PeopleTracker(tracking);
    }

    // 换了楼层、换了位置以后重新开始判断
    void reset()
    {
        door = DoorState::UNKNOWN;
        everyone.reset();
        inside_only.reset();
        tracker.reset();
        parked = false;
        std::fill(spot_states.begin(), spot_states.end(), SpotState::UNSEEN);
        panel_state = SpotState::UNSEEN;
    }

    // 定位刚刚修正过，或者自己在走，看到的东西都会挪一点，不是有人在动
    void rebase()
    {
        everyone.rebase();
        inside_only.rebase();
    }

    // laser 和 robot 是电梯坐标系里的位姿，time 是秒
    void update(const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser, const Pose2D& robot, double time)
    {
        update({{&scan, laser}}, robot, time);
    }

    // 几个传感器一起看。backward 是准备倒着进，在里面不用掉头，停车位旁边要空出的地方小一些
    void update(const std::vector<View>& views, const Pose2D& robot, double time, bool backward = false)
    {
        const double door_x = size.get_door_x();
        const double half_door = size.door_width / 2.0 - 0.05;
        const int bins = std::max(1, static_cast<int>(std::lround(size.door_width / 0.1)));
        std::vector<char> through(bins, 0);
        std::vector<Point2D> blocked(bins); // 打在门的位置的点，x 是 0 就是没有
        std::vector<Point2D> points;
        // 从门扇之间能看穿的范围
        const double leaf_x = door_x + (size.cabin_door + size.hall_door) / 2.0;
        double open_min = size.door_width;
        double open_max = -size.door_width;
        if (views.size() != view_count)
        {
            view_count = views.size();
            rebase(); // 多了、少了一个传感器，点数会变，不是有人在动
        }

        for (const View& view : views)
        {
            const sensor_msgs::msg::LaserScan& scan = *view.scan;
            const Pose2D& laser = view.laser;
            const bool inside = laser.x < door_x;
            for (size_t i = 0; i < scan.ranges.size(); ++i)
            {
                const double range = scan.ranges[i];
                const bool valid = std::isfinite(range) && range >= scan.range_min && range <= scan.range_max;
                const bool no_return = !valid && range > scan.range_min;
                const double angle = laser.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
                const double dx = std::cos(angle);
                const double dy = std::sin(angle);
                const Point2D point{laser.x + range * dx, laser.y + range * dy};

                // 这条射线经过门洞的话，看它是穿过去了还是被门挡住了
                const double distance = std::fabs(dx) > 1e-3 ? (door_x - laser.x) / dx : -1.0;
                const double cross_y = laser.y + distance * dy;
                if (distance > 0.05 && std::fabs(cross_y) < half_door)
                {
                    const int bin = get_bin(cross_y, bins);
                    if (valid && point.x > door_x - size.door_inner && point.x < door_x + size.door_outer)
                    {
                        if (std::fabs(point.y) < size.door_width / 2.0 - 0.08)
                        {
                            blocked[bin] = point;
                        }
                    }
                    else if (no_return || (valid && (inside ? point.x >= door_x + size.door_outer
                                                            : point.x <= door_x - size.door_inner)))
                    {
                        through[bin] = 1;
                        const double leaf_y = laser.y + (leaf_x - laser.x) / dx * dy;
                        open_min = std::min(open_min, leaf_y);
                        open_max = std::max(open_max, leaf_y);
                    }
                }
                if (valid && is_people_area(point) &&
                    std::hypot(point.x - robot.x, point.y - robot.y) > size.robot_radius)
                {
                    points.push_back(point);
                }
            }
        }

        if (time - door_time > params.door_memory)
        {
            door = DoorState::UNKNOWN;
        }
        if (update_door(through, blocked))
        {
            door_time = time;
        }
        // 关着的门不是人。开到一半的门扇也不是：在门的平面上，而且比能看穿的范围更靠边
        points.erase(std::remove_if(points.begin(), points.end(),
                                    [&](const Point2D& p)
                                    {
                                        if (door == DoorState::CLOSED)
                                        {
                                            return p.x > door_x - size.door_inner && p.x < door_x + size.door_outer;
                                        }
                                        return p.x > door_x + size.cabin_door - params.door_flatness &&
                                               p.x < door_x + size.hall_door + params.door_flatness &&
                                               (p.y < open_min + 0.03 || p.y > open_max - 0.03);
                                    }),
                     points.end());

        std::vector<Point2D> cabin_points;
        std::copy_if(points.begin(), points.end(), std::back_inserter(cabin_points),
                     [&](const Point2D& p) { return p.x < door_x - size.door_inner; });
        everyone.update(points, time, params);
        inside_only.update(cabin_points, time, params);
        doorway_busy = std::count_if(points.begin(), points.end(), [&](const Point2D& p)
                                     { return p.x > door_x && p.x < door_x + size.door_outer + size.wall_margin; }) >=
                       params.min_points;
        const std::vector<Point2D> gaps = find_gaps(points, get_half_path());
        const Point2D here{robot.x, robot.y};
        // straight 是倒着进去就停在那里，不用再转身
        const auto judge = [&](const Pose2D& place, bool straight)
        {
            const Point2D spot{place.x, place.y};
            // 已经停在这里了，不用再看
            const bool parked = std::hypot(robot.x - spot.x, robot.y - spot.y) < 0.2;
            const Point2D center = get_center(place, straight);
            const double radius = straight ? size.body_radius : size.spot_radius;
            if (!is_empty(cabin_points, center, radius) ||
                !(robot.x < door_x ? is_reachable(points, here, spot, get_half_path(), 3)
                                   : can_pass(points, gaps, spot, get_half_path(), 3)))
            {
                return SpotState::TAKEN;
            }
            return parked || get_seen_ratio(views, center, radius) >= params.spot_seen ? SpotState::FREE
                                                                                       : SpotState::UNSEEN;
        };
        std::transform(spots.begin(), spots.end(), spot_states.begin(),
                       [&](const Pose2D& spot) { return judge(spot, backward); });
        panel_state = judge(panel, backward && is_facing_out(panel));
        // 出去的路只有一条，拐弯的地方试得细一些
        exit_clear = can_pass(points, gaps, here, get_half_path(), 6);
        exit_tight = exit_clear || can_pass(points, find_gaps(points, get_tight_path()), here, get_tight_path(), 6);
        last = {std::move(points), std::move(cabin_points), here, robot.x < door_x, backward};
    }

    // 停靠时跟着轿厢里的人，看有没有想出去的。scan 最好四周都看得到，人多半站在机器人旁边和身后
    // mount 是激光装在车上的哪里，odom 是里程计给的位姿，riding 是电梯在走
    // 走的时候、自己在动的时候一直重新开始，这期间挪了位置不算。自己动没动只看里程计，站着的时候也按刚停下时的位姿算：
    // 定位自己会漂几厘米，按它算，站着的人看起来也在动
    void track(const sensor_msgs::msg::LaserScan& scan, const Pose2D& mount, const Pose2D& robot, const Pose2D& odom,
               bool riding, double time)
    {
        const Pose2D step = relative_to(parked_odom, odom);
        const bool restart = riding || !parked || std::hypot(step.x, step.y) > params.own_distance ||
                             std::fabs(step.yaw) > params.own_angle;
        if (restart)
        {
            parked = true;
            parked_pose = robot;
            parked_odom = odom;
        }
        const Pose2D here = compose(parked_pose, relative_to(parked_odom, odom));
        const Pose2D laser = compose(here, mount);
        tracked_pose = here;
        tracked_laser = laser;
        std::vector<Point2D> points;
        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const double range = scan.ranges[i];
            if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max)
            {
                continue;
            }
            const double angle = laser.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            const Point2D point{laser.x + range * std::cos(angle), laser.y + range * std::sin(angle)};
            if (is_people_area(point) && std::hypot(point.x - here.x, point.y - here.y) > size.robot_radius)
            {
                points.push_back(point);
            }
        }
        tracker.update(points, time);
        if (restart)
        {
            tracker.restart();
        }
    }

    // 某个要去的位置有没有站着人或放着东西：radius 以内有好几个激光点就算。墙和机器人自己身上的点不算
    bool is_place_taken(const sensor_msgs::msg::LaserScan& scan, const Pose2D& laser, const Pose2D& robot,
                        const Pose2D& place, double radius) const
    {
        if (std::hypot(robot.x - place.x, robot.y - place.y) < size.robot_radius)
        {
            return false; // 自己已经站在那里了
        }
        int count = 0;
        for (size_t i = 0; i < scan.ranges.size(); ++i)
        {
            const double range = scan.ranges[i];
            if (!std::isfinite(range) || range < scan.range_min || range > scan.range_max)
            {
                continue;
            }
            const double angle = laser.yaw + scan.angle_min + static_cast<double>(i) * scan.angle_increment;
            const Point2D point{laser.x + range * std::cos(angle), laser.y + range * std::sin(angle)};
            count += std::hypot(point.x - place.x, point.y - place.y) < radius &&
                     std::hypot(point.x - robot.x, point.y - robot.y) > size.robot_radius && !is_wall_area(point);
        }
        return count >= params.min_points;
    }

    bool is_place_taken(const std::vector<View>& views, const Pose2D& robot, const Pose2D& place, double radius) const
    {
        return std::any_of(views.begin(), views.end(), [&](const View& view)
                           { return is_place_taken(*view.scan, view.laser, robot, place, radius); });
    }

    DoorState get_door() const
    {
        return door;
    }

    bool is_people_present() const
    {
        return everyone.count >= params.min_points;
    }

    bool is_people_moving() const
    {
        return everyone.moving;
    }

    // 只看轿厢里，门口和门外的不算
    bool is_cabin_moving() const
    {
        return inside_only.moving;
    }

    // 门中间有人
    bool is_doorway_busy() const
    {
        return doorway_busy;
    }

    // 轿厢里除了自己还有没有人，按 track() 看到的
    bool is_anyone_inside() const
    {
        return tracker.is_anyone_inside();
    }

    // 轿厢里有人想出去，被自己挡住多久了 s，没有就是 0。推着车的要宽一些，但是看不出来有没有推车，所以多等一会儿才算
    double get_stuck_time() const
    {
        const auto get_time = [this](double half_width)
        { return tracker.get_stuck_time([&](const Point2D& person) { return can_leave(person, half_width); }); };
        return std::max(get_time(params.person_half), get_time(params.cart_half) - params.cart_time);
    }

    // 第一个空着的停车位，没有返回 -1
    int get_free_spot() const
    {
        const auto it = std::find(spot_states.begin(), spot_states.end(), SpotState::FREE);
        return it == spot_states.end() ? -1 : static_cast<int>(it - spot_states.begin());
    }

    // 离 robot 最近的，而且比它靠近门的空位置，没有返回 -1
    int get_front_spot(const Pose2D& robot) const
    {
        int best = -1;
        double shortest = 1e9;
        for (size_t i = 0; i < spots.size(); ++i)
        {
            const double distance = std::hypot(spots[i].x - robot.x, spots[i].y - robot.y);
            if (spot_states[i] == SpotState::FREE && spots[i].x > robot.x + params.front_gain && distance < shortest)
            {
                best = static_cast<int>(i);
                shortest = distance;
            }
        }
        return best;
    }

    SpotState get_spot(int index) const
    {
        return index >= 0 && index < static_cast<int>(spot_states.size()) ? spot_states[index] : SpotState::UNSEEN;
    }

    // 已经在往里走了，要去的停车位是不是真的没有了。有人站得近时，定位差几厘米，就会一会儿算占着、一会儿算空着，
    // 为这个退出来不值得。所以余量只留一半再看一遍，还不行才算
    bool is_spot_lost(int index) const
    {
        return get_spot(index) == SpotState::TAKEN && is_lost(spots[index], last.backward);
    }

    // 按钮面板前面空不空，去不去得了
    SpotState get_panel() const
    {
        return panel_state;
    }

    // 正在往面板前面走，那里是不是真的没有位置了
    bool is_panel_lost() const
    {
        return panel_state == SpotState::TAKEN && is_lost(panel, last.backward && is_facing_out(panel));
    }

    // 第一个空着的或者看不到的，没有返回 -1。和 get_free_spot 不一样，就是有更好的位置还没有看到
    int get_possible_spot() const
    {
        const auto it =
            std::find_if(spot_states.begin(), spot_states.end(), [](SpotState s) { return s != SpotState::TAKEN; });
        return it == spot_states.end() ? -1 : static_cast<int>(it - spot_states.begin());
    }

    bool is_exit_clear() const
    {
        return exit_clear;
    }

    // 两边只留一半的余量，出不出得去
    bool is_exit_tight() const
    {
        return exit_tight;
    }

private:
    // 停在这里时差不多朝着门，倒着进去就不用转身
    static bool is_facing_out(const Pose2D& place)
    {
        return std::fabs(place.yaw) < 0.6;
    }

    // 停在这里时要空出一个圆，它的圆心。要转身的以 base_link 为圆心，不用转的以车身中心为圆心
    Point2D get_center(const Pose2D& place, bool straight) const
    {
        return {place.x + (straight ? size.body_center : 0.0), place.y};
    }

    // 余量只留一半，还是停不下或者过不去
    bool is_lost(const Pose2D& place, bool straight) const
    {
        const Point2D spot{place.x, place.y};
        const double radius = (straight ? size.body_radius : size.spot_radius) - size.path_margin / 2.0;
        const double path = get_tight_path();
        return !is_empty(last.cabin_points, get_center(place, straight), radius) ||
               !(last.inside ? is_reachable(last.points, last.robot, spot, path, 6)
                             : can_pass(last.points, find_gaps(last.points, path), spot, path, 6));
    }

    // 门洞从右到左分成几份，y 在第几份
    int get_bin(double y, int bins) const
    {
        return std::clamp(static_cast<int>((y + size.door_width / 2.0) / size.door_width * bins), 0, bins - 1);
    }

    // 紧挨着轿厢壁、厅门那面墙的地方，激光点多半是墙
    bool is_wall_area(const Point2D& point) const
    {
        if (point.x < size.get_door_x() - size.door_inner)
        {
            return std::fabs(point.x) > size.cabin_length / 2.0 - size.wall_margin ||
                   std::fabs(point.y) > size.cabin_width / 2.0 - size.wall_margin;
        }
        return point.x < size.get_door_x() + size.door_outer + size.wall_margin;
    }

    // 轿厢里、门槛上、门外的门口，墙和门套不算
    bool is_people_area(const Point2D& point) const
    {
        const double door_x = size.get_door_x();
        if (point.x < door_x - size.door_inner)
        {
            return !is_wall_area(point);
        }
        if (point.x < door_x + size.door_outer + size.wall_margin)
        {
            return std::fabs(point.y) < size.door_width / 2.0 - size.wall_margin;
        }
        return point.x < door_x + size.lobby_depth && std::fabs(point.y) < size.door_width / 2.0 + size.lobby_margin;
    }

    // 看不清返回 false
    bool update_door(const std::vector<char>& through, const std::vector<Point2D>& blocked)
    {
        const int bins = static_cast<int>(through.size());
        std::vector<Point2D> hits;
        int through_count = 0;
        for (int i = 0; i < bins; ++i)
        {
            if (blocked[i].x > 0.0)
            {
                hits.push_back(blocked[i]);
            }
            else
            {
                through_count += through[i];
            }
        }
        const int seen = through_count + static_cast<int>(hits.size());
        if (seen < params.min_seen * bins)
        {
            return false;
        }
        if (through_count >= params.open_ratio * seen)
        {
            door = DoorState::OPEN;
            return true;
        }
        std::nth_element(hits.begin(), hits.begin() + hits.size() / 2, hits.end(),
                         [](const Point2D& a, const Point2D& b) { return a.x < b.x; });
        const double middle = hits[hits.size() / 2].x;
        int flat = 0;
        double y_min = size.door_width;
        double y_max = -size.door_width;
        for (const auto& hit : hits)
        {
            if (std::fabs(hit.x - middle) < params.door_flatness)
            {
                ++flat;
                y_min = std::min(y_min, hit.y);
                y_max = std::max(y_max, hit.y);
            }
        }
        // 人挨着门站，挡在车前面时，看到的也是平的一片，但是没有门那么宽
        if (flat >= params.closed_ratio * seen && flat >= params.min_seen * bins && y_max - y_min > params.door_span)
        {
            door = DoorState::CLOSED;
            return true;
        }
        return false;
    }

    /*
        一块区域里有没有人、有没有在动：隔一会儿比较一次激光点的个数和中心
    */
    struct People
    {
        int count = 0;
        bool moving = false;

        void reset()
        {
            has_reference = false;
            moving = false;
        }

        // 位姿刚刚修正过，所有的点都跟着挪了，下一次只更新中心，不比较
        void rebase()
        {
            rebasing = true;
        }

        void update(const std::vector<Point2D>& points, double time, const Params& params)
        {
            count = static_cast<int>(points.size());
            Point2D center;
            for (const auto& point : points)
            {
                center.x += point.x / count;
                center.y += point.y / count;
            }
            if (!has_reference)
            {
                // 刚开始观察，先当作在动，宁可多等一会儿
                has_reference = true;
                moving = true;
            }
            else if (rebasing)
            {
                rebasing = false;
            }
            else if (time - reference_time < params.compare_period)
            {
                return;
            }
            else
            {
                const bool present = count >= params.min_points;
                const bool was_present = reference_count >= params.min_points;
                const double limit =
                    std::max<double>(params.move_count, params.move_ratio * std::max(count, reference_count));
                moving =
                    present != was_present ||
                    (present && (std::abs(count - reference_count) > limit ||
                                 std::hypot(center.x - reference.x, center.y - reference.y) > params.move_distance));
            }
            reference_time = time;
            reference_count = count;
            reference = center;
        }

    private:
        bool has_reference = false;
        bool rebasing = false;
        double reference_time = 0.0;
        int reference_count = 0;
        Point2D reference;
    };

    // 停车位的范围里，有多少地方是看得到的，哪个传感器看到都行
    double get_seen_ratio(const std::vector<View>& views, const Point2D& center, double radius) const
    {
        int seen = 0;
        int total = 0;
        for (int i = 0; i <= 16; ++i)
        {
            // 中心一个，两圈各 8 个
            const double distance = i == 0 ? 0.0 : (i <= 8 ? 0.2 : radius - 0.05);
            const double direction = i * M_PI / 4.0;
            const Point2D point{center.x + distance * std::cos(direction), center.y + distance * std::sin(direction)};
            if (std::fabs(point.x) > size.cabin_length / 2.0 - 0.05 ||
                std::fabs(point.y) > size.cabin_width / 2.0 - 0.05)
            {
                continue; // 在墙里
            }
            ++total;
            seen += std::any_of(views.begin(), views.end(), [&](const View& view) { return is_seen(view, point); });
        }
        return total > 0 ? static_cast<double>(seen) / total : 0.0;
    }

    // 能不能看到这一点
    static bool is_seen(const View& view, const Point2D& point)
    {
        const sensor_msgs::msg::LaserScan& scan = *view.scan;
        const double distance = std::hypot(point.x - view.laser.x, point.y - view.laser.y);
        const double angle =
            normalize_angle(std::atan2(point.y - view.laser.y, point.x - view.laser.x) - view.laser.yaw);
        // 没有打到东西也算看得到，nan 是不知道。三维激光切出来的比较稀，有的方向空着，就看旁边一条
        const auto index = std::lround((angle - scan.angle_min) / scan.angle_increment);
        for (const long i : {index, index - 1, index + 1})
        {
            if (i >= 0 && i < static_cast<long>(scan.ranges.size()) && !std::isnan(scan.ranges[i]))
            {
                return scan.ranges[i] > distance - 0.05;
            }
        }
        return false;
    }

    // 想出去的人是不是走得出去，不是被自己挡住的。person 是激光照到的那一面，half_width 是他有多宽的一半
    // ---自己在的时候就走得出去；或者自己不在也走不出去，那是被别人挡住的，让了也没有用
    bool can_leave(const Point2D& person, double half_width) const
    {
        const double away = std::hypot(person.x - tracked_laser.x, person.y - tracked_laser.y);
        const double push = away > 1e-6 ? params.person_depth / away : 0.0;
        const Point2D center{person.x + push * (person.x - tracked_laser.x),
                             person.y + push * (person.y - tracked_laser.y)};
        std::vector<Point2D> others;
        for (const Point2D& other : tracker.get_positions())
        {
            if (std::hypot(other.x - person.x, other.y - person.y) > params.person_size)
            {
                others.push_back(other);
            }
        }
        return find_way_out(center, others, half_width, true) || !find_way_out(center, others, half_width, false);
    }

    // 从轿厢里的一个地方走不走得到门口。画成格子往外找，离墙、门框、别人和机器人都要够远
    bool find_way_out(const Point2D& from, const std::vector<Point2D>& others, double half_width, bool with_robot) const
    {
        constexpr double CELL = 0.05;
        const double door_x = size.get_door_x();
        const int half = static_cast<int>(std::lround(size.cabin_width / 2.0 / CELL));
        const int cols = 2 * half + 1;
        const int rows = static_cast<int>(std::lround(size.cabin_length / CELL)) + 1;
        const auto get_point = [&](int cell)
        { return Point2D{door_x - size.cabin_length + cell / cols * CELL, (cell % cols - half) * CELL}; };
        // 离机器人的车身多远
        const auto get_distance = [&](const Point2D& point)
        {
            const Pose2D local = relative_to(tracked_pose, {point.x, point.y, 0.0});
            return std::hypot(std::max({2.0 * size.body_center - size.robot_radius - local.x, 0.0,
                                        local.x - size.robot_radius}),
                              std::max(std::fabs(local.y) - size.robot_width / 2.0, 0.0));
        };
        // 他已经站得更近了，就按现在这么近算
        const double gap = std::clamp(get_distance(from) - half_width, 0.0, params.person_gap);
        const auto is_free = [&](const Point2D& point)
        {
            const bool in_cabin = std::min(point.x + door_x, door_x - point.x) > half_width &&
                                  size.cabin_width / 2.0 - std::fabs(point.y) > half_width;
            const bool in_door =
                point.x > door_x - half_width - CELL && size.door_width / 2.0 - std::fabs(point.y) > half_width;
            return (in_cabin || in_door) && (!with_robot || get_distance(point) > half_width + gap) &&
                   std::none_of(others.begin(), others.end(), [&](const Point2D& other)
                                { return std::hypot(other.x - point.x, other.y - point.y) < half_width + 0.05; });
        };
        // 他可能已经贴着机器人了，从旁边最近的一格算起
        std::vector<int> cells;
        double nearest = params.person_size;
        for (int cell = 0; cell < rows * cols; ++cell)
        {
            const Point2D point = get_point(cell);
            const double distance = std::hypot(point.x - from.x, point.y - from.y);
            if (distance < nearest && is_free(point))
            {
                nearest = distance;
                cells.assign(1, cell);
            }
        }
        std::vector<char> seen(static_cast<size_t>(rows) * cols, 0);
        for (size_t i = 0; i < cells.size(); ++i)
        {
            const int cell = cells[i];
            if (cell / cols == rows - 1)
            {
                return true;
            }
            for (const int next : {cell + cols, cell - cols, cell % cols > 0 ? cell - 1 : cell,
                                   cell % cols < cols - 1 ? cell + 1 : cell})
            {
                if (next >= 0 && !seen[next] && is_free(get_point(next)))
                {
                    seen[next] = 1;
                    cells.push_back(next);
                }
            }
        }
        return false;
    }

    static bool is_empty(const std::vector<Point2D>& points, const Point2D& center, double radius)
    {
        return std::none_of(points.begin(), points.end(),
                            [&](const Point2D& p) { return std::hypot(p.x - center.x, p.y - center.y) < radius; });
    }

    // 从门的哪些位置能过去：正中间，或者往旁边让一点
    std::vector<Point2D> find_gaps(const std::vector<Point2D>& points, double half_path) const
    {
        const double door_x = size.get_door_x();
        const double side = std::max(0.0, size.door_width / 2.0 - half_path);
        std::vector<Point2D> gaps;
        for (const double y : {0.0, 0.5 * side, -0.5 * side, side, -side})
        {
            if (is_clear(points, {door_x + size.exit_depth, 0.5 * y}, {door_x, y}, half_path))
            {
                gaps.push_back({door_x, y});
            }
        }
        return gaps;
    }

    // 轿厢里的一个位置和门外之间，能不能走通
    bool can_pass(const std::vector<Point2D>& points, const std::vector<Point2D>& gaps, const Point2D& inner,
                  double half_path, int turns) const
    {
        return std::any_of(gaps.begin(), gaps.end(),
                           [&](const Point2D& gap) { return is_reachable(points, gap, inner, half_path, turns); });
    }

    // 直着走，或者中间拐一下，能不能走通。half_path 是路的一半有多宽，拐弯的地方左右各试 turns 个
    bool is_reachable(const std::vector<Point2D>& points, const Point2D& a, const Point2D& b, double half_path,
                      int turns) const
    {
        if (is_clear(points, a, b, half_path))
        {
            return true;
        }
        const double x = size.cabin_length / 2.0 - size.spot_radius;
        const double y = size.cabin_width / 2.0 - size.spot_radius;
        for (int i = 0; i < 3; ++i)
        {
            for (int j = -turns; j <= turns; ++j)
            {
                const Point2D turn{x - 0.2 * i, y * j / turns};
                if (is_clear(points, a, turn, half_path) && is_clear(points, turn, b, half_path))
                {
                    return true;
                }
            }
        }
        return false;
    }

    double get_half_path() const
    {
        return size.robot_width / 2.0 + size.path_margin;
    }

    // 余量只留一半
    double get_tight_path() const
    {
        return (size.robot_width + size.path_margin) / 2.0;
    }

    // 线段两侧 half_width 以内没有点
    static bool is_clear(const std::vector<Point2D>& points, const Point2D& a, const Point2D& b, double half_width)
    {
        const double vx = b.x - a.x;
        const double vy = b.y - a.y;
        const double length2 = std::max(vx * vx + vy * vy, 1e-9);
        for (const auto& point : points)
        {
            const double u = std::clamp(((point.x - a.x) * vx + (point.y - a.y) * vy) / length2, 0.0, 1.0);
            if (std::hypot(point.x - a.x - u * vx, point.y - a.y - u * vy) < half_width)
            {
                return false;
            }
        }
        return true;
    }

    ElevatorSize size;
    Params params;
    std::vector<Pose2D> spots; // 轿厢里可以停车的地方，按喜好排
    std::vector<SpotState> spot_states;
    Pose2D panel; // 按钮面板前面
    SpotState panel_state = SpotState::UNSEEN;
    DoorState door = DoorState::UNKNOWN;
    double door_time = -1e9; // 上次看清门是什么时候
    size_t view_count = 1;   // 上一次用了几个传感器
    People everyone;         // 轿厢里和门口
    People inside_only;      // 只看轿厢里
    PeopleTracker tracker;
    bool parked = false;
    Pose2D parked_pose;   // 自己停在哪里
    Pose2D parked_odom;   // 那时候里程计的位姿
    Pose2D tracked_pose;  // 看人的时候自己在哪里
    Pose2D tracked_laser; // 那时候激光在哪里
    bool doorway_busy = false;
    bool exit_clear = false;
    bool exit_tight = false;

    // 最近一次看到的
    struct Look
    {
        std::vector<Point2D> points;       // 轿厢里、门口、门外的人和东西
        std::vector<Point2D> cabin_points; // 其中轿厢里的
        Point2D robot;
        bool inside = false; // 自己在轿厢里
        bool backward = false;
    } last;
};
} // namespace xju_elevator
