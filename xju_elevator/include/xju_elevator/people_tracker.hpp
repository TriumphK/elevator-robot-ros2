#pragma once

#include <algorithm>
#include <cstdio>
#include <string>
#include <cmath>
#include <functional>
#include <vector>

#include "xju_elevator/geometry_2d.hpp"

namespace xju_elevator
{
/*
    跟着轿厢里和门口的人，分清谁是从里面往外走的，有没有走到一半停住
    ---前后挨着的激光点算一段，一段大约是一条腿，或者一辆车的侧面；两帧之间离得最近的当作同一段
    ---同一个人，远的时候看到身子，走近了只看得到两条腿，一段会变成两段，新的接着原来那一段算
    ---开门的时候就在里面，往门口走近了一段的，是想出去；从门外进来的，在里面怎么挪都不算
    ---想出去，却停在里面不再往前走，就是过不去
    ---位置都在电梯坐标系里：原点是轿厢中心，x 轴朝门外，y 轴朝左
*/
class PeopleTracker
{
public:
    struct Params
    {
        double door_x = 0.8;          // 门在哪里 m
        double door_inner = 0.12;     // 离门这么近就算到门口了 m
        double point_gap = 0.10;      // 前后两个点离得比它远，就是两段 m
        int min_points = 3;           // 一段至少几个点
        double walk_speed = 1.5;      // 人最快走多快 m/s，两帧之间挪得更远就不是同一段
        double body_size = 0.25;      // 离刚看到的一段这么近，又冒出来一段，是同一个人 m
        double lost_time = 0.3;       // 走着的人，这么久没看到就不跟了 s
        double hidden_time = 2.0;     // 站着的人，会被走过去的人挡住一会儿，多等一等 s
        double still_time = 0.6;      // 在原地多久算站着 s
        double speed_time = 0.35;     // 走多快，按最近这么久的算 s
        double leave_distance = 0.20; // 离门口近了这么多，是往外走 m
        double stuck_distance = 0.05; // 又近了这么多，才算还在往前走 m
    };

    // 看到的一段在哪里，往哪边走，走多快 m/s
    struct Walker
    {
        Point2D position;
        Point2D velocity;
        bool from_inside = false; // 从轿厢里出来的
        double rest_time = 0.0;   // 在原地站了多久 s
    };

    PeopleTracker() = default;

    explicit PeopleTracker(const Params& params): params(params)
    {
    }

    // 从现在的位置重新算走了多远。门关着、机器人自己在动时要一直调用
    // keep_leaving 是自己动的时候用的：刚才站着时已经看出来想出去的人还记着，只是停住多久从现在算起
    void restart(bool keep_leaving = false)
    {
        for (Track& track : tracks)
        {
            if (keep_leaving && track.confirmed && is_leaving(track))
            {
                track.nearest_time = track.time;
                continue;
            }
            start(track);
        }
    }

    // 自己站着的时候调用，这时候看出来想出去的才算数。自己在转身时定位会差好几度，墙和站着的人看起来也在往门口挪
    void confirm()
    {
        for (Track& track : tracks)
        {
            track.confirmed = is_leaving(track);
        }
    }

    // 自己的定位修正了一下，同一个地方的坐标变了，人没有动。change 把原来的坐标换成现在的，走了多远、停了多久接着算
    void move(const std::function<Point2D(const Point2D&)>& change)
    {
        for (Track& track : tracks)
        {
            const double left = get_left(track.position);
            track.position = change(track.position);
            track.rest = change(track.rest);
            const double shift = get_left(track.position) - left;
            track.first += shift;
            track.nearest += shift;
        }
    }

    // 看到的都挪了位置，和刚才的对不上了
    void reset()
    {
        tracks.clear();
    }

    // points 按激光扫描的先后排，time 是秒
    void update(const std::vector<Point2D>& points, double time)
    {
        const std::vector<Point2D> segments = split(points);
        const double reach = 0.05 + params.walk_speed * std::clamp(time - last_time, 0.0, 0.2);
        if (time - last_time > params.hidden_time)
        {
            tracks.clear(); // 好一会儿没有看，刚才的人对不上了
        }
        last_time = time;

        // 离得最近的先配对，站着不动的就不会被走过去的人带走
        struct Pair
        {
            double distance;
            size_t track;
            size_t segment;
        };
        std::vector<Pair> pairs;
        for (size_t i = 0; i < tracks.size(); ++i)
        {
            for (size_t j = 0; j < segments.size(); ++j)
            {
                const double distance =
                    std::hypot(tracks[i].position.x - segments[j].x, tracks[i].position.y - segments[j].y);
                if (distance < reach)
                {
                    pairs.push_back({distance, i, j});
                }
            }
        }
        std::sort(pairs.begin(), pairs.end(), [](const Pair& a, const Pair& b) { return a.distance < b.distance; });
        std::vector<char> matched(segments.size(), 0);
        for (const Pair& pair : pairs)
        {
            Track& track = tracks[pair.track];
            if (track.time < time && !matched[pair.segment])
            {
                matched[pair.segment] = 1;
                update_velocity(track, segments[pair.segment], time - track.time);
                track.position = segments[pair.segment];
                if (time - track.time > params.lost_time)
                {
                    track.nearest_time = time; // 刚才没看到，重新看他走不走
                }
                track.time = time;
                track.went_out = track.went_out || track.position.x > params.door_x + 0.1;
                if (track.went_out && is_inside(track.position))
                {
                    start(track); // 出去了又进来，或者和正进来的人擦身而过、认成了他：是要上来的，不是要下的
                }
                if (std::hypot(track.position.x - track.rest.x, track.position.y - track.rest.y) > 0.1)
                {
                    track.rest = track.position;
                    track.rest_time = time;
                }
                update_nearest(track);
            }
        }
        tracks.erase(std::remove_if(tracks.begin(), tracks.end(),
                                    [&](const Track& track)
                                    {
                                        const bool still = track.time - track.rest_time > params.still_time;
                                        return time - track.time > (still ? params.hidden_time : params.lost_time);
                                    }),
                     tracks.end());
        std::vector<Track> added;
        for (size_t j = 0; j < segments.size(); ++j)
        {
            if (!matched[j])
            {
                added.push_back(make_track(segments[j], time));
            }
        }
        tracks.insert(tracks.end(), added.begin(), added.end());
    }

    std::string dump(const std::function<bool(const Point2D&)>& can_leave) const
    {
        std::string out;
        char b[160];
        for (const Track& t : tracks)
        {
            std::snprintf(b, sizeof(b), " [%.2f,%.2f f%.2f n%.2f%s%s%s %.1f]", t.position.x, t.position.y, t.first, t.nearest,
                          t.inside ? " in" : "", is_leaving(t) ? " LEAVE" : "", can_leave(t.position) ? " can" : "", last_time - t.nearest_time);
            out += b;
        }
        return out;
    }

    // 轿厢里除了自己还有没有人
    bool is_anyone_inside() const
    {
        return std::any_of(tracks.begin(), tracks.end(),
                           [this](const Track& track) { return is_visible(track) && is_inside(track.position); });
    }

    // 里面有没有人往门口走过一段，还没有出去。正在走的、停在半路的都算
    bool is_anyone_leaving() const
    {
        return std::any_of(tracks.begin(), tracks.end(), [this](const Track& track) { return is_leaving(track); });
    }

    // 现在看得到的每一段在哪里
    std::vector<Point2D> get_positions() const
    {
        std::vector<Point2D> positions;
        for (const Track& track : tracks)
        {
            if (is_visible(track))
            {
                positions.push_back(track.position);
            }
        }
        return positions;
    }

    // 现在看得到的每一段，往哪边走
    std::vector<Walker> get_walkers() const
    {
        std::vector<Walker> walkers;
        for (const Track& track : tracks)
        {
            if (is_visible(track))
            {
                walkers.push_back({track.position, track.velocity, track.inside, last_time - track.rest_time});
            }
        }
        return walkers;
    }

    // 里面有人想出去，走到一半停住多久了 s。没有这样的人就是 0
    // can_leave 说他是不是走得出去：走得出去却停着，是他自己站着不走，不算
    double get_stuck_time(const std::function<bool(const Point2D&)>& can_leave = nullptr) const
    {
        double longest = 0.0;
        for (const Track& track : tracks)
        {
            if (is_leaving(track) && !(can_leave && can_leave(track.position)))
            {
                longest = std::max(longest, last_time - track.nearest_time);
            }
        }
        return longest;
    }

private:
    struct Track
    {
        Point2D position;
        Point2D velocity;
        double time = 0.0;         // 上次看到是什么时候
        Point2D rest;              // 站在哪里
        double rest_time = 0.0;    // 什么时候站到那里的
        bool inside = false;       // 一开始就在里面
        bool went_out = false;     // 已经走到门外面了
        bool confirmed = false;    // 机器人站着时看出来他想出去
        double first = 0.0;        // 一开始离门口多远
        double nearest = 0.0;      // 最近的时候离门口多远
        double nearest_time = 0.0; // 那是什么时候
    };

    void start(Track& track) const
    {
        track.inside = is_inside(track.position);
        track.went_out = track.confirmed = false;
        track.first = track.nearest = get_left(track.position);
        track.nearest_time = track.time;
    }

    // 新冒出来的一段。紧挨着刚看到的人，就接着他算，不然从现在算起
    Track make_track(const Point2D& position, double time) const
    {
        const Track* person = nullptr;
        double nearest = params.body_size;
        for (const Track& track : tracks)
        {
            const double distance = std::hypot(track.position.x - position.x, track.position.y - position.y);
            if (distance < nearest && time - track.time < params.lost_time)
            {
                person = &track;
                nearest = distance;
            }
        }
        Track track = person ? *person : Track();
        track.position = track.rest = position;
        track.time = track.rest_time = time;
        if (!person)
        {
            start(track);
        }
        update_nearest(track);
        return track;
    }

    // 位置每一帧会差一两厘米，要平均一下
    void update_velocity(Track& track, const Point2D& position, double dt) const
    {
        if (dt > 1e-3)
        {
            const double gain = std::min(1.0, dt / params.speed_time);
            track.velocity.x += gain * ((position.x - track.position.x) / dt - track.velocity.x);
            track.velocity.y += gain * ((position.y - track.position.y) / dt - track.velocity.y);
        }
    }

    // 又往门口走近了
    void update_nearest(Track& track) const
    {
        const double left = get_left(track.position);
        if (left < track.nearest - params.stuck_distance)
        {
            track.nearest = left;
            track.nearest_time = track.time;
        }
    }

    // 现在看得到
    bool is_visible(const Track& track) const
    {
        return last_time - track.time < 0.3;
    }

    bool is_inside(const Point2D& point) const
    {
        return point.x < params.door_x - params.door_inner;
    }

    // 离门口还有多远。门口有一定宽度，走到哪里都行
    double get_left(const Point2D& point) const
    {
        return std::hypot(std::max(0.0, params.door_x - point.x), std::max(0.0, std::fabs(point.y) - 0.25));
    }

    // 正从里面往外走，还没有出去。退回去的不算
    bool is_leaving(const Track& track) const
    {
        return track.inside && is_inside(track.position) && is_visible(track) &&
               track.first - track.nearest >= params.leave_distance &&
               track.first - get_left(track.position) >= params.leave_distance / 2.0;
    }

    // 每一段的中心
    std::vector<Point2D> split(const std::vector<Point2D>& points) const
    {
        std::vector<Point2D> segments;
        size_t begin = 0;
        for (size_t i = 1; i <= points.size(); ++i)
        {
            if (i < points.size() &&
                std::hypot(points[i].x - points[i - 1].x, points[i].y - points[i - 1].y) < params.point_gap)
            {
                continue;
            }
            const auto count = static_cast<int>(i - begin);
            if (count >= params.min_points)
            {
                Point2D center;
                for (size_t k = begin; k < i; ++k)
                {
                    center.x += points[k].x / count;
                    center.y += points[k].y / count;
                }
                segments.push_back(center);
            }
            begin = i;
        }
        return segments;
    }

    Params params;
    std::vector<Track> tracks;
    double last_time = 0.0;
};
} // namespace xju_elevator
