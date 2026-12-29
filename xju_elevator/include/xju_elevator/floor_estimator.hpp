#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace xju_elevator
{
/*
    综合几种证据判断在哪一层，每一层有一个概率
    ---高度：从出发的楼层升降了多少，由 IMU 和气压计给出
    ---标签：电梯门开着时看到的楼层标签
    ---激光：从门口看出去的轮廓和每一层地图的吻合程度。布置一样的楼层，激光分不出来
    ---电梯：能通信时，电梯自己报告的楼层
    ---每种证据都留了一点出错的余地，所以有一种错了，另外几种能把它纠正过来
*/
class FloorEstimator
{
public:
    struct Params
    {
        double height_error = 0.02;  // 高度整个算错的概率，平均分给其他楼层
        double min_height_std = 0.3; // 高度的标准差至少取这么大 m
        double tag_error = 0.03;     // 看错标签的概率
        int max_tags = 3;            // 同一次停靠最多算几次标签，避免重复计算同样的证据
        double match_gain = 12.0;    // 激光得分差 0.1，概率大约差 e^1.2 = 3.3 倍
        int max_matches = 3;
        double elevator_error = 0.02; // 电梯报告错的概率
    };

    FloorEstimator() = default;

    FloorEstimator(const std::vector<double>& heights, const Params& params): heights(heights), params(params)
    {
        reset();
    }

    // 完全不知道在哪一层
    void reset()
    {
        logs.assign(heights.size(), 0.0);
        source = "none";
        clear_stop();
    }

    // 已经知道在哪一层。certainty 是把握，剩下的平均分给其他楼层
    void set_floor(int floor, double certainty, const std::string& source)
    {
        const double other = heights.size() > 1 ? (1.0 - certainty) / static_cast<double>(heights.size() - 1) : 1.0;
        for (size_t i = 0; i < logs.size(); ++i)
        {
            logs[i] = std::log(std::max(static_cast<int>(i) == floor ? certainty : other, 1e-9));
        }
        this->source = source;
        clear_stop();
    }

    /*
        电梯动过了，changes 是测到的高度变化 m
        ---平时只有一个；IMU 和气压计对不上时给两个，各信一半；一个都没有就是完全不知道停在哪一层
    */
    void move(const std::vector<double>& changes, double std)
    {
        const size_t n = heights.size();
        const double error = params.height_error / std::max<double>(1.0, static_cast<double>(n) - 1.0);
        std::vector<double> next(n, 0.0);
        for (size_t from = 0; from < n; ++from)
        {
            std::vector<double> likelihood(n, error);
            double sum = 0.0;
            for (size_t to = 0; to < n; ++to)
            {
                for (const double change : changes)
                {
                    const double z = (heights[to] - heights[from] - change) / std::max(std, params.min_height_std);
                    likelihood[to] += std::exp(-0.5 * z * z) / static_cast<double>(changes.size());
                }
                sum += likelihood[to];
            }
            for (size_t to = 0; to < n; ++to)
            {
                next[to] += get_probability(static_cast<int>(from)) * likelihood[to] / sum;
            }
        }
        for (size_t i = 0; i < n; ++i)
        {
            logs[i] = std::log(std::max(next[i], 1e-9));
        }
        source = changes.empty() ? "none" : "height";
        clear_stop();
    }

    // 门关上又打开，但是没有测到升降：多半还在原来的楼层，留 chance 的可能性给其他楼层
    void doubt(double chance)
    {
        std::vector<double> next(heights.size());
        for (size_t i = 0; i < heights.size(); ++i)
        {
            next[i] =
                (1.0 - chance) * get_probability(static_cast<int>(i)) + chance / static_cast<double>(heights.size());
        }
        for (size_t i = 0; i < heights.size(); ++i)
        {
            logs[i] = std::log(next[i]);
        }
        clear_stop();
    }

    // 看到了 floor 层的标签
    void add_tag(int floor)
    {
        if (tag_count >= params.max_tags)
        {
            return;
        }
        ++tag_count;
        std::vector<double> likelihood(heights.size(), params.tag_error);
        likelihood[floor] = 1.0 - params.tag_error;
        add(likelihood, "tag");
    }

    // 激光和每一层地图的得分，0 到 1
    void add_match(const std::vector<double>& scores)
    {
        if (match_count >= params.max_matches || scores.size() != heights.size())
        {
            return;
        }
        ++match_count;
        const double best = *std::max_element(scores.begin(), scores.end());
        std::vector<double> likelihood(heights.size());
        for (size_t i = 0; i < heights.size(); ++i)
        {
            likelihood[i] = std::max(std::exp(params.match_gain * (scores[i] - best)), 0.02);
        }
        add(likelihood, "laser");
    }

    // 电梯自己报告的楼层。每次停靠只算一次，报告多少遍都是同一个证据
    void add_elevator(int floor)
    {
        if (elevator_used || floor < 0 || floor >= static_cast<int>(heights.size()))
        {
            return;
        }
        elevator_used = true;
        const double other = params.elevator_error / std::max<double>(1.0, static_cast<double>(heights.size()) - 1.0);
        std::vector<double> likelihood(heights.size(), other);
        likelihood[floor] = 1.0 - params.elevator_error;
        add(likelihood, "elevator");
    }

    int get_best() const
    {
        return static_cast<int>(std::max_element(logs.begin(), logs.end()) - logs.begin());
    }

    double get_probability(int floor) const
    {
        const double top = *std::max_element(logs.begin(), logs.end());
        double sum = 0.0;
        for (const double value : logs)
        {
            sum += std::exp(value - top);
        }
        return std::exp(logs[floor] - top) / sum;
    }

    // 最后一次改变结论的是哪种证据
    const std::string& get_source() const
    {
        return source;
    }

    // 这次停靠，标签和激光的证据都收集够了
    bool is_tag_enough() const
    {
        return tag_count >= params.max_tags;
    }

    bool is_match_enough() const
    {
        return match_count >= params.max_matches;
    }

    bool is_elevator_used() const
    {
        return elevator_used;
    }

    // 换了一个停靠点，几种证据可以重新算
    void clear_stop()
    {
        tag_count = 0;
        match_count = 0;
        elevator_used = false;
    }

private:
    void add(const std::vector<double>& likelihood, const std::string& name)
    {
        const int old_best = get_best();
        const double old_probability = get_probability(old_best);
        for (size_t i = 0; i < logs.size(); ++i)
        {
            logs[i] += std::log(std::max(likelihood[i], 1e-9));
        }
        if (get_best() != old_best || old_probability < 0.9)
        {
            source = name;
        }
    }

    std::vector<double> heights;
    Params params;
    std::vector<double> logs;
    std::string source = "none";
    int tag_count = 0;
    int match_count = 0;
    bool elevator_used = false;
};
} // namespace xju_elevator
