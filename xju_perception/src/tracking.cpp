#include "xju_perception/tracking.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace xju_perception
{
namespace
{
const int LIFE_TIME_THRES = 8;    // 跟踪了这么多帧之后才判断是不是静止
const int STATIC_HISTORY_NUM = 3; // 用最近几帧的平均速度判断静止
const double STATIC_VELOCITY_THRES = 0.5;
const double CENTROID_DISTANCE = 0.2;        // 两个目标近到这个程度算同一个位置
const double MERGE_DISTANCE = 0.5;           // 同一个位置附近这么远的目标都合并
const double PREVENT_EXPLOSION_THRES = 1000; // 协方差太大说明滤波器发散了
const double GATING_THRES = 9.22;            // 卡方分布，自由度 2，99%
const double DETECTION_PROBABILITY = 0.9;
const double GATE_PROBABILITY = 0.99;
const bool USE_SUKF = true; // 只用 CTRV 一种模型

bool is_close(const geometry_msgs::msg::Point& a, const geometry_msgs::msg::Point& b, double distance)
{
    return std::abs(a.x - b.x) <= distance && std::abs(a.y - b.y) <= distance;
}
} // namespace

std::vector<TrackingObject> Tracking::process(const std::vector<TrackingObject>& objects, double stamp)
{
    // 时间倒退（仿真重置）或者中断太久，从头开始
    const double dt = last_stamp ? stamp - last_stamp.value() : 0.0;
    if (dt < 0.0 || dt > 2.0)
    {
        targets.clear();
        last_stamp.reset();
    }
    if (last_stamp && dt == 0.0)
    {
        return {};
    }

    std::vector<bool> matching(objects.size(), false);
    if (last_stamp)
    {
        for (auto& target : targets)
        {
            update_target(target, objects, dt, matching);
        }
    }
    last_stamp = stamp;
    // 没匹配上的检测结果当成新目标
    for (size_t i = 0; i < objects.size(); ++i)
    {
        if (!matching[i])
        {
            add_target(objects[i], stamp);
        }
    }
    static_classification();
    auto result = make_output();
    targets.erase(std::remove_if(targets.begin(), targets.end(),
                                 [](const UKF& target) { return target.tracking_num_ == TrackingState::Die; }),
                  targets.end());
    return result;
}

void Tracking::add_target(const TrackingObject& object, double stamp)
{
    Eigen::VectorXd init_meas(2);
    init_meas << object.pose.position.x, object.pose.position.y;
    UKF target;
    target.initialize(init_meas, stamp, target_id++);
    target.object_ = object;
    targets.push_back(target);
}

void Tracking::update_target(UKF& target, const std::vector<TrackingObject>& objects, double dt,
                             std::vector<bool>& matching)
{
    target.is_stable_ = false;
    target.is_static_ = false;
    if (target.tracking_num_ == TrackingState::Die)
    {
        return;
    }
    if (target.p_merge_.determinant() > PREVENT_EXPLOSION_THRES || target.p_merge_(4, 4) > PREVENT_EXPLOSION_THRES)
    {
        target.tracking_num_ = TrackingState::Die;
        return;
    }
    target.prediction(USE_SUKF, false, dt);
    const double det_s = target.s_ctrv_.determinant();
    if (std::isnan(det_s) || det_s > PREVENT_EXPLOSION_THRES)
    {
        target.tracking_num_ = TrackingState::Die;
        return;
    }

    const auto nearest = find_nearest(target, objects);
    std::vector<TrackingObject> matched_objects;
    if (nearest)
    {
        matching[nearest.value()] = true;
        target.object_ = objects[nearest.value()];
        matched_objects.push_back(target.object_);
    }
    if (target.tracking_num_ == TrackingState::Init)
    {
        if (nearest)
        {
            second_init(target, target.object_, dt);
        }
        else
        {
            target.tracking_num_ = TrackingState::Die;
        }
        return;
    }

    ++target.lifetime_;
    if (!target.object_.label.empty() && target.object_.label != "unknown")
    {
        target.label_ = target.object_.label;
    }
    update_tracking_num(target, nearest.has_value());
    target.is_stable_ =
        target.tracking_num_ == TrackingState::Stable || target.tracking_num_ == TrackingState::Occlusion;
    if (target.tracking_num_ != TrackingState::Die)
    {
        target.update(USE_SUKF, DETECTION_PROBABILITY, GATE_PROBABILITY, GATING_THRES, matched_objects);
    }
}

std::optional<size_t> Tracking::find_nearest(const UKF& target, const std::vector<TrackingObject>& objects) const
{
    const Eigen::MatrixXd s_inverse = target.s_ctrv_.inverse();
    std::optional<size_t> nearest;
    double min_nis = GATING_THRES;
    for (size_t i = 0; i < objects.size(); ++i)
    {
        Eigen::VectorXd meas(2);
        meas << objects[i].pose.position.x, objects[i].pose.position.y;
        const Eigen::VectorXd diff = meas - target.z_pred_ctrv_;
        const double nis = diff.dot(s_inverse * diff);
        if (nis < min_nis)
        {
            min_nis = nis;
            nearest = i;
        }
    }
    return nearest;
}

void Tracking::second_init(UKF& target, const TrackingObject& object, double dt)
{
    target.init_meas_ << target.x_merge_(0), target.x_merge_(1);
    const double x = object.pose.position.x;
    const double y = object.pose.position.y;
    const double dx = x - target.x_merge_(0);
    const double dy = y - target.x_merge_(1);
    target.x_merge_(0) = target.x_cv_(0) = target.x_ctrv_(0) = target.x_rm_(0) = x;
    target.x_merge_(1) = target.x_cv_(1) = target.x_ctrv_(1) = target.x_rm_(1) = y;
    target.x_merge_(2) = target.x_cv_(2) = target.x_ctrv_(2) = target.x_rm_(2) = std::hypot(dx, dy) / dt;
    target.x_merge_(3) = target.x_cv_(3) = target.x_ctrv_(3) = target.x_rm_(3) = std::atan2(dy, dx);
    ++target.tracking_num_;
}

/*
    Init(1) 连续匹配上就一路加到 Stable(4)，没匹配上就删掉
    ---稳定之后丢了，从 Occlusion(5) 数到 Lost(10)，中间匹配上了就恢复，数完还没有就删掉
*/
void Tracking::update_tracking_num(UKF& target, bool matched)
{
    int& num = target.tracking_num_;
    if (num < TrackingState::Stable)
    {
        num = matched ? num + 1 : static_cast<int>(TrackingState::Die);
    }
    else if (num == TrackingState::Lost)
    {
        num = TrackingState::Die;
    }
    else
    {
        num = matched ? static_cast<int>(TrackingState::Stable) : num + 1;
    }
}

void Tracking::static_classification()
{
    for (auto& target : targets)
    {
        const double velocity = std::abs(target.x_merge_(2));
        auto& history = target.vel_history_;
        history.push_back(velocity);
        if (static_cast<int>(history.size()) > STATIC_HISTORY_NUM)
        {
            history.erase(history.begin());
        }
        if (target.tracking_num_ != TrackingState::Stable || target.lifetime_ <= LIFE_TIME_THRES)
        {
            continue;
        }
        double sum = 0.0;
        for (const double v : history)
        {
            sum += v;
        }
        target.is_static_ = sum / history.size() < STATIC_VELOCITY_THRES && velocity < STATIC_VELOCITY_THRES;
    }
}

std::vector<TrackingObject> Tracking::make_output()
{
    std::vector<TrackingObject> objects;
    std::vector<size_t> target_index;
    for (size_t i = 0; i < targets.size(); ++i)
    {
        const auto& target = targets[i];
        const bool tracking =
            target.tracking_num_ >= TrackingState::Init && target.tracking_num_ < TrackingState::Stable;
        if (!target.is_stable_ && !tracking)
        {
            continue;
        }
        const double velocity = target.x_merge_(2);
        const double yaw = target.x_merge_(3);
        TrackingObject object = target.object_;
        object.id = target.ukf_id_;
        object.velocity.linear.x = velocity * std::cos(yaw);
        object.velocity.linear.y = velocity * std::sin(yaw);
        object.acceleration.linear.y = target.x_merge_(4);
        object.velocity_reliable = target.is_stable_;
        object.pose_reliable = target.is_stable_;
        object.behavior_state = MotionModel::CTRV;
        // 稳定跟踪的运动目标，位置和朝向用滤波之后的
        if (!target.is_static_ && target.is_stable_ && std::isfinite(yaw))
        {
            object.pose.position.x = target.x_merge_(0);
            object.pose.position.y = target.x_merge_(1);
            object.pose.orientation.z = std::sin(yaw / 2);
            object.pose.orientation.w = std::cos(yaw / 2);
        }
        objects.push_back(object);
        target_index.push_back(i);
    }
    return remove_redundant_objects(objects, target_index);
}

std::vector<TrackingObject> Tracking::remove_redundant_objects(const std::vector<TrackingObject>& objects,
                                                               const std::vector<size_t>& target_index)
{
    std::vector<geometry_msgs::msg::Point> centroids;
    for (const auto& object : objects)
    {
        if (std::none_of(centroids.begin(), centroids.end(), [&](const geometry_msgs::msg::Point& p)
                         { return is_close(p, object.pose.position, CENTROID_DISTANCE); }))
        {
            centroids.push_back(object.pose.position);
        }
    }

    std::vector<bool> used(objects.size(), false);
    std::vector<TrackingObject> result;
    for (const auto& centroid : centroids)
    {
        std::vector<size_t> group;
        for (size_t i = 0; i < objects.size(); ++i)
        {
            if (!used[i] && is_close(objects[i].pose.position, centroid, MERGE_DISTANCE))
            {
                group.push_back(i);
            }
        }
        if (group.empty())
        {
            continue;
        }
        const size_t oldest =
            *std::max_element(group.begin(), group.end(), [&](size_t a, size_t b)
                              { return targets[target_index[a]].lifetime_ < targets[target_index[b]].lifetime_; });
        for (const size_t i : group)
        {
            used[i] = true;
            if (i != oldest)
            {
                targets[target_index[i]].tracking_num_ = TrackingState::Die;
            }
        }
        result.push_back(objects[oldest]);
    }
    return result;
}
} // namespace xju_perception
