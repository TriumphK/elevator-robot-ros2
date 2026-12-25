#pragma once

#include <optional>
#include <vector>

#include "xju_perception/ukf.hpp"

namespace xju_perception
{
/*
    多目标跟踪：每个目标一个 UKF，用最近邻匹配检测结果，输出位置、速度、朝向和编号
    ---输入的位置要在固定坐标系（如 odom）下，这样算出来的速度才是目标自己的速度
*/
class Tracking
{
public:
    // objects 只需要填 pose.position 和 pointcloud，stamp 是秒
    std::vector<TrackingObject> process(const std::vector<TrackingObject>& objects, double stamp);

    size_t get_target_num() const
    {
        return targets.size();
    }

private:
    void add_target(const TrackingObject& object, double stamp);
    // 预测、匹配、更新一个目标
    void update_target(UKF& target, const std::vector<TrackingObject>& objects, double dt, std::vector<bool>& matching);
    // 离预测位置最近、又在门限以内的检测结果
    std::optional<size_t> find_nearest(const UKF& target, const std::vector<TrackingObject>& objects) const;
    // 第二次看到目标时，用两次的位移初始化速度和朝向
    static void second_init(UKF& target, const TrackingObject& object, double dt);
    static void update_tracking_num(UKF& target, bool matched);
    void static_classification();
    std::vector<TrackingObject> make_output();
    // 离得很近的几个目标只留活得最久的
    std::vector<TrackingObject> remove_redundant_objects(const std::vector<TrackingObject>& objects,
                                                         const std::vector<size_t>& target_index);

    std::vector<UKF> targets;
    int target_id = 0;
    std::optional<double> last_stamp;
};
} // namespace xju_perception
