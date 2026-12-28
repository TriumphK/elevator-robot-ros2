#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <gz/msgs/empty.pb.h>
#include <gz/msgs/float_v.pb.h>
#include <gz/msgs/int32.pb.h>
#include <gz/plugin/Register.hh>
#include <gz/sim/Joint.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/System.hh>
#include <gz/sim/Util.hh>
#include <gz/sim/components/Model.hh>
#include <gz/sim/components/Name.hh>
#include <gz/transport/Node.hh>

#include "xju_gz_plugins/elevator_core.hpp"

namespace xju_gz_plugins
{
/*
    Gazebo 里的电梯：控制轿厢升降和各层的门
    ---每个物理步都按升降曲线给轿厢关节速度，所以车上 IMU 感受到的加速度是连续的
       用 ROS 节点隔几十毫秒发一次速度的话，加速度会变成一串尖峰
    ---模型坐标系的原点是轿厢地面中心（最低一层），x 轴朝门外
    ---按键：<topic>/press（楼层序号）、<topic>/open_door、<topic>/close_door
    ---<topic>/creep，[速度, 时间]：停层前爬行，双速梯就是这样。从下一趟开始，都是 0 就不爬行
    ---状态：<topic>/state，[轿厢高度, 升降速度, 门开度, 楼层序号, 状态, 门口有没有东西]
*/
class ElevatorSystem: public gz::sim::System,
                      public gz::sim::ISystemConfigure,
                      public gz::sim::ISystemPreUpdate,
                      public gz::sim::ISystemPostUpdate
{
public:
    void Configure(const gz::sim::Entity& entity, const std::shared_ptr<const sdf::Element>& sdf,
                   gz::sim::EntityComponentManager& ecm, gz::sim::EventManager&) override
    {
        ElevatorParams params;
        std::istringstream heights(sdf->Get<std::string>("floor_heights", "0 4.5 8.1").first);
        params.floor_heights.clear();
        for (double height = 0.0; heights >> height;)
        {
            params.floor_heights.push_back(height);
        }
        params.max_speed = sdf->Get<double>("max_speed", params.max_speed).first;
        params.max_acc = sdf->Get<double>("max_acc", params.max_acc).first;
        params.max_jerk = sdf->Get<double>("max_jerk", params.max_jerk).first;
        params.door_time = sdf->Get<double>("door_time", params.door_time).first;
        params.door_dwell = sdf->Get<double>("door_dwell", params.door_dwell).first;
        params.creep_speed = sdf->Get<double>("creep_speed", params.creep_speed).first;
        params.creep_time = sdf->Get<double>("creep_time", params.creep_time).first;
        door_travel = sdf->Get<double>("door_travel", door_travel).first;
        door_x = sdf->Get<double>("door_x", door_x).first;
        door_width = sdf->Get<double>("door_width", door_width).first;
        curtain_depth = sdf->Get<double>("curtain_depth", curtain_depth).first;
        std::istringstream names(sdf->Get<std::string>("curtain_models", "xju").first);
        for (std::string name; names >> name;)
        {
            curtain_models.push_back(name);
        }
        const int start_floor = sdf->Get<int>("start_floor", 0).first;
        core = std::make_unique<ElevatorCore>(params, start_floor);

        // 所有关节的零位：轿厢在最低一层，门关着。正方向：向上、开门
        model = gz::sim::Model(entity);
        origin = gz::sim::worldPose(entity, ecm).Inverse();
        lift = find_joint(ecm, "lift");
        cabin_doors = {find_joint(ecm, "cabin_door_left"), find_joint(ecm, "cabin_door_right")};
        for (size_t i = 0; i < params.floor_heights.size(); ++i)
        {
            const std::string prefix = "landing_door_" + std::to_string(i);
            landing_doors.push_back({find_joint(ecm, prefix + "_left"), find_joint(ecm, prefix + "_right")});
        }
        base_height = params.floor_heights.front();
        if (start_floor != 0)
        {
            lift.ResetPosition(ecm, {core->get_height() - base_height});
        }

        const std::string topic = sdf->Get<std::string>("topic", "elevator_sim").first;
        node.Subscribe(topic + "/press", &ElevatorSystem::press_cb, this);
        node.Subscribe(topic + "/open_door", &ElevatorSystem::open_cb, this);
        node.Subscribe(topic + "/close_door", &ElevatorSystem::close_cb, this);
        node.Subscribe(topic + "/creep", &ElevatorSystem::creep_cb, this);
        state_pub = node.Advertise<gz::msgs::Float_V>(topic + "/state");
    }

    void PreUpdate(const gz::sim::UpdateInfo& info, gz::sim::EntityComponentManager& ecm) override
    {
        if (info.paused || !core)
        {
            return;
        }
        blocked = is_doorway_blocked(ecm);
        std::lock_guard<std::mutex> lock(mutex);
        core->update(std::chrono::duration<double>(info.dt).count(), blocked);

        // 曲线上的速度，加上一点位置修正，防止误差累积
        move_joint(ecm, lift, core->get_height() - base_height, core->get_velocity(), 5.0);
        const double opening = core->get_door() * door_travel;
        for (auto& door : cabin_doors)
        {
            move_joint(ecm, door, opening, 0.0, 20.0);
        }
        // 只有轿厢停着的那一层，厅门才跟着开
        for (size_t i = 0; i < landing_doors.size(); ++i)
        {
            const bool here = static_cast<int>(i) == core->get_floor();
            for (auto& door : landing_doors[i])
            {
                move_joint(ecm, door, here ? opening : 0.0, 0.0, 20.0);
            }
        }
    }

    void PostUpdate(const gz::sim::UpdateInfo& info, const gz::sim::EntityComponentManager&) override
    {
        if (info.paused || !core || info.simTime < next_publish)
        {
            return;
        }
        next_publish = info.simTime + std::chrono::milliseconds(50);
        std::lock_guard<std::mutex> lock(mutex);
        gz::msgs::Float_V msg;
        for (const double value :
             {core->get_height(), core->get_velocity(), core->get_door(), static_cast<double>(core->get_floor()),
              static_cast<double>(core->get_state()), blocked ? 1.0 : 0.0})
        {
            msg.add_data(static_cast<float>(value));
        }
        state_pub.Publish(msg);
    }

private:
    gz::sim::Joint find_joint(gz::sim::EntityComponentManager& ecm, const std::string& name)
    {
        gz::sim::Joint joint(model.JointByName(ecm, name));
        if (!joint.Valid(ecm))
        {
            gzerr << "Elevator joint [" << name << "] is not found.\n";
            return joint;
        }
        joint.EnablePositionCheck(ecm, true);
        return joint;
    }

    void move_joint(gz::sim::EntityComponentManager& ecm, gz::sim::Joint& joint, double target, double velocity,
                    double gain)
    {
        if (!joint.Valid(ecm))
        {
            return;
        }
        const auto position = joint.Position(ecm);
        if (position && !position->empty())
        {
            velocity += gain * (target - position->front());
        }
        joint.SetVelocity(ecm, {velocity});
    }

    // 光幕：看几个会动的模型有没有站在门口
    bool is_doorway_blocked(const gz::sim::EntityComponentManager& ecm) const
    {
        for (const auto& name : curtain_models)
        {
            const auto entity = ecm.EntityByComponents(gz::sim::components::Model(), gz::sim::components::Name(name));
            if (entity == gz::sim::kNullEntity)
            {
                continue;
            }
            const auto position = (origin * gz::sim::worldPose(entity, ecm)).Pos();
            if (std::fabs(position.X() - door_x) < curtain_depth && std::fabs(position.Y()) < door_width / 2.0 + 0.1 &&
                std::fabs(position.Z() - (core->get_height() - base_height)) < 1.5)
            {
                return true;
            }
        }
        return false;
    }

    void press_cb(const gz::msgs::Int32& msg)
    {
        std::lock_guard<std::mutex> lock(mutex);
        core->press_floor(msg.data());
    }

    void open_cb(const gz::msgs::Empty&)
    {
        std::lock_guard<std::mutex> lock(mutex);
        core->press_open();
    }

    void close_cb(const gz::msgs::Empty&)
    {
        std::lock_guard<std::mutex> lock(mutex);
        core->press_close();
    }

    void creep_cb(const gz::msgs::Float_V& msg)
    {
        if (msg.data_size() == 2)
        {
            std::lock_guard<std::mutex> lock(mutex);
            core->set_creep(msg.data(0), msg.data(1));
        }
    }

    std::mutex mutex;
    std::unique_ptr<ElevatorCore> core;
    double base_height = 0.0;
    double door_travel = 0.45;
    double door_x = 0.9;
    double door_width = 0.9;
    double curtain_depth = 0.45;
    bool blocked = false;
    std::vector<std::string> curtain_models;
    std::chrono::steady_clock::duration next_publish{0};

    gz::sim::Model model;
    gz::math::Pose3d origin; // 世界坐标到电梯坐标。只取一次，因为模型的位姿会跟着轿厢升降
    gz::sim::Joint lift;
    std::vector<gz::sim::Joint> cabin_doors;
    std::vector<std::vector<gz::sim::Joint>> landing_doors;
    gz::transport::Node node;
    gz::transport::Node::Publisher state_pub;
};
} // namespace xju_gz_plugins

GZ_ADD_PLUGIN(xju_gz_plugins::ElevatorSystem, gz::sim::System, gz::sim::ISystemConfigure, gz::sim::ISystemPreUpdate,
              gz::sim::ISystemPostUpdate)
GZ_ADD_PLUGIN_ALIAS(xju_gz_plugins::ElevatorSystem, "xju_gz_plugins::ElevatorSystem")
