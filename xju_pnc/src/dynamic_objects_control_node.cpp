#include "rclcpp/rclcpp.hpp"
#include "ros_gz_interfaces/srv/set_entity_pose.hpp"

using namespace std::chrono_literals;
using SetEntityPose = ros_gz_interfaces::srv::SetEntityPose;

/*
    动态障碍物：让 Gazebo 里的方块、圆柱、球沿 x 方向来回穿行，用来测试避障和目标跟踪
    ---通过 ros_gz_bridge 桥接的 /world/<世界名>/set_pose 服务移动模型
*/
class DynamicObjectsControl: public rclcpp::Node
{
    struct Object
    {
        std::string model;
        double y;
        double z;
        double speed;
        double x;
    };

public:
    DynamicObjectsControl(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a DynamicObjectsControl.");
        const std::string world = this->declare_parameter("world", "default");
        range = this->declare_parameter("range", 5.0);
        objects = {{"unit_box", 2.0, 0.5, 0.5, -range},
                   {"unit_cylinder", -3.0, 0.5, -0.6, -range},
                   {"unit_sphere", -5.0, 0.5, 0.8, -range}};
        pose_client_ = this->create_client<SetEntityPose>("/world/" + world + "/set_pose");
        timer_ = this->create_wall_timer(50ms, std::bind(&DynamicObjectsControl::on_timer, this));
    }

private:
    void on_timer()
    {
        if (!pose_client_->service_is_ready())
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Service %s is not ready.",
                                 pose_client_->get_service_name());
            return;
        }
        // Gazebo 来不及处理时先不发新的，避免请求越积越多
        if (waiting > 0)
        {
            return;
        }
        const auto now = this->now();
        const double dt = last_time.nanoseconds() == 0 ? 0.0 : (now - last_time).seconds();
        last_time = now;
        for (auto& object : objects)
        {
            // 走到头就从另一边重新开始
            object.x += object.speed * dt;
            if (object.x > range)
            {
                object.x = -range;
            }
            if (object.x < -range)
            {
                object.x = range;
            }
            auto request = std::make_shared<SetEntityPose::Request>();
            request->entity.name = object.model;
            request->entity.type = ros_gz_interfaces::msg::Entity::MODEL;
            request->pose.position.x = object.x;
            request->pose.position.y = object.y;
            request->pose.position.z = object.z;
            request->pose.orientation.w = 1.0;
            ++waiting;
            pose_client_->async_send_request(
                request, std::bind(&DynamicObjectsControl::response_callback, this, std::placeholders::_1));
        }
    }

    void response_callback(rclcpp::Client<SetEntityPose>::SharedFuture future)
    {
        --waiting;
        if (!future.get()->success)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                                 "Set pose failed, is the model spawned?");
        }
    }

    double range;
    int waiting = 0;
    std::vector<Object> objects;
    rclcpp::Time last_time{0, 0, RCL_ROS_TIME};
    rclcpp::Client<SetEntityPose>::SharedPtr pose_client_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DynamicObjectsControl>("dynamic_objects_control_node"));
    rclcpp::shutdown();
    return 0;
}
