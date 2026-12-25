#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "xju_interfaces/srv/keep_out_zone.hpp"

using namespace std::chrono_literals;
using KeepOutZone = xju_interfaces::srv::KeepOutZone;

/*
    导航桥接节点
    ---服务 /xju_zone：把禁行区请求同时转给全局和局部代价地图的 keep_out_layer
    ---话题 move_base_simple/goal：兼容 ROS 1 时的目标点话题，转发到 goal_pose
*/
class Nav2Bridge: public rclcpp::Node
{
public:
    Nav2Bridge(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a Nav2Bridge.");
        goal_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("goal_pose", 1);
        goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "move_base_simple/goal", 1, std::bind(&Nav2Bridge::goal_cb, this, std::placeholders::_1));

        // 服务回调里要等另外两个服务的结果，所以客户端放在单独的回调组里
        client_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
        global_client_ = this->create_client<KeepOutZone>("global_costmap/keep_out_layer/xju_zone",
                                                          rclcpp::ServicesQoS(), client_group_);
        local_client_ = this->create_client<KeepOutZone>("local_costmap/keep_out_layer/xju_zone", rclcpp::ServicesQoS(),
                                                         client_group_);
        zone_service_ = this->create_service<KeepOutZone>(
            "xju_zone", std::bind(&Nav2Bridge::handle_zone, this, std::placeholders::_1, std::placeholders::_2));
    }

private:
    void goal_cb(const geometry_msgs::msg::PoseStamped::ConstSharedPtr msg)
    {
        goal_pub_->publish(*msg);
    }

    void handle_zone(const KeepOutZone::Request::SharedPtr request, KeepOutZone::Response::SharedPtr response)
    {
        // 两个代价地图收到同样的请求，区域 id 也就一样，返回全局的就行
        const auto global = call(global_client_, request);
        const auto local = call(local_client_, request);
        if (!global || !local)
        {
            response->success = false;
            response->message = std::string(!global ? "Global" : "Local") + " costmap has no response.";
            RCLCPP_ERROR(this->get_logger(), "%s", response->message.c_str());
            return;
        }
        *response = *global;
        response->success = global->success && local->success;
        if (global->success && !local->success)
        {
            response->message = local->message;
        }
        if (global->id != local->id)
        {
            RCLCPP_WARN(this->get_logger(), "Zone id is different, global %u, local %u.", global->id, local->id);
        }
    }

    KeepOutZone::Response::SharedPtr call(const rclcpp::Client<KeepOutZone>::SharedPtr& client,
                                          const KeepOutZone::Request::SharedPtr request)
    {
        if (!client->service_is_ready())
        {
            return nullptr;
        }
        auto future = client->async_send_request(request);
        if (future.wait_for(3s) != std::future_status::ready)
        {
            client->remove_pending_request(future);
            return nullptr;
        }
        return future.get();
    }

    rclcpp::CallbackGroup::SharedPtr client_group_;
    rclcpp::Client<KeepOutZone>::SharedPtr global_client_;
    rclcpp::Client<KeepOutZone>::SharedPtr local_client_;
    rclcpp::Service<KeepOutZone>::SharedPtr zone_service_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<Nav2Bridge>("nav2_bridge_node");
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
