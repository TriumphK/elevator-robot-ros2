#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav2_msgs/srv/clear_entire_costmap.hpp"
#include "xju_interfaces/srv/keep_out_zone.hpp"

using namespace std::chrono_literals;
using ClearEntireCostmap = nav2_msgs::srv::ClearEntireCostmap;
using KeepOutZone = xju_interfaces::srv::KeepOutZone;

/*
    导航桥接节点
    ---服务 /xju_zone：把禁行区请求同时转给全局和局部代价地图的 keep_out_layer
    ---话题 move_base_simple/goal：兼容 ROS 1 时的目标点话题，转发到 goal_pose
    ---话题 initialpose：重新定位以后清空代价地图。之前按错误的位置标上去的障碍物，只有再看到那里时才会消掉，
       会把车道、通道堵住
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

        initial_pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
            "initialpose", 1, std::bind(&Nav2Bridge::initial_pose_cb, this, std::placeholders::_1));
        clear_global_client_ =
            this->create_client<ClearEntireCostmap>("global_costmap/clear_entirely_global_costmap");
        clear_local_client_ = this->create_client<ClearEntireCostmap>("local_costmap/clear_entirely_local_costmap");
        // 等定位节点用上新的位姿再清，平时不走
        clear_timer_ = this->create_wall_timer(1s, std::bind(&Nav2Bridge::on_clear_timer, this));
        clear_timer_->cancel();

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

    void initial_pose_cb(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr)
    {
        clear_timer_->reset();
    }

    void on_clear_timer()
    {
        clear_timer_->cancel();
        for (const auto& client : {clear_global_client_, clear_local_client_})
        {
            // Nav2 还没激活时代价地图是空的，不用清
            if (client->service_is_ready())
            {
                client->async_send_request(std::make_shared<ClearEntireCostmap::Request>(),
                                           [this](rclcpp::Client<ClearEntireCostmap>::SharedFuture)
                                           {
                                               RCLCPP_INFO(this->get_logger(), "Clear a costmap after relocation.");
                                           });
            }
        }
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
    rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
    rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_global_client_;
    rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_local_client_;
    rclcpp::TimerBase::SharedPtr clear_timer_;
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
