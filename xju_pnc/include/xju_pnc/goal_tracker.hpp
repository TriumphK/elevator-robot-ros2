#pragma once

#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

namespace xju_pnc
{
enum class GoalStatus
{
    NONE,
    ACTIVE,
    SUCCEEDED,
    FAILED
};

/*
    动作客户端的小封装，用起来和 ROS 1 的 SimpleActionClient 差不多：同一时间只管最新的一个目标
    ---每个目标有一个序号，被取消或者被顶替的目标，之后再来的回复都不理会
    ---电脑很忙时，服务的答复偶尔会丢。目标发出去以后没有答复、已经结束却没有收到结果，过了 timeout 秒都会给出结论，不会一直等
*/
template <typename ActionT>
class GoalTracker
{
public:
    using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

    GoalTracker(rclcpp::Node* node, const std::string& name, double timeout = 5.0)
    : name(name), logger(node->get_logger()), timeout(timeout)
    {
        client_ = rclcpp_action::create_client<ActionT>(node, name);
    }

    bool is_ready() const
    {
        return client_->action_server_is_ready();
    }

    // 要定时调用，超时在这里判断
    GoalStatus get_status()
    {
        if (status != GoalStatus::ACTIVE)
        {
            return status;
        }
        const auto now = std::chrono::steady_clock::now();
        if (!goal_handle)
        {
            if (now - last_active_time > timeout)
            {
                RCLCPP_ERROR(logger, "%s does not respond.", name.c_str());
                cancel_goal();
                status = GoalStatus::FAILED;
            }
            return status;
        }

        const int8_t server_status = goal_handle->get_status();
        const bool succeeded = server_status == rclcpp_action::GoalStatus::STATUS_SUCCEEDED;
        if (!succeeded && server_status != rclcpp_action::GoalStatus::STATUS_CANCELED &&
            server_status != rclcpp_action::GoalStatus::STATUS_ABORTED)
        {
            last_active_time = now;
        }
        else if (now - last_active_time > timeout)
        {
            // 状态话题里已经结束了，以它为准
            RCLCPP_WARN(logger, "%s is finished, but the result is lost.", name.c_str());
            status = succeeded ? GoalStatus::SUCCEEDED : GoalStatus::FAILED;
            ++goal_id;
            goal_handle.reset();
        }
        return status;
    }

    void send_goal(const typename ActionT::Goal& goal)
    {
        const uint64_t id = ++goal_id;
        goal_handle.reset();
        if (!is_ready())
        {
            RCLCPP_ERROR(logger, "Action server %s is not ready.", name.c_str());
            status = GoalStatus::FAILED;
            return;
        }
        status = GoalStatus::ACTIVE;
        last_active_time = std::chrono::steady_clock::now();
        typename rclcpp_action::Client<ActionT>::SendGoalOptions options;
        options.goal_response_callback =
            std::bind(&GoalTracker::goal_response_callback, this, id, std::placeholders::_1);
        options.result_callback = std::bind(&GoalTracker::result_callback, this, id, std::placeholders::_1);
        client_->async_send_goal(goal, options);
    }

    void cancel_goal()
    {
        if (status == GoalStatus::ACTIVE && goal_handle)
        {
            client_->async_cancel_goal(goal_handle);
        }
        else if (status == GoalStatus::ACTIVE)
        {
            // 还没有收到答复，没法单独取消这一个
            client_->async_cancel_all_goals();
        }
        ++goal_id;
        goal_handle.reset();
        status = GoalStatus::NONE;
    }

private:
    void goal_response_callback(uint64_t id, typename GoalHandle::SharedPtr handle)
    {
        if (id != goal_id)
        {
            // 服务端还没答复就取消了，现在补上取消请求
            if (handle)
            {
                client_->async_cancel_goal(handle);
            }
            return;
        }
        if (!handle)
        {
            RCLCPP_WARN(logger, "%s rejected the goal.", name.c_str());
            status = GoalStatus::FAILED;
            return;
        }
        goal_handle = handle;
        last_active_time = std::chrono::steady_clock::now();
    }

    void result_callback(uint64_t id, const typename GoalHandle::WrappedResult& result)
    {
        if (id != goal_id)
        {
            return;
        }
        status = result.code == rclcpp_action::ResultCode::SUCCEEDED ? GoalStatus::SUCCEEDED : GoalStatus::FAILED;
        RCLCPP_INFO(logger, "%s %s.", name.c_str(), status == GoalStatus::SUCCEEDED ? "succeeded" : "failed");
        goal_handle.reset();
    }

    std::string name;
    rclcpp::Logger logger;
    std::chrono::duration<double> timeout;
    std::chrono::steady_clock::time_point last_active_time;
    uint64_t goal_id = 0;
    GoalStatus status = GoalStatus::NONE;
    typename GoalHandle::SharedPtr goal_handle;
    typename rclcpp_action::Client<ActionT>::SharedPtr client_;
};
} // namespace xju_pnc
