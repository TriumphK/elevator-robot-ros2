#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <memory>
#include <thread>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "xju_pnc/goal_tracker.hpp"

using namespace std::chrono_literals;
using nav2_msgs::action::NavigateToPose;
using xju_pnc::GoalStatus;
using xju_pnc::GoalTracker;

/*
    用三种动作服务器检查 GoalTracker：正常的、不答复的、不给结果的
*/
class GoalTrackerTest: public testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite()
    {
        rclcpp::shutdown();
    }

    // 一直处理消息，直到条件成立或者超时
    bool spin_until(rclcpp::Executor& executor, const std::function<bool()>& condition,
                    std::chrono::duration<double> limit = 10s)
    {
        const auto start = std::chrono::steady_clock::now();
        while (std::chrono::steady_clock::now() - start < limit)
        {
            if (condition())
            {
                return true;
            }
            executor.spin_some();
            std::this_thread::sleep_for(5ms);
        }
        return false;
    }
};

// 正常的动作服务器，记录收到了几次取消
class Server: public rclcpp::Node
{
public:
    using GoalHandle = rclcpp_action::ServerGoalHandle<NavigateToPose>;

    Server(const std::string& name, const std::string& action): Node(name)
    {
        server_ = rclcpp_action::create_server<NavigateToPose>(
            this, action,
            [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const NavigateToPose::Goal> goal)
            {
                return goal->pose.header.frame_id == "map" ? rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE
                                                           : rclcpp_action::GoalResponse::REJECT;
            },
            [this](const std::shared_ptr<GoalHandle>)
            {
                ++cancel_num;
                return rclcpp_action::CancelResponse::ACCEPT;
            },
            [this](const std::shared_ptr<GoalHandle> handle)
            {
                goal_handle = handle;
            });
    }

    int cancel_num = 0;
    std::shared_ptr<GoalHandle> goal_handle;

private:
    rclcpp_action::Server<NavigateToPose>::SharedPtr server_;
};

NavigateToPose::Goal make_goal(const std::string& frame = "map")
{
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = frame;
    return goal;
}

TEST_F(GoalTrackerTest, normal_goal)
{
    auto node = std::make_shared<rclcpp::Node>("client_normal");
    auto server = std::make_shared<Server>("server_normal", "normal");
    GoalTracker<NavigateToPose> tracker(node.get(), "normal", 0.5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(server);
    ASSERT_TRUE(spin_until(executor, [&] { return tracker.is_ready(); }));
    EXPECT_EQ(tracker.get_status(), GoalStatus::NONE);

    // 执行的时间比 timeout 长，不能误判
    tracker.send_goal(make_goal());
    ASSERT_TRUE(spin_until(executor, [&] { return server->goal_handle != nullptr; }));
    EXPECT_FALSE(spin_until(executor, [&] { return tracker.get_status() != GoalStatus::ACTIVE; }, 1.5s));
    server->goal_handle->succeed(std::make_shared<NavigateToPose::Result>());
    EXPECT_TRUE(spin_until(executor, [&] { return tracker.get_status() == GoalStatus::SUCCEEDED; }));

    // 被拒绝
    tracker.send_goal(make_goal("nowhere"));
    EXPECT_TRUE(spin_until(executor, [&] { return tracker.get_status() == GoalStatus::FAILED; }));

    // 中途取消
    server->goal_handle.reset();
    tracker.send_goal(make_goal());
    ASSERT_TRUE(spin_until(executor, [&] { return server->goal_handle != nullptr; }));
    spin_until(executor, [] { return false; }, 0.2s);
    tracker.cancel_goal();
    EXPECT_EQ(tracker.get_status(), GoalStatus::NONE);
    EXPECT_TRUE(spin_until(executor, [&] { return server->cancel_num == 1; }));
    server->goal_handle->canceled(std::make_shared<NavigateToPose::Result>());
}

// 服务端不答复：判失败，并且不能把目标留在服务端
TEST_F(GoalTrackerTest, no_response)
{
    auto node = std::make_shared<rclcpp::Node>("client_silent");
    auto server = std::make_shared<Server>("server_silent", "silent");
    GoalTracker<NavigateToPose> tracker(node.get(), "silent", 0.5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    ASSERT_TRUE(spin_until(executor, [&] { return tracker.is_ready(); }));

    tracker.send_goal(make_goal());
    EXPECT_EQ(tracker.get_status(), GoalStatus::ACTIVE);
    EXPECT_TRUE(spin_until(executor, [&] { return tracker.get_status() == GoalStatus::FAILED; }, 3s));

    // 服务端这时才缓过来，收下的目标要被取消，迟到的答复也不能改变状态
    executor.add_node(server);
    EXPECT_TRUE(spin_until(executor, [&] { return server->cancel_num > 0; }));
    EXPECT_EQ(tracker.get_status(), GoalStatus::FAILED);
    ASSERT_NE(server->goal_handle, nullptr);
    server->goal_handle->canceled(std::make_shared<NavigateToPose::Result>());
}

// 目标已经结束，但是结果没有送到：按状态话题来
TEST_F(GoalTrackerTest, lost_result)
{
    using Impl = NavigateToPose::Impl;
    auto node = std::make_shared<rclcpp::Node>("client_lost");
    auto server = std::make_shared<rclcpp::Node>("server_lost");
    unique_identifier_msgs::msg::UUID uuid;
    int goal_num = 0;
    auto goal_service = server->create_service<Impl::SendGoalService>(
        "lost/_action/send_goal",
        [&](const Impl::SendGoalService::Request::SharedPtr request, Impl::SendGoalService::Response::SharedPtr response)
        {
            uuid = request->goal_id;
            response->accepted = true;
            ++goal_num;
        });
    auto result_service = server->create_service<Impl::GetResultService>(
        "lost/_action/get_result",
        [](const std::shared_ptr<rmw_request_id_t>, const Impl::GetResultService::Request::SharedPtr)
        {
            // 收到请求，但是不答复
        });
    auto cancel_service = server->create_service<Impl::CancelGoalService>(
        "lost/_action/cancel_goal",
        [](const Impl::CancelGoalService::Request::SharedPtr, Impl::CancelGoalService::Response::SharedPtr) {});
    auto feedback_pub = server->create_publisher<Impl::FeedbackMessage>("lost/_action/feedback", 10);
    auto status_pub =
        server->create_publisher<Impl::GoalStatusMessage>("lost/_action/status", rclcpp::QoS(1).transient_local());

    GoalTracker<NavigateToPose> tracker(node.get(), "lost", 0.5);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(server);
    ASSERT_TRUE(spin_until(executor, [&] { return tracker.is_ready(); }));

    for (const bool succeeded : {true, false})
    {
        const int last_num = goal_num;
        tracker.send_goal(make_goal());
        ASSERT_TRUE(spin_until(executor, [&] { return goal_num > last_num; }));
        EXPECT_FALSE(spin_until(executor, [&] { return tracker.get_status() != GoalStatus::ACTIVE; }, 1.0s));

        Impl::GoalStatusMessage msg;
        msg.status_list.resize(1);
        msg.status_list[0].goal_info.goal_id = uuid;
        msg.status_list[0].status = succeeded ? rclcpp_action::GoalStatus::STATUS_SUCCEEDED
                                              : rclcpp_action::GoalStatus::STATUS_ABORTED;
        status_pub->publish(msg);
        EXPECT_TRUE(spin_until(executor, [&] { return tracker.get_status() != GoalStatus::ACTIVE; }, 3s));
        EXPECT_EQ(tracker.get_status(), succeeded ? GoalStatus::SUCCEEDED : GoalStatus::FAILED);
    }
}
