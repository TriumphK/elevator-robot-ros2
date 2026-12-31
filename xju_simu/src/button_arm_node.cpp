#include <algorithm>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ros_gz_interfaces/msg/float32_array.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/int32.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "xju_interfaces/action/press_button.hpp"

using namespace std::chrono_literals;
using PressButton = xju_interfaces::action::PressButton;
using GoalHandle = rclcpp_action::ServerGoalHandle<PressButton>;

/*
    仿真里代替机械臂的节点：动作 press_button，把电梯的按钮按下去
    ---按机器人的真实位置检查：正对着面板那面墙，离墙的距离、左右的偏差都够得着，车停稳了，才按得到
    ---伸手的地方有人就缩回来，报告失败，不碰到人
    ---按一次要几秒：伸出、按下、收回。miss_every 让它每隔几次按空一次，用来检查重试
    ---装上真的机械臂以后，由它自己的程序提供同名的动作，这个节点就不用启动了
*/
class ButtonArm: public rclcpp::Node
{
    struct Point
    {
        double x = 0.0;
        double y = 0.0;
    };

public:
    ButtonArm(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a ButtonArm.");
        floors = this->declare_parameter("floors", std::vector<std::string>{"F1", "F2", "F3", "F4", "F5"});
        heights = this->declare_parameter("floor_heights", std::vector<double>{0.0, 4.5, 8.1, 11.7, 15.3});
        elevator_pose = this->declare_parameter("elevator_pose", std::vector<double>{8.0, 0.0, 3.1416});
        cabin_size = this->declare_parameter("cabin_size", 1.6);
        // 面板的位置，电梯坐标系：原点是轿厢中心，x 朝门外，y 朝左。厅外的在门那面墙上，轿厢里的在侧壁上，或者在门旁边
        hall_panel = this->declare_parameter("hall_panel", std::vector<double>{1.10, 0.75});
        cabin_panel = this->declare_parameter("cabin_panel", std::getenv("DOOR_PANEL") ? std::vector<double>{0.78, -0.62} : std::vector<double>{0.35, -0.80});
        reach = this->declare_parameter("reach", std::vector<double>{0.25, 0.90});
        max_offset = this->declare_parameter("max_offset", std::getenv("MAX_OFFSET") ? std::atof(std::getenv("MAX_OFFSET")) : 0.5);
        max_angle = this->declare_parameter("max_angle", std::getenv("MAX_ANGLE") ? std::atof(std::getenv("MAX_ANGLE")) : 0.4);
        person_distance = this->declare_parameter("person_distance", 0.35);
        extend_time = this->declare_parameter("extend_time", 1.5);
        press_time = this->declare_parameter("press_time", 0.5);
        retract_time = this->declare_parameter("retract_time", 1.0);
        miss_every = this->declare_parameter("miss_every", 0);

        press_pub_ = this->create_publisher<std_msgs::msg::Int32>("elevator_sim/press", 10);
        open_pub_ = this->create_publisher<std_msgs::msg::Empty>("elevator_sim/open_door", 10);
        close_pub_ = this->create_publisher<std_msgs::msg::Empty>("elevator_sim/close_door", 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "sim/odom", 10, std::bind(&ButtonArm::odom_cb, this, std::placeholders::_1));
        state_sub_ = this->create_subscription<ros_gz_interfaces::msg::Float32Array>(
            "elevator_sim/state", 10, std::bind(&ButtonArm::state_cb, this, std::placeholders::_1));
        people_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
            "elevator_sim/people", 10, std::bind(&ButtonArm::people_cb, this, std::placeholders::_1));
        server_ = rclcpp_action::create_server<PressButton>(
            this, "press_button",
            std::bind(&ButtonArm::handle_goal, this, std::placeholders::_1, std::placeholders::_2),
            [](const std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
            std::bind(&ButtonArm::handle_accepted, this, std::placeholders::_1));
        timer_ = rclcpp::create_timer(this, this->get_clock(), 50ms, std::bind(&ButtonArm::on_timer, this));
    }

private:
    // ---------- 动作服务 ----------
    rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID&,
                                            std::shared_ptr<const PressButton::Goal> goal)
    {
        if (goal_handle || (!is_hall_button(goal->button) && !is_cabin_button(goal->button)))
        {
            RCLCPP_WARN(this->get_logger(), "Reject the button %s.", goal->button.c_str());
            return rclcpp_action::GoalResponse::REJECT;
        }
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    void handle_accepted(const std::shared_ptr<GoalHandle> handle)
    {
        goal_handle = handle;
        start_time = this->now();
        pressed = missed = false;
        stage.clear();
        start_position = robot;
    }

    void on_timer()
    {
        if (!goal_handle)
        {
            return;
        }
        const std::string& button = goal_handle->get_goal()->button;
        const double time = (this->now() - start_time).seconds();
        if (goal_handle->is_canceling())
        {
            finish(false, "canceled");
            return;
        }
        if (time < extend_time + press_time)
        {
            const std::string problem = check(button);
            if (!problem.empty())
            {
                finish(false, problem);
                return;
            }
        }
        if (time < extend_time)
        {
            set_stage("extend");
        }
        else if (time < extend_time + press_time)
        {
            set_stage("press");
        }
        else if (time < extend_time + press_time + retract_time)
        {
            if (!pressed)
            {
                pressed = true;
                missed = miss_every > 0 && ++press_count % miss_every == 0;
                if (!missed)
                {
                    press(button);
                }
            }
            set_stage("retract");
        }
        else
        {
            finish(!missed, missed ? "the button light is off" : "pressed");
        }
    }

    void finish(bool success, const std::string& message)
    {
        auto result = std::make_shared<PressButton::Result>();
        result->success = success;
        result->message = message;
        RCLCPP_INFO(this->get_logger(), "Button %s, %s.", goal_handle->get_goal()->button.c_str(), message.c_str());
        if (goal_handle->is_canceling())
        {
            goal_handle->canceled(result);
        }
        else if (success)
        {
            goal_handle->succeed(result);
        }
        else
        {
            goal_handle->abort(result);
        }
        goal_handle.reset();
    }

    void set_stage(const std::string& value)
    {
        if (value != stage)
        {
            stage = value;
            auto feedback = std::make_shared<PressButton::Feedback>();
            feedback->stage = value;
            goal_handle->publish_feedback(feedback);
        }
    }

    // ---------- 按钮 ----------
    static bool is_hall_button(const std::string& button)
    {
        return button == "up" || button == "down";
    }

    bool is_cabin_button(const std::string& button) const
    {
        return button == "open" || button == "close" || std::find(floors.begin(), floors.end(), button) != floors.end();
    }

    void press(const std::string& button)
    {
        std_msgs::msg::Int32 floor;
        if (button == "open")
        {
            open_pub_->publish(std_msgs::msg::Empty());
        }
        else if (button == "close")
        {
            close_pub_->publish(std_msgs::msg::Empty());
        }
        else if (is_hall_button(button))
        {
            // 仿真的电梯不分上下，呼梯就是让它来这一层
            floor.data = robot_floor;
            press_pub_->publish(floor);
        }
        else
        {
            floor.data = static_cast<int>(std::find(floors.begin(), floors.end(), button) - floors.begin());
            press_pub_->publish(floor);
        }
    }

    // 现在能不能按到，能就返回空的，不能就返回原因
    std::string check(const std::string& button) const
    {
        const bool hall = is_hall_button(button);
        const Point panel = hall ? Point{hall_panel[0], hall_panel[1]} : Point{cabin_panel[0], cabin_panel[1]};
        if (hall == is_in_cabin())
        {
            return hall ? "the robot is in the cabin" : "the robot is not in the cabin";
        }
        // 正对着墙停：沿墙的法线离墙多远，左右偏多少，车头偏多少
        const Point side{0.0, panel.y < 0.0 ? 1.0 : -1.0};
        const Point normal = hall ? Point{1.0, 0.0} : panel.x > std::fabs(panel.y) ? Point{-1.0, 0.0} : side;
        const double dx = panel.x - robot.x;
        const double dy = panel.y - robot.y;
        const double distance = -(dx * normal.x + dy * normal.y);
        const double offset = std::fabs(dx * normal.y - dy * normal.x);
        const double angle = std::atan2(-normal.y, -normal.x) - yaw;
        if (distance < reach[0] || distance > reach[1] || offset > max_offset)
        {
            char text[100];
            std::snprintf(text, sizeof(text), "the panel is out of reach, %.2f m away, %.2f m aside", distance, offset);
            return text;
        }
        if (std::fabs(std::atan2(std::sin(angle), std::cos(angle))) > max_angle)
        {
            return "the robot does not face the panel";
        }
        if (speed > 0.05 || std::hypot(robot.x - start_position.x, robot.y - start_position.y) > 0.05)
        {
            return "the robot is moving";
        }
        for (const auto& person : people)
        {
            // 人离机械臂伸出去的这条线多远
            const double u =
                std::clamp(((person.x - robot.x) * dx + (person.y - robot.y) * dy) / (dx * dx + dy * dy), 0.0, 1.0);
            if (std::hypot(person.x - robot.x - u * dx, person.y - robot.y - u * dy) < person_distance)
            {
                return "someone is in the way";
            }
        }
        return "";
    }

    // ---------- 真实的位置 ----------
    // 世界坐标换到电梯坐标系
    Point to_elevator(double x, double y) const
    {
        const double dx = x - elevator_pose[0];
        const double dy = y - elevator_pose[1];
        const double c = std::cos(elevator_pose[2]);
        const double s = std::sin(elevator_pose[2]);
        return {c * dx + s * dy, -s * dx + c * dy};
    }

    bool is_in_cabin() const
    {
        return std::max(std::fabs(robot.x), std::fabs(robot.y)) < cabin_size / 2.0;
    }

    // 只有平面上的位置，没有高度：在轿厢里就是电梯所在的楼层，出去以后不变
    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        const auto& pose = msg->pose.pose;
        robot = to_elevator(pose.position.x, pose.position.y);
        yaw = tf2::getYaw(pose.orientation) - elevator_pose[2];
        speed = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
        if (is_in_cabin())
        {
            robot_floor = elevator_floor;
        }
    }

    void state_cb(const ros_gz_interfaces::msg::Float32Array::ConstSharedPtr msg)
    {
        if (msg->data.size() >= 4)
        {
            cabin_height = msg->data[0];
            elevator_floor =
                std::clamp(static_cast<int>(std::lround(msg->data[3])), 0, static_cast<int>(heights.size()) - 1);
        }
    }

    void people_cb(const geometry_msgs::msg::PoseArray::ConstSharedPtr msg)
    {
        const double height = is_in_cabin() ? cabin_height : heights[robot_floor];
        people.clear();
        for (const auto& pose : msg->poses)
        {
            if (std::fabs(pose.position.z - height) < 1.5) // 同一层的
            {
                people.push_back(to_elevator(pose.position.x, pose.position.y));
            }
        }
    }

    std::vector<std::string> floors;
    std::vector<double> heights;
    std::vector<double> elevator_pose;
    double cabin_size;
    std::vector<double> hall_panel;
    std::vector<double> cabin_panel;
    std::vector<double> reach; // base_link 离面板那面墙最近、最远多少能按到
    double max_offset;         // 左右最多偏多少
    double max_angle;          // 车头最多偏多少
    double person_distance;
    double extend_time;
    double press_time;
    double retract_time;
    int miss_every;

    // 机器人和乘客，电梯坐标系
    Point robot;
    double yaw = 0.0;
    double speed = 0.0;
    int robot_floor = 0;
    int elevator_floor = 0;
    double cabin_height = 0.0;
    std::vector<Point> people;

    std::shared_ptr<GoalHandle> goal_handle;
    rclcpp::Time start_time{0, 0, RCL_ROS_TIME};
    Point start_position;
    std::string stage;
    bool pressed = false;
    bool missed = false;
    int press_count = 0;

    rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr press_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr open_pub_;
    rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr close_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<ros_gz_interfaces::msg::Float32Array>::SharedPtr state_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr people_sub_;
    rclcpp_action::Server<PressButton>::SharedPtr server_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ButtonArm>("button_arm"));
    rclcpp::shutdown();
    return 0;
}
