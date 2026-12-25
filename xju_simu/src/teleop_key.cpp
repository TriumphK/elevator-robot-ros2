#include <termios.h>
#include <unistd.h>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

/*
    终端键盘遥控，对应原来的 teleop_key。按键后速度一直保持，按 s 或空格停车
*/
class TeleopKey: public rclcpp::Node
{
public:
    TeleopKey(const std::string& name):
        Node(name),
        target_linear(0.0),
        target_angular(0.0),
        control_linear(0.0),
        control_angular(0.0)
    {
        RCLCPP_INFO(this->get_logger(), "This is a TeleopKey.");
        this->declare_parameter("max_linear", 1.0);
        this->declare_parameter("max_angular", 0.5);
        this->declare_parameter("linear_step", 0.1);
        this->declare_parameter("angular_step", 0.1);
        max_linear = this->get_parameter("max_linear").as_double();
        max_angular = this->get_parameter("max_angular").as_double();
        linear_step = this->get_parameter("linear_step").as_double();
        angular_step = this->get_parameter("angular_step").as_double();

        twist_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
        timer_ = this->create_wall_timer(100ms, std::bind(&TeleopKey::on_timer, this));
        // Ctrl-C 之后上下文会关闭，所以停车指令要赶在关闭之前发
        this->get_node_base_interface()->get_context()->add_pre_shutdown_callback(std::bind(&TeleopKey::stop, this));

        // 终端改成不回显、不等回车
        is_terminal = tcgetattr(STDIN_FILENO, &old_settings) == 0;
        if (is_terminal)
        {
            termios settings = old_settings;
            settings.c_lflag &= ~(ICANON | ECHO);
            settings.c_cc[VMIN] = 0;
            settings.c_cc[VTIME] = 0;
            tcsetattr(STDIN_FILENO, TCSANOW, &settings);
        }
        else
        {
            RCLCPP_ERROR(this->get_logger(), "stdin is not a terminal, please use ros2 run in a terminal.");
        }
        print_help();
    }

    ~TeleopKey()
    {
        if (is_terminal)
        {
            tcsetattr(STDIN_FILENO, TCSANOW, &old_settings);
        }
    }

private:
    void on_timer()
    {
        char key = 0;
        while (is_terminal && read(STDIN_FILENO, &key, 1) == 1)
        {
            handle_key(key);
        }

        // 每次最多变化半个步长，避免急加速
        control_linear = ramp(control_linear, target_linear, linear_step / 2.0);
        control_angular = ramp(control_angular, target_angular, angular_step / 2.0);
        geometry_msgs::msg::Twist twist;
        twist.linear.x = control_linear;
        twist.angular.z = control_angular;
        twist_pub_->publish(twist);
    }

    void handle_key(char key)
    {
        switch (key)
        {
            case 'w':
                target_linear = std::min(target_linear + linear_step, max_linear);
                break;
            case 'x':
                target_linear = std::max(target_linear - linear_step, -max_linear);
                break;
            case 'a':
                target_angular = std::min(target_angular + angular_step, max_angular);
                break;
            case 'd':
                target_angular = std::max(target_angular - angular_step, -max_angular);
                break;
            case 's':
            case ' ':
                target_linear = target_angular = control_linear = control_angular = 0.0;
                break;
            default:
                return;
        }
        printf("linear %.2f m/s  angular %.2f rad/s\n", target_linear, target_angular);
        fflush(stdout);
    }

    double ramp(double current, double target, double step)
    {
        return target > current ? std::min(target, current + step) : std::max(target, current - step);
    }

    void stop()
    {
        twist_pub_->publish(geometry_msgs::msg::Twist());
    }

    void print_help()
    {
        printf(
            "\n---------------------------\n"
            "        w\n"
            "   a    s    d\n"
            "        x\n\n"
            "w/x : 前进 / 后退 加速\n"
            "a/d : 左转 / 右转 加速\n"
            "s 或空格 : 停车\n"
            "Ctrl-C 退出\n"
            "---------------------------\n");
        fflush(stdout);
    }

    double max_linear, max_angular, linear_step, angular_step;
    double target_linear, target_angular, control_linear, control_angular;
    bool is_terminal;
    termios old_settings;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr twist_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TeleopKey>("teleop_key"));
    rclcpp::shutdown();
    return 0;
}
