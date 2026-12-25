#include "rclcpp/rclcpp.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/videoio.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "sensor_msgs/msg/image.hpp"

#include <ctime>
#include <filesystem>

/*
    行车记录仪：把前置相机的画面录成 mp4，左上角叠加时间和车速
    ---正在录的文件叫 ongoing.mp4，录满 video_duration 秒或者退出时改名为 video_<开始时间>.mp4
*/
class VideoRecorder: public rclcpp::Node
{
public:
    VideoRecorder(const std::string& name): Node(name)
    {
        RCLCPP_INFO(this->get_logger(), "This is a VideoRecorder.");
        duration = this->declare_parameter("video_duration", 300);
        fps = this->declare_parameter("video_fps", 10.0);
        save_dir = this->declare_parameter("save_dir", "");
        if (save_dir.empty())
        {
            const char* home = std::getenv("HOME");
            save_dir = std::string(home ? home : "/tmp") + "/xju_data/video";
        }
        std::error_code error;
        std::filesystem::create_directories(save_dir, error);
        if (error)
        {
            RCLCPP_ERROR(this->get_logger(), "Create %s failed: %s", save_dir.c_str(), error.message().c_str());
        }

        // 一帧图像 2.8 MB，用 best effort 订阅会丢掉一大半。相机驱动本身按 best effort 发布时，要把 reliable 设成 false
        rclcpp::QoS image_qos(1);
        if (!this->declare_parameter("reliable", true))
        {
            image_qos.best_effort();
        }
        image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
            "camera_front/image", image_qos, std::bind(&VideoRecorder::image_cb, this, std::placeholders::_1));
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "odom", 10, std::bind(&VideoRecorder::odom_cb, this, std::placeholders::_1));
        // 录像按真实时间走，所以用 wall_timer
        timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / fps),
                                         std::bind(&VideoRecorder::on_timer, this));
    }

    ~VideoRecorder()
    {
        close_writer();
    }

private:
    void image_cb(const sensor_msgs::msg::Image::ConstSharedPtr msg)
    {
        try
        {
            // OpenCV 写视频要 BGR
            image = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8)->image;
        }
        catch(const cv_bridge::Exception& e)
        {
            RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Wrong: %s", e.what());
        }
    }

    void odom_cb(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        speed = msg->twist.twist.linear.x;
    }

    void on_timer()
    {
        if (image.empty())
        {
            return;
        }
        const auto now = std::chrono::steady_clock::now();
        if (writer.isOpened() && std::chrono::duration<double>(now - start_time).count() > duration)
        {
            close_writer();
        }
        if (!writer.isOpened() && !open_writer())
        {
            return;
        }

        cv::Mat frame = image.clone();
        char text[64];
        snprintf(text, sizeof(text), "speed: %.2fm/s", speed);
        const cv::Scalar white(255, 255, 255);
        cv::putText(frame, "time: " + time_string("%Y-%m-%d %H:%M:%S"), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 1,
                    white, 2, cv::LINE_AA);
        cv::putText(frame, text, cv::Point(10, 60), cv::FONT_HERSHEY_SIMPLEX, 1, white, 2, cv::LINE_AA);
        writer.write(frame);
    }

    bool open_writer()
    {
        // 画面大小以收到的图像为准
        if (!writer.open(save_dir + "/ongoing.mp4", cv::VideoWriter::fourcc('m', 'p', '4', 'v'), fps, image.size()))
        {
            RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Open %s/ongoing.mp4 failed!",
                                  save_dir.c_str());
            return false;
        }
        start_time = std::chrono::steady_clock::now();
        start_string = time_string("%Y%m%d_%H%M%S");
        return true;
    }

    void close_writer()
    {
        if (!writer.isOpened())
        {
            return;
        }
        writer.release();
        const std::string file = save_dir + "/video_" + start_string + ".mp4";
        std::error_code error;
        std::filesystem::rename(save_dir + "/ongoing.mp4", file, error);
        if (error)
        {
            RCLCPP_ERROR(this->get_logger(), "Rename failed: %s", error.message().c_str());
            return;
        }
        RCLCPP_INFO(this->get_logger(), "Save video to %s.", file.c_str());
    }

    static std::string time_string(const char* format)
    {
        const std::time_t now = std::time(nullptr);
        char buffer[32];
        std::strftime(buffer, sizeof(buffer), format, std::localtime(&now));
        return buffer;
    }

    int duration;
    double fps;
    std::string save_dir;
    double speed = 0.0;
    cv::Mat image;
    cv::VideoWriter writer;
    std::chrono::steady_clock::time_point start_time;
    std::string start_string;

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<VideoRecorder>("video_recorder"));
    rclcpp::shutdown();
    return 0;
}
