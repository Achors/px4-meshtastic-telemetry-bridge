
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>

class CameraPublisher : public rclcpp::Node
{
public:
    CameraPublisher()
        : Node("camera_publisher")
    {
        publisher_ = this->create_publisher<sensor_msgs::msg::Image>(
            "/camera/image_raw",
            rclcpp::SensorDataQoS()
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Connecting to camera stream..."
        );

        camera_.open(
            "tcp://127.0.0.1:8888",
            cv::CAP_FFMPEG
        );

        if (!camera_.isOpened()) {
            throw std::runtime_error(
                "Could not open camera TCP stream"
            );
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Camera stream connected."
        );

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1),
            std::bind(&CameraPublisher::publish_frame, this)
        );
    }

private:
    void publish_frame()
    {
        cv::Mat frame;

        if (!camera_.read(frame) || frame.empty()) {
            RCLCPP_WARN(
                this->get_logger(),
                "Could not read camera frame"
            );
            return;
        }

        std_msgs::msg::Header header;
        header.stamp = this->now();
        header.frame_id = "camera_optical_frame";

        auto message = cv_bridge::CvImage(
            header,
            "bgr8",
            frame
        ).toImageMsg();

        publisher_->publish(*message);
    }

    cv::VideoCapture camera_;

    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;

    rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    try {
        auto node = std::make_shared<CameraPublisher>();
        rclcpp::spin(node);
    }
    catch (const std::exception &e) {
        RCLCPP_ERROR(
            rclcpp::get_logger("camera_publisher"),
            "%s",
            e.what()
        );
    }

    rclcpp::shutdown();
    return 0;
}
