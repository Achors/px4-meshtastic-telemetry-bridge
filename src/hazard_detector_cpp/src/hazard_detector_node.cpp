
#include <chrono>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>

class HazardDetector : public rclcpp::Node
{
public:
    HazardDetector()
        : Node("hazard_detector")
    {
        subscription_ =
            this->create_subscription<sensor_msgs::msg::Image>(
                "/camera/image_raw",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &HazardDetector::image_callback,
                    this,
                    std::placeholders::_1
                )
            );

        RCLCPP_INFO(
            this->get_logger(),
            "Hazard detector started. Waiting for camera images..."
        );
    }

private:

    void image_callback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            // Convert ROS image message into an OpenCV image.
            cv::Mat frame = cv_bridge::toCvCopy(
                msg,
                "bgr8"
            )->image;

            // Basic image information.
            int width = frame.cols;
            int height = frame.rows;

            // Count received frames.
            frame_count_++;

            // Log once every 30 frames to avoid flooding the terminal.
            if (frame_count_ % 30 == 0) {
                RCLCPP_INFO(
                    this->get_logger(),
                    "Received %zu frames. Image size: %d x %d",
                    frame_count_,
                    width,
                    height
                );
            }

            // Hazard detection logic will be added here.

        }
        catch (const cv_bridge::Exception &e) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Image conversion failed: %s",
                e.what()
            );
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr
        subscription_;

    size_t frame_count_ = 0;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<HazardDetector>();

    rclcpp::spin(node);

    rclcpp::shutdown();

    return 0;
}
