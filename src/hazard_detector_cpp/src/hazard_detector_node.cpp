
#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/bool.hpp>
#include <cv_bridge/cv_bridge.h>

#include <opencv2/opencv.hpp>

using namespace std::chrono_literals;

class HazardDetector : public rclcpp::Node
{
public:
    HazardDetector()
        : Node("hazard_detector")
    {
        // Publishes true when a red object is detected.
        hazard_publisher_ =
            this->create_publisher<std_msgs::msg::Bool>(
                "/vision/hazard_detected", 10);

        // Receives camera images.
        image_subscription_ =
            this->create_subscription<sensor_msgs::msg::Image>(
                "/camera/image_raw",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &HazardDetector::image_callback,
                    this,
                    std::placeholders::_1));

        RCLCPP_INFO(
            this->get_logger(),
            "Hazard detector started. Looking for red objects...");
    }

private:
    void image_callback(
        const sensor_msgs::msg::Image::SharedPtr msg)
    {
        try {
            cv::Mat frame =
                cv_bridge::toCvCopy(msg, "bgr8")->image;

            // Convert image from BGR to HSV.
            cv::Mat hsv;
            cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

            // Red appears at both ends of the HSV hue range.
            cv::Mat red_low;
            cv::Mat red_high;
            cv::Mat red_mask;

            cv::inRange(
                hsv,
                cv::Scalar(0, 100, 100),
                cv::Scalar(10, 255, 255),
                red_low);

            cv::inRange(
                hsv,
                cv::Scalar(160, 100, 100),
                cv::Scalar(179, 255, 255),
                red_high);

            cv::bitwise_or(red_low, red_high, red_mask);

            // Remove tiny isolated red pixels.
            cv::erode(red_mask, red_mask, cv::Mat(), cv::Point(-1, -1), 1);
            cv::dilate(red_mask, red_mask, cv::Mat(), cv::Point(-1, -1), 2);

            // Count red pixels.
            int red_pixels = cv::countNonZero(red_mask);

            // Detection threshold: at least 500 red pixels.
            bool hazard_detected = red_pixels >= 500;

            // Publish the detection result.
            std_msgs::msg::Bool event;
            event.data = hazard_detected;
            hazard_publisher_->publish(event);

            // Log only when a hazard is detected.
            if (hazard_detected && !previous_detection_) {
                RCLCPP_WARN(
                    this->get_logger(),
                    "RED OBJECT DETECTED! Red pixels: %d",
                    red_pixels);
            }

            previous_detection_ = hazard_detected;
        }
        catch (const cv_bridge::Exception &e) {
            RCLCPP_ERROR(
                this->get_logger(),
                "Image conversion failed: %s",
                e.what());
        }
    }

    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr
        image_subscription_;

    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr
        hazard_publisher_;

    bool previous_detection_ = false;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<HazardDetector>();

    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
