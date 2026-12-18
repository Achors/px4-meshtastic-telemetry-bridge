
#include <memory>
#include <functional>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"

#include "mavros_msgs/msg/state.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/nav_sat_status.hpp"

#include "failsafe_bridge_cpp/telemetry_packet.hpp"
#include "failsafe_bridge_cpp/meshtastic_transport.hpp"

class FailsafeBridgeNode : public rclcpp::Node
{
public:
    FailsafeBridgeNode()
    : Node("failsafe_bridge_node"),
    transport_("/dev/ttyACM0")
    {
        state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
            "/state",
            10,
            std::bind(
                &FailsafeBridgeNode::state_callback,
                this,
                std::placeholders::_1
            )
        );

        battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
                "/battery",
                rclcpp::SensorDataQoS(),
                std::bind(
                    &FailsafeBridgeNode::battery_callback,
                    this,
                    std::placeholders::_1
                )
        );

        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/global_position/global",
            rclcpp::SensorDataQoS(),
            std::bind(
                &FailsafeBridgeNode::gps_callback,
                this,
                std::placeholders::_1
            )
        );

        hazard_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/vision/hazard_detected",
            10,
            std::bind(
                &FailsafeBridgeNode::hazard_callback,
                this,
                std::placeholders::_1
            )
        );

        packet_timer_ = this->create_wall_timer(
            std::chrono::seconds(1),
            std::bind(
                &FailsafeBridgeNode::generate_packet,
                this
            )
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Failsafe Bridge Node started. Waiting for telemetry..."
        );

        transport_connected_ = transport_.connect();

        if (transport_connected_)
        {
            RCLCPP_INFO(
                this->get_logger(),
                "Connected to Meshtastic device on /dev/ttyACM0"
            );
        }
        else
        {
            RCLCPP_ERROR(
                this->get_logger(),
                "Could not connect to Meshtastic device"
            );
        }
    }

private:

    // Latest flight state
    void state_callback(
        const mavros_msgs::msg::State::SharedPtr msg)
    {
        connected_ = msg->connected;
        mode_ = msg->mode;
        have_state_ = true;
    }

    // Latest battery information
    void battery_callback(
        const sensor_msgs::msg::BatteryState::SharedPtr msg)
    {
        battery_fraction_ = msg->percentage;
        have_battery_ = true;
    }

    // Latest GPS information
    void gps_callback(
        const sensor_msgs::msg::NavSatFix::SharedPtr msg)
    {
        latitude_ = msg->latitude;
        longitude_ = msg->longitude;
        altitude_ = msg->altitude;
        gps_status_ = msg->status.status;
        have_gps_ = true;
    }

    void hazard_callback(
        const std_msgs::msg::Bool::SharedPtr msg)
    {
        // Only transmit when detection changes from false to true.
        if (msg->data && !previous_hazard_detected_)
        {
            send_hazard_event();
        }

        previous_hazard_detected_ = msg->data;
    }

    // Convert MAVROS flight mode into our protocol enum
    failsafe_bridge_cpp::FailsafeState get_failsafe_state() const
    {
        using failsafe_bridge_cpp::FailsafeState;

        if (!connected_ || mode_.empty())
        {
            return FailsafeState::UNKNOWN;
        }

        if (mode_.find("RTL") != std::string::npos)
        {
            return FailsafeState::RTL;
        }

        if (mode_.find("LAND") != std::string::npos)
        {
            return FailsafeState::LAND;
        }

        return FailsafeState::NOMINAL;
    }
    
    void send_hazard_event()
        {
            using namespace failsafe_bridge_cpp;

            // Generate Unix timestamp.
            const auto now = std::chrono::system_clock::now();

            const auto unix_seconds =
                std::chrono::duration_cast<std::chrono::seconds>(
                    now.time_since_epoch()
                ).count();

            if (unix_seconds < 0 ||
                static_cast<std::uint64_t>(unix_seconds) >
                    std::numeric_limits<std::uint32_t>::max())
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "Invalid timestamp. Cannot generate hazard event."
                );
                return;
            }

            // Create hazard event.
            HazardData data{
                sequence_++,
                static_cast<std::uint32_t>(unix_seconds),
                HazardType::RED_OBJECT,
                HazardState::DETECTED
            };

            // Serialize into a 9-byte packet.
            const auto packet = serializeHazard(data);

            // Mesh A destination node ID.
            constexpr std::uint32_t destination = 0xA35A6C30;

            if (!transport_connected_)
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "Meshtastic transport unavailable. Hazard event not sent."
                );
                return;
            }

            if (transport_.sendPacket(
                    packet.data(),
                    packet.size(),
                    destination))
            {
                RCLCPP_WARN(
                    get_logger(),
                    "HAZARD EVENT transmitted! Sequence: %u",
                    static_cast<unsigned int>(data.seq)
                );
            }
            else
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "Failed to transmit hazard event."
                );
            }
        }

    // Generate a packet from the latest received values
    void generate_packet()
    {
        using namespace failsafe_bridge_cpp;

        // Do not generate packets until all three messages have arrived.
        if (!have_state_ || !have_battery_ || !have_gps_)
        {
            return;
        }

        // Battery percentage must be a valid ROS fraction.
        if (!std::isfinite(battery_fraction_) ||
            battery_fraction_ < 0.0 ||
            battery_fraction_ > 1.0)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Invalid battery percentage. Skipping packet."
            );
            return;
        }

        // GPS must report a valid fix.
        if (gps_status_ < sensor_msgs::msg::NavSatStatus::STATUS_FIX ||
            !std::isfinite(latitude_) ||
            !std::isfinite(longitude_) ||
            !std::isfinite(altitude_) ||
            latitude_ < -90.0 || latitude_ > 90.0 ||
            longitude_ < -180.0 || longitude_ > 180.0)
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Invalid GPS data. Skipping packet."
            );
            return;
        }

        // Convert GPS coordinates to degrees multiplied by 10^7.
        const auto lat_scaled = std::llround(latitude_ * 1e7);
        const auto lon_scaled = std::llround(longitude_ * 1e7);

        // Convert altitude to whole metres.
        const auto altitude_rounded = std::llround(altitude_);

        // Check that values fit in the protocol's integer fields.
        if (altitude_rounded <=
                std::numeric_limits<std::int16_t>::min() ||
            altitude_rounded >
                std::numeric_limits<std::int16_t>::max())
        {
            RCLCPP_WARN_THROTTLE(
                get_logger(), *get_clock(), 5000,
                "Altitude outside int16 range. Skipping packet."
            );
            return;
        }

        // Convert battery fraction to 0-100 percentage.
        const auto battery_pct = static_cast<std::uint8_t>(
            std::lround(battery_fraction_ * 100.0)
        );

        // Generate Unix timestamp in seconds.
        const auto now = std::chrono::system_clock::now();
        const auto unix_seconds =
            std::chrono::duration_cast<std::chrono::seconds>(
                now.time_since_epoch()
            ).count();

        if (unix_seconds < 0 ||
            static_cast<std::uint64_t>(unix_seconds) >
                std::numeric_limits<std::uint32_t>::max())
        {
            RCLCPP_ERROR(
                get_logger(),
                "Timestamp outside uint32 range. Skipping packet."
            );
            return;
        }

        const auto timestamp =
            static_cast<std::uint32_t>(unix_seconds);

        // Assemble the telemetry data structure.
        TelemetryData data{
            sequence_++,
            timestamp,
            battery_pct,
            static_cast<std::int32_t>(lat_scaled),
            static_cast<std::int32_t>(lon_scaled),
            static_cast<std::int16_t>(altitude_rounded),
            get_failsafe_state()
        };

        // Serialize into the 19-byte protocol packet.
        const auto packet = serializeTelemetry(data);

        // Mesh A destination node ID.
        constexpr std::uint32_t destination = 0xA35A6C30;

        if (transport_connected_)
        {
            if (transport_.sendTelemetry(packet, destination))
            {
                RCLCPP_INFO(
                    get_logger(),
                    "Telemetry sent over Meshtastic"
                );
            }
            else
            {
                RCLCPP_ERROR(
                    get_logger(),
                    "Failed to send telemetry over Meshtastic"
                );
            }
        }

        // Display packet as hexadecimal bytes.
        std::ostringstream hex_output;

        for (const auto byte : packet)
        {
            hex_output
                << std::hex
                << std::uppercase
                << std::setfill('0')
                << std::setw(2)
                << static_cast<unsigned int>(byte)
                << ' ';
        }

        RCLCPP_INFO(
            get_logger(),
            "Telemetry packet (%zu bytes): %s",
            packet.size(),
            hex_output.str().c_str()
        );
    }

    // ROS subscriptions
    rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
    rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr hazard_sub_;

    // Timer
    rclcpp::TimerBase::SharedPtr packet_timer_;

    // Latest received data
    bool have_state_ = false;
    bool have_battery_ = false;
    bool have_gps_ = false;
    bool previous_hazard_detected_ = false;

    bool connected_ = false;
    std::string mode_;

    double battery_fraction_ =
        std::numeric_limits<double>::quiet_NaN();

    double latitude_ = 0.0;
    double longitude_ = 0.0;
    double altitude_ = 0.0;

    std::int8_t gps_status_ =
        sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;

    // Rolling 16-bit sequence number
    std::uint16_t sequence_ = 0;

    // Meshtastic serial transport
    MeshtasticTransport transport_;
    bool transport_connected_ = false;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<FailsafeBridgeNode>()
    );

    rclcpp::shutdown();
    return 0;
}
