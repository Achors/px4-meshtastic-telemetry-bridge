
#ifndef FAILSAFE_BRIDGE_CPP__TELEMETRY_PACKET_HPP_
#define FAILSAFE_BRIDGE_CPP__TELEMETRY_PACKET_HPP_

#include <array>
#include <cstdint>
#include <limits>
#include <stdexcept>

namespace failsafe_bridge_cpp
{

// Message type assignments
constexpr std::uint8_t MSG_TELEMETRY = 0x01;

// Failsafe state assignments
enum class FailsafeState : std::uint8_t
{
    NOMINAL = 0x00,
    RTL     = 0x01,
    LAND    = 0x02,
    UNKNOWN = 0x03
};

// Values reserved to represent unavailable sensor data
constexpr std::int32_t INVALID_COORDINATE =
    std::numeric_limits<std::int32_t>::min();

constexpr std::int16_t INVALID_ALTITUDE =
    std::numeric_limits<std::int16_t>::min();

// Telemetry information before serialization
struct TelemetryData
{
    std::uint16_t seq;
    std::uint32_t timestamp;

    std::uint8_t battery_pct;

    // Latitude and longitude in degrees * 10^7
    std::int32_t lat;
    std::int32_t lon;

    // Altitude in whole metres
    std::int16_t alt_m;

    FailsafeState failsafe_state;
};

// Packet dimensions
constexpr std::size_t TELEMETRY_PACKET_SIZE = 19;
constexpr std::size_t HEADER_SIZE = 7;

// Write a 16-bit unsigned integer in big-endian order
inline void write_u16(
    std::array<std::uint8_t, TELEMETRY_PACKET_SIZE>& packet,
    std::size_t offset,
    std::uint16_t value)
{
    packet[offset]     = static_cast<std::uint8_t>(value >> 8);
    packet[offset + 1] = static_cast<std::uint8_t>(value);
}

// Write a 32-bit unsigned integer in big-endian order
inline void write_u32(
    std::array<std::uint8_t, TELEMETRY_PACKET_SIZE>& packet,
    std::size_t offset,
    std::uint32_t value)
{
    packet[offset]     = static_cast<std::uint8_t>(value >> 24);
    packet[offset + 1] = static_cast<std::uint8_t>(value >> 16);
    packet[offset + 2] = static_cast<std::uint8_t>(value >> 8);
    packet[offset + 3] = static_cast<std::uint8_t>(value);
}

// Write a signed 16-bit integer using its two's-complement representation
inline void write_i16(
    std::array<std::uint8_t, TELEMETRY_PACKET_SIZE>& packet,
    std::size_t offset,
    std::int16_t value)
{
    write_u16(packet, offset, static_cast<std::uint16_t>(value));
}

// Write a signed 32-bit integer using its two's-complement representation
inline void write_i32(
    std::array<std::uint8_t, TELEMETRY_PACKET_SIZE>& packet,
    std::size_t offset,
    std::int32_t value)
{
    write_u32(packet, offset, static_cast<std::uint32_t>(value));
}

constexpr std::uint8_t MSG_HAZARD = 0x02;

constexpr std::size_t HAZARD_PACKET_SIZE = 9;

    enum class HazardType : std::uint8_t
    {
        RED_OBJECT = 0x01
    };

    enum class HazardState : std::uint8_t
    {
        DETECTED = 0x01
    };

    struct HazardData
    {
        std::uint16_t seq;
        std::uint32_t timestamp;
        HazardType hazard_type;
        HazardState state;
    };

    

// Convert telemetry data into the 19-byte packet
inline std::array<std::uint8_t, TELEMETRY_PACKET_SIZE>
serializeTelemetry(const TelemetryData& data)
{
    if (data.battery_pct > 100)
    {
        throw std::invalid_argument("Battery percentage must be 0-100");
    }

    const auto failsafe_value =
        static_cast<std::uint8_t>(data.failsafe_state);

    if (failsafe_value > 0x03)
    {
        throw std::invalid_argument("Invalid failsafe state");
    }

    std::array<std::uint8_t, TELEMETRY_PACKET_SIZE> packet{};

    // Common header: bytes 0-6
    packet[0] = MSG_TELEMETRY;

    write_u16(packet, 1, data.seq);
    write_u32(packet, 3, data.timestamp);

    // TELEMETRY payload: bytes 7-18
    packet[7] = data.battery_pct;

    write_i32(packet, 8, data.lat);
    write_i32(packet, 12, data.lon);
    write_i16(packet, 16, data.alt_m);

    packet[18] = failsafe_value;

    return packet;
}

inline std::array<std::uint8_t, HAZARD_PACKET_SIZE>
serializeHazard(const HazardData& data)
    {
        std::array<std::uint8_t, HAZARD_PACKET_SIZE> packet{};

        // Common 7-byte header
        packet[0] = MSG_HAZARD;

        packet[1] = static_cast<std::uint8_t>(data.seq >> 8);
        packet[2] = static_cast<std::uint8_t>(data.seq);

        packet[3] = static_cast<std::uint8_t>(data.timestamp >> 24);
        packet[4] = static_cast<std::uint8_t>(data.timestamp >> 16);
        packet[5] = static_cast<std::uint8_t>(data.timestamp >> 8);
        packet[6] = static_cast<std::uint8_t>(data.timestamp);

        // HAZARD payload
        packet[7] = static_cast<std::uint8_t>(data.hazard_type);
        packet[8] = static_cast<std::uint8_t>(data.state);

        return packet;
    }
    

}  // namespace failsafe_bridge_cpp

#endif  // FAILSAFE_BRIDGE_CPP__TELEMETRY_PACKET_HPP_