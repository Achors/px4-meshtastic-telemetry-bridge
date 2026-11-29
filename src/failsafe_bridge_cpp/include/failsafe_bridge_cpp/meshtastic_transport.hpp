#ifndef FAILSAFE_BRIDGE_CPP__MESHTASTIC_TRANSPORT_HPP_
#define FAILSAFE_BRIDGE_CPP__MESHTASTIC_TRANSPORT_HPP_

#include <array>
#include <cstdint>
#include <string>
#include <cstddef>

class MeshtasticTransport
{
public:
    explicit MeshtasticTransport(
        const std::string & device = "/dev/ttyACM0");

    ~MeshtasticTransport();

    MeshtasticTransport(const MeshtasticTransport &) = delete;
    MeshtasticTransport & operator=(const MeshtasticTransport &) = delete;

    bool connect();

    bool sendTelemetry(
        const std::array<uint8_t, 19> & telemetry,
        uint32_t destination);

    void disconnect();

private:
    bool writeAll(const uint8_t * data, size_t length);

    std::string device_;
    int serial_fd_;
};

#endif
