#ifndef FAILSAFE_BRIDGE_CPP__MESHTASTIC_TRANSPORT_HPP_
#define FAILSAFE_BRIDGE_CPP__MESHTASTIC_TRANSPORT_HPP_

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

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
    

    bool sendPacket(
        const uint8_t * payload,
        size_t payload_size,
        uint32_t destination);


    void disconnect();

private:
    bool performHandshake();

    bool sendConfigRequest(uint32_t config_id);
    bool sendHeartbeat(uint32_t nonce);

    bool writeAll(const uint8_t * data, size_t length);
    bool writeFrame(const uint8_t * data, size_t length);

    bool readByte(uint8_t & value, int timeout_ms);
    bool readFrame(std::vector<uint8_t> & protobuf, int timeout_ms);

    bool waitForConfigComplete(uint32_t config_id, int timeout_ms);

    std::string device_;
    int serial_fd_;
    bool handshake_complete_;
};

#endif