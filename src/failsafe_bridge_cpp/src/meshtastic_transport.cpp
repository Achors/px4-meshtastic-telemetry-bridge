#include "failsafe_bridge_cpp/meshtastic_transport.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <iostream>
#include <thread>

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "pb_decode.h"
#include "pb_encode.h"

extern "C" {
#include "meshtastic/mesh.pb.h"
#include "meshtastic/portnums.pb.h"
}

namespace
{
constexpr uint8_t FRAME_MAGIC_1 = 0x94;
constexpr uint8_t FRAME_MAGIC_2 = 0xC3;

constexpr uint32_t CONFIG_STAGE_1 = 69420;
constexpr uint32_t CONFIG_STAGE_2 = 69421;

constexpr int STAGE_1_TIMEOUT_MS = 30000;
constexpr int STAGE_2_TIMEOUT_MS = 120000;

constexpr size_t MAX_PROTOBUF_SIZE = 512;
}

// Constructor
MeshtasticTransport::MeshtasticTransport(const std::string & device)
: device_(device),
  serial_fd_(-1),
  handshake_complete_(false)
{
}

// Destructor
MeshtasticTransport::~MeshtasticTransport()
{
    disconnect();
}

// Open USB serial and perform the configuration handshake.
bool MeshtasticTransport::connect()
{
    if (serial_fd_ >= 0 && handshake_complete_) {
        return true;
    }

    serial_fd_ = open(device_.c_str(), O_RDWR | O_NOCTTY);

    if (serial_fd_ < 0) {
        std::cerr << "Cannot open Meshtastic device "
                  << device_ << ": " << strerror(errno) << '\n';
        return false;
    }

    termios tty{};

    if (tcgetattr(serial_fd_, &tty) != 0) {
        std::cerr << "Cannot read serial settings: "
                  << strerror(errno) << '\n';
        disconnect();
        return false;
    }

    cfmakeraw(&tty);
    cfsetispeed(&tty, B115200);
    cfsetospeed(&tty, B115200);

    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;

    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
        std::cerr << "Cannot configure serial port: "
                  << strerror(errno) << '\n';
        disconnect();
        return false;
    }

    std::cout << "Meshtastic serial port connected: "
              << device_ << '\n';

    if (!performHandshake()) {
        std::cerr << "Meshtastic configuration handshake failed\n";
        disconnect();
        return false;
    }

    handshake_complete_ = true;

    std::cout << "Meshtastic configuration handshake completed\n";

    return true;
}

// Write all bytes, handling partial writes.
bool MeshtasticTransport::writeAll(
    const uint8_t * data, size_t length)
{
    size_t written = 0;

    while (written < length) {
        const ssize_t result = write(
            serial_fd_, data + written, length - written);

        if (result < 0) {
            if (errno == EINTR) {
                continue;
            }

            std::cerr << "Serial write failed: "
                      << strerror(errno) << '\n';
            return false;
        }

        if (result == 0) {
            return false;
        }

        written += static_cast<size_t>(result);
    }

    return true;
}

// Add the four-byte Meshtastic serial frame header.
bool MeshtasticTransport::writeFrame(
    const uint8_t * data, size_t length)
{
    if (length == 0 || length > MAX_PROTOBUF_SIZE) {
        std::cerr << "Invalid Meshtastic frame size: "
                  << length << '\n';
        return false;
    }

    const uint16_t frame_length =
        static_cast<uint16_t>(length);

    std::vector<uint8_t> frame(4 + length);

    frame[0] = FRAME_MAGIC_1;
    frame[1] = FRAME_MAGIC_2;
    frame[2] = static_cast<uint8_t>((frame_length >> 8) & 0xFF);
    frame[3] = static_cast<uint8_t>(frame_length & 0xFF);

    std::memcpy(frame.data() + 4, data, length);

    return writeAll(frame.data(), frame.size());
}

// Encode and send a configuration request.
bool MeshtasticTransport::sendConfigRequest(uint32_t config_id)
{
    meshtastic_ToRadio message =
        meshtastic_ToRadio_init_zero;

    message.which_payload_variant =
        meshtastic_ToRadio_want_config_id_tag;

    message.want_config_id = config_id;

    uint8_t buffer[MAX_PROTOBUF_SIZE]{};

    pb_ostream_t stream =
        pb_ostream_from_buffer(buffer, sizeof(buffer));

    if (!pb_encode(
            &stream,
            meshtastic_ToRadio_fields,
            &message))
    {
        std::cerr << "Config request encoding failed: "
                  << PB_GET_ERROR(&stream) << '\n';
        return false;
    }

    return writeFrame(buffer, stream.bytes_written);
}

// Send the heartbeat between the two handshake stages.
bool MeshtasticTransport::sendHeartbeat(uint32_t nonce)
{
    meshtastic_ToRadio message =
        meshtastic_ToRadio_init_zero;

    message.which_payload_variant =
        meshtastic_ToRadio_heartbeat_tag;

    message.heartbeat.nonce = nonce;

    uint8_t buffer[MAX_PROTOBUF_SIZE]{};

    pb_ostream_t stream =
        pb_ostream_from_buffer(buffer, sizeof(buffer));

    if (!pb_encode(
            &stream,
            meshtastic_ToRadio_fields,
            &message))
    {
        std::cerr << "Heartbeat encoding failed: "
                  << PB_GET_ERROR(&stream) << '\n';
        return false;
    }

    return writeFrame(buffer, stream.bytes_written);
}

// Read one byte, with a timeout.
bool MeshtasticTransport::readByte(
    uint8_t & value, int timeout_ms)
{
    pollfd descriptor{};
    descriptor.fd = serial_fd_;
    descriptor.events = POLLIN;

    const int result = poll(&descriptor, 1, timeout_ms);

    if (result == 0) {
        return false;
    }

    if (result < 0) {
        if (errno == EINTR) {
            return false;
        }

        std::cerr << "Serial poll failed: "
                  << strerror(errno) << '\n';
        return false;
    }

    if (descriptor.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        std::cerr << "Serial device disconnected or reported an error\n";
        return false;
    }

    const ssize_t count = read(serial_fd_, &value, 1);

    return count == 1;
}

// Find the 0x94 0xC3 header and read one complete protobuf frame.
bool MeshtasticTransport::readFrame(
    std::vector<uint8_t> & protobuf, int timeout_ms)
{
    uint8_t previous = 0;
    uint8_t current = 0;

    bool found_header = false;

    while (!found_header) {
        if (!readByte(current, timeout_ms)) {
            return false;
        }

        if (previous == FRAME_MAGIC_1 &&
            current == FRAME_MAGIC_2)
        {
            found_header = true;
        }

        previous = current;
    }

    uint8_t length_high = 0;
    uint8_t length_low = 0;

    if (!readByte(length_high, timeout_ms) ||
        !readByte(length_low, timeout_ms))
    {
        return false;
    }

    const size_t length =
        (static_cast<size_t>(length_high) << 8) |
        static_cast<size_t>(length_low);

    if (length == 0 || length > MAX_PROTOBUF_SIZE) {
        std::cerr << "Invalid incoming frame length: "
                  << length << '\n';
        return false;
    }

    protobuf.resize(length);

    for (size_t i = 0; i < length; ++i) {
        if (!readByte(protobuf[i], timeout_ms)) {
            return false;
        }
    }

    return true;
}

// Wait until the device echoes the requested configuration ID.
bool MeshtasticTransport::waitForConfigComplete(
    uint32_t config_id, int timeout_ms)
{
    const auto deadline =
        std::chrono::steady_clock::now() +
        std::chrono::milliseconds(timeout_ms);

    while (std::chrono::steady_clock::now() < deadline) {
        const auto remaining =
            std::chrono::duration_cast<std::chrono::milliseconds>(
                deadline - std::chrono::steady_clock::now()).count();

        std::vector<uint8_t> protobuf;

        if (!readFrame(
                protobuf,
                static_cast<int>(remaining)))
        {
            std::cerr << "Timed out waiting for Meshtastic response\n";
            return false;
        }

        meshtastic_FromRadio response =
            meshtastic_FromRadio_init_zero;

        pb_istream_t stream =
            pb_istream_from_buffer(
                protobuf.data(),
                protobuf.size());

        if (!pb_decode(
                &stream,
                meshtastic_FromRadio_fields,
                &response))
        {
            std::cerr << "FromRadio decoding failed: "
                      << PB_GET_ERROR(&stream) << '\n';
            continue;
        }

        if (response.which_payload_variant ==
            meshtastic_FromRadio_rebooted_tag)
        {
            std::cerr << "Meshtastic radio rebooted during handshake\n";
            return false;
        }

        if (response.which_payload_variant ==
            meshtastic_FromRadio_config_complete_id_tag)
        {
            std::cout << "Received config completion ID: "
                      << response.config_complete_id << '\n';

            if (response.config_complete_id == config_id) {
                return true;
            }
        }
    }

    return false;
}

// Perform both stages of the Meshtastic PhoneAPI handshake.
bool MeshtasticTransport::performHandshake()
{
    std::cout << "Starting Meshtastic configuration handshake...\n";

    // Stage 1: request device configuration.
    if (!sendConfigRequest(CONFIG_STAGE_1)) {
        return false;
    }

    std::cout << "Waiting for configuration stage 1...\n";

    if (!waitForConfigComplete(
            CONFIG_STAGE_1,
            STAGE_1_TIMEOUT_MS))
    {
        return false;
    }

    // Allow the radio to settle before the next stage.
    std::this_thread::sleep_for(
        std::chrono::milliseconds(100));

    // Send a heartbeat between stages.
    if (!sendHeartbeat(1)) {
        return false;
    }

    std::this_thread::sleep_for(
        std::chrono::milliseconds(100));

    // Stage 2: request the node database.
    if (!sendConfigRequest(CONFIG_STAGE_2)) {
        return false;
    }

    std::cout << "Waiting for configuration stage 2...\n";

    if (!waitForConfigComplete(
            CONFIG_STAGE_2,
            STAGE_2_TIMEOUT_MS))
    {
        return false;
    }

    return true;
}

// Send the existing 19-byte telemetry packet.

bool MeshtasticTransport::sendTelemetry(
    const std::array<uint8_t, 19> & telemetry,
    uint32_t destination)
{
    return sendPacket(
        telemetry.data(),
        telemetry.size(),
        destination);
}

// Send an application packet of any supported payload length.
bool MeshtasticTransport::sendPacket(
    const uint8_t * payload,
    size_t payload_size,
    uint32_t destination)
{
    if (payload == nullptr || payload_size == 0) {
        std::cerr << "Invalid application packet\n";
        return false;
    }

    if (serial_fd_ < 0 || !handshake_complete_) {
        if (!connect()) {
            return false;
        }
    }

    meshtastic_ToRadio message =
        meshtastic_ToRadio_init_zero;

    message.which_payload_variant =
        meshtastic_ToRadio_packet_tag;

    message.packet.to = destination;
    message.packet.channel = 0;
    message.packet.want_ack = true;

    message.packet.which_payload_variant =
        meshtastic_MeshPacket_decoded_tag;

    message.packet.decoded.portnum =
        meshtastic_PortNum_PRIVATE_APP;

    // Check the protobuf payload capacity before copying.
    if (payload_size >
        sizeof(message.packet.decoded.payload.bytes))
    {
        std::cerr << "Application packet exceeds Meshtastic payload capacity\n";
        return false;
    }

    message.packet.decoded.payload.size = payload_size;

    std::memcpy(
        message.packet.decoded.payload.bytes,
        payload,
        payload_size);

    uint8_t protobuf_buffer[MAX_PROTOBUF_SIZE]{};

    pb_ostream_t stream =
        pb_ostream_from_buffer(
            protobuf_buffer,
            sizeof(protobuf_buffer));

    if (!pb_encode(
            &stream,
            meshtastic_ToRadio_fields,
            &message))
    {
        std::cerr << "Packet encoding failed: "
                  << PB_GET_ERROR(&stream) << '\n';
        return false;
    }

    if (!writeFrame(
            protobuf_buffer,
            stream.bytes_written))
    {
        return false;
    }

    std::cout << "Meshtastic application packet written to serial: "
              << payload_size << " application bytes, "
              << stream.bytes_written << " Protobuf bytes\n";

    return true;
}


// Close the serial connection.
void MeshtasticTransport::disconnect()
{
    handshake_complete_ = false;

    if (serial_fd_ >= 0) {
        close(serial_fd_);
        serial_fd_ = -1;

        std::cout << "Meshtastic serial port disconnected\n";
    }
}