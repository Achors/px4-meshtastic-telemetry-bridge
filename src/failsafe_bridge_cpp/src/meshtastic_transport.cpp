#include "failsafe_bridge_cpp/meshtastic_transport.hpp"

#include <cerrno>
#include <cstring>
#include <iostream>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include "pb_encode.h"
#include "meshtastic/mesh.pb.h"
#include "meshtastic/portnums.pb.h"


MeshtasticTransport::MeshtasticTransport(const std::string & device)
: device_(device), serial_fd_(-1)
{
}

MeshtasticTransport::~MeshtasticTransport()
{
    disconnect();
}

bool MeshtasticTransport::connect()
{
    if (serial_fd_ >= 0) {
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

    if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
        std::cerr << "Cannot configure serial port: "
                  << strerror(errno) << '\n';
        disconnect();
        return false;
    }

    std::cout << "Meshtastic serial port connected: "
              << device_ << '\n';

    return true;
}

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

bool MeshtasticTransport::sendTelemetry(
    const std::array<uint8_t, 19> & telemetry,
    uint32_t destination)
{
    if (serial_fd_ < 0 && !connect()) {
        return false;
    }

    // Application payload: our existing 19-byte telemetry packet.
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

    message.packet.decoded.payload.size = telemetry.size();

    std::memcpy(
        message.packet.decoded.payload.bytes,
        telemetry.data(),
        telemetry.size());

    // Encode the ToRadio Protobuf message.
    uint8_t protobuf_buffer[256]{};

    pb_ostream_t stream = pb_ostream_from_buffer(
        protobuf_buffer, sizeof(protobuf_buffer));

    if (!pb_encode(
            &stream,
            meshtastic_ToRadio_fields,
            &message))
    {
        std::cerr << "Meshtastic Protobuf encoding failed: "
                  << PB_GET_ERROR(&stream) << '\n';
        return false;
    }

    // Meshtastic USB serial framing:
    // 0x94 0xC3 LENGTH_HIGH LENGTH_LOW PROTOBUF_DATA

    if (stream.bytes_written > 512) {
        std::cerr << "Meshtastic frame exceeds maximum size\n";
        return false;
    }

    const uint16_t length =
        static_cast<uint16_t>(stream.bytes_written);

    uint8_t frame[4 + 256]{};

    frame[0] = 0x94;
    frame[1] = 0xC3;
    frame[2] = static_cast<uint8_t>((length >> 8) & 0xFF);
    frame[3] = static_cast<uint8_t>(length & 0xFF);

    std::memcpy(
        frame + 4,
        protobuf_buffer,
        stream.bytes_written);

    const size_t frame_size = 4 + stream.bytes_written;

    if (!writeAll(frame, frame_size)) {
        return false;
    }

    std::cout << "Meshtastic telemetry transmitted: "
              << telemetry.size() << " application bytes, "
              << stream.bytes_written << " Protobuf bytes, "
              << frame_size << " serial bytes\n";

    return true;
}

void MeshtasticTransport::disconnect()
{
    if (serial_fd_ >= 0) {
        close(serial_fd_);
        serial_fd_ = -1;
        std::cout << "Meshtastic serial port disconnected\n";
    }
}
