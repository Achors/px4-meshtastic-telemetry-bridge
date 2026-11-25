
#include <iomanip>
#include <iostream>
#include <stdexcept>

#include "failsafe_bridge_cpp/telemetry_packet.hpp"

int main()
{
    failsafe_bridge_cpp::TelemetryData data{
        1,
        1000000,
        150,  // Deliberately invalid battery percentage
        -262041000,
        281234000,
        120,
        failsafe_bridge_cpp::FailsafeState::NOMINAL
    };

    try
    {
        const auto packet =
            failsafe_bridge_cpp::serializeTelemetry(data);

        std::cout << "Packet generated: "
                  << packet.size() << " bytes\n";
    }
    catch (const std::invalid_argument& error)
    {
        std::cout << "Validation caught invalid input: "
                  << error.what() << "\n";
        return 0;
    }

    std::cerr << "ERROR: Invalid battery percentage was accepted!\n";
    return 1;
}
