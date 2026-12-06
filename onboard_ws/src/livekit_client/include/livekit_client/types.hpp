#pragma once
#include <cstdint>

#pragma pack(push, 1)
// Binary Struct for Incoming Teleop Control Packets (12 bytes)
struct RoverCommand {
    uint32_t timestamp; // ms since sender boot
    float    x;         // normalized linear.x  (forward/backward)
    float    y;         // normalized angular.z (left/right turn)
};
#pragma pack(pop)

static_assert(sizeof(RoverCommand) == 12, "RoverCommand wire size must be 12 bytes");
