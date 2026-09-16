#pragma once
#include <cstdint>

#pragma pack(push, 1)
// ─────────────────────────────────────────────────────────────────────────────
// Binary Struct for Incoming Packets
// ─────────────────────────────────────────────────────────────────────────────
struct RoverCommand {
    uint32_t timestamp; // ms since sender boot
    float    x;         // linear.x  (forward/backward)
    float    y;         // angular.z (left/right turn)
};

// ─────────────────────────────────────────────────────────────────────────────
// Binary Struct for Outgoing Telemetry
// ─────────────────────────────────────────────────────────────────────────────
struct Telemetry {
    float temperature;
    float humidity;
    float latitude;
    float longitude;
    float encoder1;
    float encoder2;
};
#pragma pack(pop)