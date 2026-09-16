#pragma once

#include <cstdint>
#include <mutex>

// ─────────────────────────────────────────────────────────────────────────────
// Latency Manager
// ─────────────────────────────────────────────────────────────────────────────
class LatencyManager {
public:
    LatencyManager() = default;
    ~LatencyManager() = default;

    void handleSyncPacket(uint32_t phoneTime, uint32_t rtt);

    uint32_t calculateOneWayLatency(uint32_t packetTimestamp) const;

private:
    uint32_t getMonotonicMs() const;

    int64_t clockOffset = 0;
    bool    synced      = false;
    mutable std::mutex mutex_;
};