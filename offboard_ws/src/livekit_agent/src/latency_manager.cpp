#include "livekit_client/latency_manager.hpp"
#include <cstdint>

// ─────────────────────────────────────────────────────────────────────────────
// Latency Manager
// ─────────────────────────────────────────────────────────────────────────────
uint32_t LatencyManager::getMonotonicMs() const {
    auto now      = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
}

void LatencyManager::handleSyncPacket(uint32_t phoneTime, uint32_t rtt) {
    std::lock_guard<std::mutex> lock(mutex_);
    uint32_t estimatedOneWay = rtt / 2;
    uint32_t now             = getMonotonicMs();
    clockOffset = static_cast<int64_t>(now) -
                    (static_cast<int64_t>(phoneTime) + estimatedOneWay);
    synced = true;
}

uint32_t LatencyManager::calculateOneWayLatency(uint32_t packetTimestamp) const {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!synced) return 0;
    uint32_t now              = getMonotonicMs();
    int64_t  localProjected   = static_cast<int64_t>(packetTimestamp) + clockOffset;
    return static_cast<uint32_t>(now - localProjected);
}