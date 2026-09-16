#pragma once

#include <queue>
#include <mutex>
#include "livekit_client/types.hpp"

// ─────────────────────────────────────────────────────────────────────────────
// Thread-safe Command Queue
// ─────────────────────────────────────────────────────────────────────────────
class CommandDispatcher {
public:
    CommandDispatcher() = default;
    ~CommandDispatcher() = default;

    void enqueue(const RoverCommand& cmd);

    bool dequeue(RoverCommand& cmd);

private:
    std::queue<RoverCommand> queue_;
    mutable std::mutex       mutex_;
};