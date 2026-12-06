#pragma once

#include <mutex>
#include "livekit_client/types.hpp"

// Thread-safe single-slot mailbox (latest-command-wins, zero heap allocations)
class CommandDispatcher {
public:
    CommandDispatcher() = default;
    ~CommandDispatcher() = default;

    void setLatest(const RoverCommand& cmd);

    bool takeLatest(RoverCommand& cmd);

    void clear();

private:
    RoverCommand       latest_{};
    bool               has_pending_{false};
    mutable std::mutex mutex_;
};
