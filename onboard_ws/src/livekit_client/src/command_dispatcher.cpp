#include "livekit_client/command_dispatcher.hpp"

// ─────────────────────────────────────────────────────────────────────────────
// Thread-safe Command Queue
// ─────────────────────────────────────────────────────────────────────────────
void CommandDispatcher::enqueue(const RoverCommand& cmd) {
    std::lock_guard<std::mutex> lock(mutex_);
    queue_.push(cmd);
}

bool CommandDispatcher::dequeue(RoverCommand& cmd) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (queue_.empty()) return false;
    cmd = queue_.front();
    queue_.pop();
    return true;
}