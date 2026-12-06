#include "livekit_client/command_dispatcher.hpp"

void CommandDispatcher::setLatest(const RoverCommand& cmd) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = cmd;
    has_pending_ = true;
}

bool CommandDispatcher::takeLatest(RoverCommand& cmd) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!has_pending_) return false;
    cmd = latest_;
    has_pending_ = false;
    return true;
}

void CommandDispatcher::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    has_pending_ = false;
}
