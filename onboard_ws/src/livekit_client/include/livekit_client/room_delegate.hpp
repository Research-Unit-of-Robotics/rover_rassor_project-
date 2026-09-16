#pragma once

#include <memory>
#include <string>

// LiveKit C++ SDK Headers
#include "livekit/livekit.h"
#include "livekit/room.h"

// Forward Declaration
class LivekitTwist;

// ─────────────────────────────────────────────────────────────────────────────
// LiveKit Room Delegate
//   Runs in the LiveKit internal thread; forwards commands to the ROS node.
// ─────────────────────────────────────────────────────────────────────────────
class RobotRoomDelegate : public livekit::RoomDelegate {
public:
    explicit RobotRoomDelegate(LivekitTwist* node);

    void onUserPacketReceived(livekit::Room& room,
                              const livekit::UserDataPacketEvent& event) override;

    void onParticipantConnected(livekit::Room& room,
                                const livekit::ParticipantConnectedEvent& event) override;

private:
    LivekitTwist* ros_node_;
};