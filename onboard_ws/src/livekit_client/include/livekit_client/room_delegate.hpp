#pragma once

#include <memory>
#include <string>
#include <vector>
#include <optional>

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
    explicit RobotRoomDelegate(std::shared_ptr<LivekitTwist> node);

    void onParticipantConnected(livekit::Room&, 
                                const livekit::ParticipantConnectedEvent& event) override;
    
    void onDataTrackPublished(livekit::Room&,
                              const livekit::DataTrackPublishedEvent& event) override;

    void onDataTrackUnpublished(livekit::Room&,
                                const livekit::DataTrackUnpublishedEvent& event) override;

private:
        std::shared_ptr<LivekitTwist> ros_node_;
};