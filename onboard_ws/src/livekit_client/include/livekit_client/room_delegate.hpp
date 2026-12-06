#pragma once

#include <mutex>
#include <string>
#include <vector>

#include "livekit/livekit.h"
#include "livekit/room.h"

class LivekitTwist;

// LiveKit Room Delegate
//   Runs on LiveKit internal event threads; forwards validated commands and
//   connection-loss safety events to the ROS node.
class RobotRoomDelegate : public livekit::RoomDelegate {
public:
    explicit RobotRoomDelegate(LivekitTwist* node);

    void onParticipantConnected(livekit::Room& room,
                                const livekit::ParticipantConnectedEvent& event) override;

    void onParticipantDisconnected(livekit::Room& room,
                                   const livekit::ParticipantDisconnectedEvent& event) override;

    void onDataTrackPublished(livekit::Room& room,
                              const livekit::DataTrackPublishedEvent& event) override;

    void onDataTrackUnpublished(livekit::Room& room,
                                const livekit::DataTrackUnpublishedEvent& event) override;

    void onReconnecting(livekit::Room& room,
                        const livekit::ReconnectingEvent& event) override;

    void onDisconnected(livekit::Room& room,
                        const livekit::DisconnectedEvent& event) override;

    void clearSubscriptions(livekit::Room* room);

private:
    struct ControlSub {
        std::string sender_id;
        std::string track_sid;
        livekit::DataFrameCallbackId callback_id{0};
    };

    LivekitTwist* ros_node_;
    std::mutex sub_mutex_;
    std::vector<ControlSub> active_subs_;
};
