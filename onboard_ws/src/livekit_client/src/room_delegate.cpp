#include "livekit_client/room_delegate.hpp"
#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/types.hpp"

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

// LiveKit C++ SDK Headers
#include "livekit/livekit.h"
#include "livekit/room.h"
#include "livekit/remote_data_track.h"

// ─────────────────────────────────────────────────────────────────────────────
// LiveKit Room Delegate
//   Runs in the LiveKit internal thread; forwards commands to the ROS node.
// ─────────────────────────────────────────────────────────────────────────────
RobotRoomDelegate::RobotRoomDelegate(LivekitTwist* node)
: ros_node_(node) {}

void RobotRoomDelegate::onParticipantConnected(livekit::Room&, 
                                const livekit::ParticipantConnectedEvent& event) {
    auto attrs = event.participant-> attributes();
    std::string role = attrs.count("role") ? attrs.at("role") : "unknown";
    RCLCPP_INFO(ros_node_->get_logger(),
                "Participant connected : %s  role: %s",
                (*event.participant).identity().c_str(), role.c_str());
}

void RobotRoomDelegate::onDataTrackPublished(livekit::Room& room, 
                                             const livekit::DataTrackPublishedEvent& event) {
    std::string track_name = event.track->info().name;
    std::string sender_id  = event.track->publisherIdentity();
    RCLCPP_INFO(ros_node_->get_logger(), "Data track published: %s from %s", track_name.c_str(), sender_id.c_str());
    // Optional: Filter by role attribute if your app logic requires it
    // Note: You may need to fetch the remote participant object from the room using sender_id
    
    if (track_name == "control") {
        RCLCPP_INFO(ros_node_->get_logger(), "Subscribing to control track from %s", sender_id.c_str());
        
        // 2. Register the callback for incoming frames on this track
        room.addOnDataFrameCallback(sender_id, "control", 
            [this](const std::vector<std::uint8_t>& payload, std::optional<std::uint64_t> ts) {
                if (payload.size() != sizeof(RoverCommand)) return;

                const RoverCommand* cmd = reinterpret_cast<const RoverCommand*>(payload.data());
                ros_node_->enqueueCommand(*cmd);
            });
    }
}

void RobotRoomDelegate::onDataTrackUnpublished(livekit::Room&, 
                                               const livekit::DataTrackUnpublishedEvent& event) {
    std::cout << "Data track " << event.sid << " was unpublished\n";
}