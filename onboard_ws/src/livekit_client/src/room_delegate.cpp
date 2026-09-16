#include "livekit_client/room_delegate.hpp"
#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/latency_manager.hpp"
#include "livekit_client/types.hpp"

#include <cstring>
#include <rclcpp/rclcpp.hpp>

// ─────────────────────────────────────────────────────────────────────────────
// Delegate Method Implementations
// ─────────────────────────────────────────────────────────────────────────────
RobotRoomDelegate::RobotRoomDelegate(LivekitTwist* node)
: ros_node_(node) {}

void RobotRoomDelegate::onUserPacketReceived(livekit::Room&, const livekit::UserDataPacketEvent& event) {
    if (event.topic == "control") {
        auto attrs = event.participant->attributes();
        if (attrs.count("role") && attrs.at("role") != "controller") return;

        if (event.data.size() != sizeof(RoverCommand)) {
            RCLCPP_WARN(ros_node_->get_logger(),
                        "Unexpected packet size: %zu (expected %zu)",
                        event.data.size(), sizeof(RoverCommand));
            return;
        }

        const RoverCommand* cmd = reinterpret_cast<const RoverCommand*>(event.data.data());
        ros_node_->enqueueCommand(*cmd);

    } else if (event.topic == "sync") {
        if (event.data.size() >= 8) {
            uint32_t phoneTime, rtt;
            std::memcpy(&phoneTime, event.data.data(),     4);
            std::memcpy(&rtt,       event.data.data() + 4, 4);
            ros_node_->latencyManager()->handleSyncPacket(phoneTime, rtt);
        }
    }
}

void RobotRoomDelegate::onParticipantConnected(livekit::Room&, const livekit::ParticipantConnectedEvent& event) {
    auto attrs = event.participant->attributes();
    std::string role = attrs.count("role") ? attrs.at("role") : "unknown";
    RCLCPP_INFO(ros_node_->get_logger(),
                "Participant connected: %s  role: %s",
                (*event.participant).identity().c_str(), role.c_str());
}