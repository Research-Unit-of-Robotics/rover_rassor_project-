#include "livekit_client/room_delegate.hpp"
#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/types.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <rclcpp/rclcpp.hpp>
#include "livekit/remote_data_track.h"
#include "livekit/remote_participant.h"

RobotRoomDelegate::RobotRoomDelegate(LivekitTwist* node)
: ros_node_(node) {}

void RobotRoomDelegate::onParticipantConnected(
    livekit::Room&,
    const livekit::ParticipantConnectedEvent& event)
{
    if (!event.participant) return;
    const auto& attrs = event.participant->attributes();
    const std::string role = attrs.count("role") ? attrs.at("role") : "unknown";
    RCLCPP_INFO(ros_node_->get_logger(),
                "Participant connected: %s (role: %s)",
                event.participant->identity().c_str(), role.c_str());
}

void RobotRoomDelegate::onParticipantDisconnected(
    livekit::Room& room,
    const livekit::ParticipantDisconnectedEvent& event)
{
    if (!event.participant) return;
    const std::string identity = event.participant->identity();

    std::vector<livekit::DataFrameCallbackId> to_remove;
    bool no_subs_left = false;
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        auto it = std::remove_if(active_subs_.begin(), active_subs_.end(),
            [&](const ControlSub& sub) {
                if (sub.sender_id == identity) {
                    to_remove.push_back(sub.callback_id);
                    return true;
                }
                return false;
            });
        active_subs_.erase(it, active_subs_.end());
        no_subs_left = active_subs_.empty();
    }

    for (auto id : to_remove) {
        room.removeOnDataFrameCallback(id);
    }

    if (!to_remove.empty() && no_subs_left) {
        ros_node_->handleControlLost("controller participant disconnected");
    }
}

void RobotRoomDelegate::onDataTrackPublished(
    livekit::Room& room,
    const livekit::DataTrackPublishedEvent& event)
{
    if (!event.track) return;
    const std::string track_name = event.track->info().name;
    const std::string track_sid  = event.track->info().sid;
    const std::string sender_id  = event.track->publisherIdentity();

    RCLCPP_INFO(ros_node_->get_logger(),
                "Data track published: '%s' (sid=%s) from '%s'",
                track_name.c_str(), track_sid.c_str(), sender_id.c_str());

    if (track_name != "control") return;

    const std::string& required_role = ros_node_->requiredControlRole();
    if (!required_role.empty()) {
        auto rp = room.remoteParticipant(sender_id).lock();
        const auto attrs = rp ? rp->attributes() : std::unordered_map<std::string, std::string>{};
        const auto it = attrs.find("role");
        if (it == attrs.end() || it->second != required_role) {
            RCLCPP_WARN(ros_node_->get_logger(),
                        "Ignoring 'control' track from '%s': missing required role '%s'",
                        sender_id.c_str(), required_role.c_str());
            return;
        }
    }

    // Remove any existing control callbacks so reconnects never accumulate duplicate readers
    // and multiple controllers cannot interleave commands.
    std::vector<livekit::DataFrameCallbackId> stale_ids;
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        for (const auto& sub : active_subs_) {
            stale_ids.push_back(sub.callback_id);
        }
        active_subs_.clear();
    }
    for (auto id : stale_ids) {
        room.removeOnDataFrameCallback(id);
    }

    RCLCPP_INFO(ros_node_->get_logger(),
                "Subscribing to 'control' track from '%s'", sender_id.c_str());

    const auto cb_id = room.addOnDataFrameCallback(
        sender_id, "control",
        [this](const std::vector<std::uint8_t>& payload, std::optional<std::uint64_t> /*ts*/) {
            if (payload.size() != sizeof(RoverCommand)) return;

            RoverCommand cmd{};
            std::memcpy(&cmd, payload.data(), sizeof(RoverCommand));

            if (!std::isfinite(cmd.x) || !std::isfinite(cmd.y)) return;
            cmd.x = std::clamp(cmd.x, -10.0f, 10.0f);
            cmd.y = std::clamp(cmd.y, -10.0f, 10.0f);

            ros_node_->enqueueCommand(cmd);
        });

    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        active_subs_.push_back(ControlSub{sender_id, track_sid, cb_id});
    }
}

void RobotRoomDelegate::onDataTrackUnpublished(
    livekit::Room& room,
    const livekit::DataTrackUnpublishedEvent& event)
{
    std::vector<livekit::DataFrameCallbackId> to_remove;
    bool no_subs_left = false;
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        auto it = std::remove_if(active_subs_.begin(), active_subs_.end(),
            [&](const ControlSub& sub) {
                if (sub.track_sid == event.sid) {
                    to_remove.push_back(sub.callback_id);
                    return true;
                }
                return false;
            });
        active_subs_.erase(it, active_subs_.end());
        no_subs_left = active_subs_.empty();
    }

    for (auto id : to_remove) {
        room.removeOnDataFrameCallback(id);
    }

    RCLCPP_INFO(ros_node_->get_logger(), "Data track unpublished: %s", event.sid.c_str());
    if (!to_remove.empty() && no_subs_left) {
        ros_node_->handleControlLost("control track unpublished");
    }
}

void RobotRoomDelegate::onReconnecting(
    livekit::Room&,
    const livekit::ReconnectingEvent&)
{
    ros_node_->handleControlLost("LiveKit room reconnecting");
}

void RobotRoomDelegate::onDisconnected(
    livekit::Room&,
    const livekit::DisconnectedEvent& event)
{
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        active_subs_.clear();
    }
    ros_node_->handleControlLost("LiveKit room disconnected");
    if (event.reason != livekit::DisconnectReason::ClientInitiated) {
        ros_node_->requestReconnect();
    }
}

void RobotRoomDelegate::clearSubscriptions(livekit::Room* room) {
    std::vector<livekit::DataFrameCallbackId> to_remove;
    {
        std::lock_guard<std::mutex> lock(sub_mutex_);
        for (const auto& sub : active_subs_) {
            to_remove.push_back(sub.callback_id);
        }
        active_subs_.clear();
    }
    if (room) {
        for (auto id : to_remove) {
            room->removeOnDataFrameCallback(id);
        }
    }
}
