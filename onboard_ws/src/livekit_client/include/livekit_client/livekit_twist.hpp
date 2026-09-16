#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <rassor_interfaces/msg/joint_command.hpp>

#include "livekit/livekit.h"
#include "livekit/room.h"
#include "livekit/video_source.h"
#include "livekit/local_video_track.h"

#include "livekit_client/types.hpp"

class LatencyManager;
class CommandDispatcher;
class RobotRoomDelegate;

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node – LivekitTwist
// ─────────────────────────────────────────────────────────────────────────────
class LivekitTwist : public rclcpp::Node {
public:
    explicit LivekitTwist(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
    ~LivekitTwist() override;

    void enqueueCommand(const RoverCommand& cmd);
    std::shared_ptr<LatencyManager> latencyManager() { return latency_mgr_; }

private:
    void initLiveKit();
    void releaseLivekitResources();
    void dispatchCallback();
    void imageCallback(sensor_msgs::msg::Image::UniquePtr frame);
    void jointCommandCallback(const rassor_interfaces::msg::JointCommand::SharedPtr msg);

    // ROS Publishers & Subscriptions
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<rassor_interfaces::msg::JointCommand>::SharedPtr joint_cmd_sub_;
    rclcpp::TimerBase::SharedPtr dispatch_timer_;
    rclcpp::TimerBase::SharedPtr init_timer_;

    // LiveKit Internal
    std::unique_ptr<livekit::Room> room_;
    std::shared_ptr<RobotRoomDelegate> lk_delegate_;
    std::shared_ptr<livekit::VideoSource> video_source_;
    std::shared_ptr<livekit::LocalVideoTrack> video_track_;
    std::shared_ptr<CommandDispatcher> dispatcher_;
    std::shared_ptr<LatencyManager> latency_mgr_;
    std::mutex room_mutex_;
};