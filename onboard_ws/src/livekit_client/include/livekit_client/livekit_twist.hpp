#pragma once

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "livekit_client/types.hpp"

class LatencyManager;
class CommandDispatcher;

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node  –  LivekitTwist
// ─────────────────────────────────────────────────────────────────────────────
class LivekitTwist : public rclcpp::Node {
public:
    LivekitTwist();
    virtual ~LivekitTwist() = default;

    void enqueueCommand(const RoverCommand& cmd);

    std::shared_ptr<LatencyManager> latencyManager();

private:
    void dispatchCallback();

    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr                                    dispatch_timer_;
    std::shared_ptr<CommandDispatcher>                              dispatcher_;
    std::shared_ptr<LatencyManager>                                 latency_mgr_;
};