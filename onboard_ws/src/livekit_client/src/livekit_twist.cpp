#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/command_dispatcher.hpp"
#include "livekit_client/latency_manager.hpp"

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node  –  LivekitTwist
// ─────────────────────────────────────────────────────────────────────────────
// Define the constructor block
LivekitTwist::LivekitTwist()
: Node("livekit_twist"),
dispatcher_(std::make_shared<CommandDispatcher>()),
latency_mgr_(std::make_shared<LatencyManager>())
{
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/unipolitov4_controller/cmd_vel", 10);

    dispatch_timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&LivekitTwist::dispatchCallback, this));

    RCLCPP_INFO(get_logger(), "LivekitTwist node initialised – waiting for commands.");
}

// Called by the LiveKit delegate (runs in the LiveKit thread)
void LivekitTwist::enqueueCommand(const RoverCommand& cmd) {
    dispatcher_->enqueue(cmd);
}

// ── 100 Hz timer callback ────────────────────────────────────────────────
void LivekitTwist::dispatchCallback() {
    RoverCommand cmd;
    while (dispatcher_->dequeue(cmd)) {
        uint32_t latency = latency_mgr_->calculateOneWayLatency(cmd.timestamp);

        RCLCPP_INFO(get_logger(),
                    "Dispatching cmd | x=%.3f  angular_z=%.3f  latency=%u ms",
                    cmd.x, cmd.y, latency);

        // Build TwistStamped
        geometry_msgs::msg::TwistStamped twist;
        twist.header.stamp    = now();
        twist.header.frame_id = "base_link";
        twist.twist.linear.x  = static_cast<double>(cmd.x);
        twist.twist.angular.z = static_cast<double>(cmd.y);

        cmd_pub_->publish(twist);
    }
}
