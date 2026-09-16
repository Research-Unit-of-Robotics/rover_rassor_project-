#include <csignal>
#include <memory>
#include "livekit_client/livekit_twist.hpp"
#include <rclcpp/rclcpp.hpp>

namespace {
std::atomic<bool> g_running{true};

void handleSignal(int) {
    g_running.store(false);
    rclcpp::shutdown();
}
} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT,  handleSignal);
#ifdef SIGTERM
    std::signal(SIGTERM, handleSignal);
#endif

    // ── ROS 2 init ───────────────────────────────────────────────────────────
    rclcpp::init(argc, argv);

    rclcpp::NodeOptions options;
    auto ros_node = std::make_shared<LivekitTwist>(options);

    // ── Spin ROS 2 (blocks until Ctrl-C / SIGTERM) ───────────────────────────
    rclcpp::spin(ros_node);

    return 0;
}