#include <csignal>
#include <memory>
#include <string>
#include <thread>
#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/room_delegate.hpp"

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

// LiveKit C++ SDK
#include "livekit/livekit.h"
#include "livekit/remote_data_track.h"

using namespace livekit;

// ─────────────────────────────────────────────────────────────────────────────
// Utility
// ─────────────────────────────────────────────────────────────────────────────
namespace {
std::atomic<bool> g_running{true};

void handleSignal(int) { g_running.store(false); }
} // namespace

int main(int argc, char* argv[]) {
    std::signal(SIGINT,  handleSignal);
#ifdef SIGTERM
    std::signal(SIGTERM, handleSignal);
#endif

    // ── ROS 2 init ───────────────────────────────────────────────────────────
    rclcpp::init(argc, argv);
    auto ros_node = std::make_shared<LivekitTwist>();

    // Declare and retrieve parameters
    ros_node->declare_parameter<std::string>("livekit_url", "");
    ros_node->declare_parameter<std::string>("livekit_token", "");

    std::string url = ros_node->get_parameter("livekit_url").as_string();
    std::string token = ros_node->get_parameter("livekit_token").as_string();

    if (url.empty() || token.empty()) {
        RCLCPP_FATAL(ros_node->get_logger(), "[main] 'livekit_url' and 'livekit_token' parameters must be set.");
        rclcpp::shutdown();
        return 1;
    }

    // ── LiveKit init ─────────────────────────────────────────────────────────
    livekit::initialize(livekit::LogLevel::Info, livekit::LogSink::kConsole);

    auto room       = std::make_unique<livekit::Room>();
    auto lk_delegate = std::make_shared<RobotRoomDelegate>(ros_node);
    room->setDelegate(lk_delegate.get());

    livekit::RoomOptions options;
    options.auto_subscribe = true;
    options.dynacast       = false;

    RCLCPP_INFO(ros_node->get_logger(), "Connecting to LiveKit: %s", url.c_str());

    if (!room->Connect(url, token, options)) {
        RCLCPP_FATAL(ros_node->get_logger(), "Failed to connect to LiveKit room.");
        livekit::shutdown();
        rclcpp::shutdown();
        return 1;
    }

    auto info = room->room_info();
    RCLCPP_INFO(ros_node->get_logger(),
                "Connected to room '%s'  participants=%d",
                info.name.c_str(), info.num_participants);

    // Initialize the Telemetry Data Tracks
    

    // ── Spin ROS 2 (blocks until Ctrl-C / SIGTERM) ───────────────────────────
    rclcpp::spin(ros_node);

    // ── Shutdown ─────────────────────────────────────────────────────────────
    RCLCPP_INFO(ros_node->get_logger(), "Shutting down...");
    room->setDelegate(nullptr);
    room.reset();
    livekit::shutdown();
    rclcpp::shutdown();
    return 0;
}