/**
 * rassor_controller_node.cpp
 *
 * ROS 2 (Jazzy) node that receives rover commands via LiveKit data streams
 * and publishes them as geometry_msgs/TwistStamped to /cmd_vel.
 *
 * Build dependencies:
 *   - rclcpp
 *   - geometry_msgs
 *   - livekit-sdk-cpp
 *   - laserpants/dotenv
 *
 * CMakeLists.txt snippet:
 *   find_package(ament_cmake REQUIRED)
 *   find_package(rclcpp REQUIRED)
 *   find_package(geometry_msgs REQUIRED)
 *
 *   add_executable(rassor_controller_node rassor_controller_node.cpp)
 *   ament_target_dependencies(rassor_controller_node rclcpp geometry_msgs)
 *   target_link_libraries(rassor_controller_node livekit pthread)
 *   install(TARGETS rassor_controller_node DESTINATION lib/${PROJECT_NAME})
 *
 * Run:
 *   ros2 run <your_package> rassor_controller_node
 */

#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>
#include <mutex>
#include <queue>
#include <string>
#include <thread>

// ROS 2
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

// Dotenv
#include "laserpants/dotenv/dotenv.h"
// LiveKit C++ SDK
#include "livekit/livekit.h"

using namespace livekit;

// ─────────────────────────────────────────────────────────────────────────────
// Utility
// ─────────────────────────────────────────────────────────────────────────────
namespace {

std::atomic<bool> g_running{true};

void handleSignal(int) { g_running.store(false); }

std::string getenvOrEmpty(const char* name) {
    const std::string value = dotenv::getenv(name);
    return !value.empty() ? value : std::string{};
}

uint32_t getMonotonicMs() {
    auto now      = std::chrono::steady_clock::now();
    auto duration = now.time_since_epoch();
    return static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::milliseconds>(duration).count());
}

} // namespace

// ─────────────────────────────────────────────────────────────────────────────
// Latency Manager
// ─────────────────────────────────────────────────────────────────────────────
class LatencyManager {
    int64_t clockOffset = 0;
    bool    synced      = false;
    mutable std::mutex mutex_;

public:
    void handleSyncPacket(uint32_t phoneTime, uint32_t rtt) {
        std::lock_guard<std::mutex> lock(mutex_);
        uint32_t estimatedOneWay = rtt / 2;
        uint32_t now             = getMonotonicMs();
        clockOffset = static_cast<int64_t>(now) -
                      (static_cast<int64_t>(phoneTime) + estimatedOneWay);
        synced = true;
    }

    uint32_t calculateOneWayLatency(uint32_t packetTimestamp) const {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!synced) return 0;
        uint32_t now              = getMonotonicMs();
        int64_t  localProjected   = static_cast<int64_t>(packetTimestamp) + clockOffset;
        return static_cast<uint32_t>(now - localProjected);
    }
};

// ─────────────────────────────────────────────────────────────────────────────
// Binary Struct for Incoming Packets  (must match sender's layout exactly)
// ─────────────────────────────────────────────────────────────────────────────
#pragma pack(push, 1)
struct RoverCommand {
    uint32_t timestamp; // ms since sender boot
    float    x;         // linear.x  (forward/backward)
    float    y;         // angular.z (left/right turn)
};
#pragma pack(pop)

// ─────────────────────────────────────────────────────────────────────────────
// Thread-safe Command Queue
// ─────────────────────────────────────────────────────────────────────────────
class CommandDispatcher {
public:
    void enqueue(const RoverCommand& cmd) {
        std::lock_guard<std::mutex> lock(mutex_);
        queue_.push(cmd);
    }

    bool dequeue(RoverCommand& cmd) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) return false;
        cmd = queue_.front();
        queue_.pop();
        return true;
    }

private:
    std::queue<RoverCommand> queue_;
    mutable std::mutex       mutex_;
};

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node  –  LivekitTwist
// ─────────────────────────────────────────────────────────────────────────────
class LivekitTwist : public rclcpp::Node {
public:
    LivekitTwist()
    : Node("livekit_twist"),
      dispatcher_(std::make_shared<CommandDispatcher>()),
      latency_mgr_(std::make_shared<LatencyManager>())
    {
        // Publisher: TwistStamped on /cmd_vel at depth-10
        cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/unipolitov4_controller/cmd_vel", 10);

        // Timer: drain the command queue at 100 Hz and publish
        dispatch_timer_ = create_wall_timer(
            std::chrono::milliseconds(10),
            std::bind(&LivekitTwist::dispatchCallback, this));

        RCLCPP_INFO(get_logger(), "LivekitTwist node initialised – waiting for commands.");
    }

    // Called by the LiveKit delegate (runs in the LiveKit thread)
    void enqueueCommand(const RoverCommand& cmd) {
        dispatcher_->enqueue(cmd);
    }

    // Expose latency manager so the delegate can call handleSyncPacket
    std::shared_ptr<LatencyManager> latencyManager() { return latency_mgr_; }

private:
    // ── 100 Hz timer callback ────────────────────────────────────────────────
    void dispatchCallback() {
        RoverCommand cmd;
        while (dispatcher_->dequeue(cmd)) {
            uint32_t latency = latency_mgr_->calculateOneWayLatency(cmd.timestamp);

            RCLCPP_INFO(get_logger(),
                        "Dispatching cmd | x=%.3f  angular_z=%.3f  latency=%u ms",
                        cmd.x, cmd.y, latency);

            // Build TwistStamped
            geometry_msgs::msg::TwistStamped twist;
            twist.header.stamp    = now();           // ROS time
            twist.header.frame_id = "base_link";
            twist.twist.linear.x  = static_cast<double>(cmd.x);
            twist.twist.angular.z = static_cast<double>(cmd.y);

            cmd_pub_->publish(twist);
        }
    }

    // ── Members ──────────────────────────────────────────────────────────────
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::TimerBase::SharedPtr                                    dispatch_timer_;
    std::shared_ptr<CommandDispatcher>                              dispatcher_;
    std::shared_ptr<LatencyManager>                                 latency_mgr_;
};

// ─────────────────────────────────────────────────────────────────────────────
// LiveKit Room Delegate
//   Runs in the LiveKit internal thread; forwards commands to the ROS node.
// ─────────────────────────────────────────────────────────────────────────────
class RobotRoomDelegate : public livekit::RoomDelegate {
public:
    explicit RobotRoomDelegate(std::shared_ptr<LivekitTwist> node)
    : ros_node_(std::move(node)) {}

    void onUserPacketReceived(livekit::Room&,
                              const livekit::UserDataPacketEvent& event) override
    {
        if (event.topic == "control") {
            // Only accept packets from participants whose role == "controller"
            auto attrs = event.participant->attributes();
            if (attrs["role"] != "controller") return;

            if (event.data.size() != sizeof(RoverCommand)) {
                RCLCPP_WARN(ros_node_->get_logger(),
                            "Unexpected packet size: %zu (expected %zu)",
                            event.data.size(), sizeof(RoverCommand));
                return;
            }

            const RoverCommand* cmd =
                reinterpret_cast<const RoverCommand*>(event.data.data());
            ros_node_->enqueueCommand(*cmd);

        } else if (event.topic == "sync") {
            // Clock-sync packet: expects [phoneTime(u32)][rtt(u32)] = 8 bytes
            if (event.data.size() >= 8) {
                uint32_t phoneTime, rtt;
                std::memcpy(&phoneTime, event.data.data(),     4);
                std::memcpy(&rtt,       event.data.data() + 4, 4);
                ros_node_->latencyManager()->handleSyncPacket(phoneTime, rtt);
            }
        }
    }

    void onParticipantConnected(livekit::Room&,
                                const livekit::ParticipantConnectedEvent& event) override
    {
        auto  attrs = event.participant->attributes();
        std::string role = attrs.count("role") ? attrs.at("role") : "unknown";
        RCLCPP_INFO(ros_node_->get_logger(),
                    "Participant connected: %s  role: %s",
                    (*event.participant).identity().c_str(), role.c_str());
    }

private:
    std::shared_ptr<LivekitTwist> ros_node_;
};

// ─────────────────────────────────────────────────────────────────────────────
// main
// ─────────────────────────────────────────────────────────────────────────────
int main(int argc, char* argv[]) {

    // Load .env (LIVEKIT_URL, LIVEKIT_TOKEN)
    dotenv::init();

    const std::string url   = getenvOrEmpty("LIVEKIT_URL");
    const std::string token = getenvOrEmpty("LIVEKIT_TOKEN");

    if (url.empty() || token.empty()) {
        std::cerr << "[main] LIVEKIT_URL and LIVEKIT_TOKEN must be set in .env\n";
        return 1;
    }

    std::signal(SIGINT,  handleSignal);
#ifdef SIGTERM
    std::signal(SIGTERM, handleSignal);
#endif

    // ── ROS 2 init ───────────────────────────────────────────────────────────
    rclcpp::init(argc, argv);
    auto ros_node = std::make_shared<LivekitTwist>();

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