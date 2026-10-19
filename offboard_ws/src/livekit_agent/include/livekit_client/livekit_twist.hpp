#pragma once

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "livekit/livekit.h"
#include "livekit/room.h"
#include "livekit/room_delegate.h"
#include "livekit/remote_data_track.h"

#include <mutex>
#include <memory>
#include <string>
#include <vector>
#include <array>
#include <optional>
#include <unordered_map>
#include <chrono>

namespace rover {
namespace protocol {
class DepthFrame;
}
}

class LivekitAgent : public rclcpp::Node, public livekit::RoomDelegate {
public:
    explicit LivekitAgent(const rclcpp::NodeOptions & options);
    ~LivekitAgent() override;

    // ─────────────────────────────────────────────────────────────────────────────
    // LiveKit RoomDelegate Overrides
    // ─────────────────────────────────────────────────────────────────────────────
    void onDataTrackPublished(livekit::Room& room,
                              const livekit::DataTrackPublishedEvent& event) override;
                              
    void onDataTrackUnpublished(livekit::Room& room,
                                const livekit::DataTrackUnpublishedEvent& event) override;

private:
    void initLiveKit();

    void handleConfigData(const std::vector<uint8_t>& data);
    void handleDepthData(const std::vector<uint8_t>& data);
    void handleTelemetryData(const std::vector<uint8_t>& data);
    void processDepthFrame(const rover::protocol::DepthFrame& depth_msg);

    // ROS Publishers
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;

    rclcpp::TimerBase::SharedPtr init_timer_;

    // LiveKit Room state
    std::unique_ptr<livekit::Room> room_;

    // Received Configuration State
    std::mutex config_mutex_;
    std::vector<std::string> joint_names_;
    std::string imu_frame_id_;
    std::array<double, 9> imu_orientation_cov_;
    std::array<double, 9> imu_angular_vel_cov_;
    std::array<double, 9> imu_linear_acc_cov_;

    // Depth Frame Chunk Reassembly State
    struct PendingDepthFrame {
        uint32_t sequence_id{0};
        uint32_t total_chunks{0};
        uint32_t total_size{0};
        uint32_t received_chunks_count{0};
        std::chrono::steady_clock::time_point first_received_time;
        std::vector<std::vector<uint8_t>> chunks;
        std::vector<bool> chunk_received;
    };

    std::mutex depth_assembly_mutex_;
    std::unordered_map<uint32_t, PendingDepthFrame> pending_depth_frames_;
};