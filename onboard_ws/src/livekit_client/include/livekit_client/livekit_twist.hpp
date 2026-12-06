#pragma once

#include <rclcpp/rclcpp.hpp>
#include "rover_payload.pb.h"
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>

#include <livekit/local_participant.h>
#include "livekit/livekit.h"
#include "livekit/room.h"
#include "livekit/video_source.h"
#include "livekit/local_video_track.h"

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "livekit_client/types.hpp"

class CommandDispatcher;
class RobotRoomDelegate;

class LivekitTwist : public rclcpp::Node {
public:
    explicit LivekitTwist(const rclcpp::NodeOptions & options);
    ~LivekitTwist() override;

    void enqueueCommand(const RoverCommand& cmd);
    void handleControlLost(const char* reason);
    void requestReconnect();
    const std::string& requiredControlRole() const noexcept { return control_required_role_; }

private:
    enum class DepthCompressionMethod {
        None,
        Lz4Default,
        Lz4Fast,
        Zstd
    };

    void dispatchCallback();
    void publishZeroTwist();

    void imageCallback(sensor_msgs::msg::Image::UniquePtr frame);
    void depthCallback(sensor_msgs::msg::Image::UniquePtr frame);
    void depthInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg);
    void colorInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg);
    void imuCallback(sensor_msgs::msg::Imu::UniquePtr msg);
    void jointStateCallback(sensor_msgs::msg::JointState::UniquePtr msg);

    void connectLoop();
    void buildConfigPayload();

    uint64_t stampOrNowUs(const builtin_interfaces::msg::Time& stamp) const;

    // ROS Publishers / Subscribers
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    rclcpp::TimerBase::SharedPtr dispatch_timer_;
    rclcpp::TimerBase::SharedPtr config_timer_;

    // LiveKit Room & Track handles (guarded by room_mutex_)
    std::mutex room_mutex_;
    std::shared_ptr<livekit::VideoSource> video_source_;
    std::shared_ptr<livekit::LocalVideoTrack> video_track_;
    std::shared_ptr<livekit::LocalDataTrack> depth_track_;
    std::shared_ptr<livekit::LocalDataTrack> telemetry_track_;
    std::shared_ptr<livekit::LocalDataTrack> config_track_;
    std::atomic<bool> tracks_ready_{false};

    // RobotConfig caching (guarded by config_mutex_)
    std::mutex config_mutex_;
    std::vector<std::string> cached_joint_names_;
    sensor_msgs::msg::CameraInfo depth_cam_info_;
    sensor_msgs::msg::CameraInfo color_cam_info_;
    std::string imu_frame_id_{"imu_link"};
    std::array<double, 9> imu_ori_cov_{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
    std::array<double, 9> imu_gyr_cov_{0.001, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.001};
    std::array<double, 9> imu_acc_cov_{0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
    bool has_depth_info_{false};
    bool has_color_info_{false};
    std::atomic<bool> has_imu_info_{false};
    std::atomic<bool> config_ready_{false};
    std::vector<uint8_t> config_payload_;

    // Software rate-limiting state (lock-free fast rejection before compression/serialization)
    uint64_t depth_gate_interval_us_{0};
    uint64_t imu_gate_interval_us_{0};
    std::atomic<uint64_t> last_depth_push_us_{0};
    std::atomic<uint64_t> last_imu_push_us_{0};

    std::shared_ptr<CommandDispatcher> dispatcher_;

    // Reusable serialization/compression buffers (each stream protected by its own mutex)
    std::mutex depth_send_mutex_;
    uint32_t depth_seq_{0};
    std::string serialize_buf_;
    std::vector<char> compress_buf_;
    std::vector<uint8_t> decimated_depth_buf_;
    rover::protocol::DepthFrame depth_pb_;

    // Bandwidth benchmarking counters (guarded by depth_send_mutex_)
    std::chrono::steady_clock::time_point stats_window_start_{std::chrono::steady_clock::now()};
    uint64_t stats_depth_raw_bytes_{0};
    uint64_t stats_depth_wire_bytes_{0};
    uint32_t stats_depth_frames_{0};

    std::mutex telem_send_mutex_;
    uint32_t telemetry_seq_{0};
    std::string telem_serialize_buf_;
    rover::protocol::VehicleTelemetry telem_pb_;

    // Connection worker & shutdown synchronization
    std::mutex lifecycle_mutex_;
    std::condition_variable shutdown_cv_;
    std::thread connect_thread_;
    std::atomic<bool> shutting_down_{false};
    std::atomic<bool> reconnect_requested_{false};

    // Video & Bandwidth experimentation parameters
    int video_width_{640};
    int video_height_{480};
    livekit::VideoCodec video_codec_{livekit::VideoCodec::VP8};
    livekit::VideoEncoderBackend video_encoder_backend_{livekit::VideoEncoderBackend::Auto};
    livekit::DegradationPreference video_degradation_{livekit::DegradationPreference::Balanced};
    bool video_simulcast_{false};
    bool room_dynacast_{false};
    bool video_convert_i420_{false};
    bool video_embed_timestamp_{true};

    DepthCompressionMethod depth_compression_{DepthCompressionMethod::Lz4Default};
    int depth_lz4_acceleration_{4};
    int depth_zstd_level_{1};
    int depth_decimation_{1};
    int depth_quantize_shift_{0};
    uint16_t depth_max_range_mm_{0};
    float depth_scale_m_{0.001f};
    bool enable_bandwidth_stats_{false};

    std::string control_required_role_;
};
