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

#include <deque>
#include <mutex>
#include <memory>
#include <atomic>
#include <thread>


#include "livekit_client/types.hpp"

class LatencyManager;
class CommandDispatcher;
class RobotRoomDelegate;

class LivekitTwist : public rclcpp::Node {
public:
    explicit LivekitTwist(const rclcpp::NodeOptions & options);
    ~LivekitTwist() override;

    void enqueueCommand(const RoverCommand& cmd);

private:
    void releaseLivekitResources();
    void dispatchCallback();

    void imageCallback(sensor_msgs::msg::Image::UniquePtr frame);
    void depthCallback(sensor_msgs::msg::Image::UniquePtr frame);
    void depthInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg);
    void colorInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg);
    void imuCallback(sensor_msgs::msg::Imu::UniquePtr msg);
    void jointStateCallback(sensor_msgs::msg::JointState::UniquePtr msg);

    void publishTelemetryPacket(uint64_t timestamp_us, const sensor_msgs::msg::Imu* imu_sample);
    void connectAndPublish();
    void buildConfigPayload(const std::vector<std::string>&);

    // ROS Publishers / Subscribers
    rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr color_info_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_best_effort_sub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;

    rclcpp::TimerBase::SharedPtr dispatch_timer_;

    // LiveKit Room state
    std::mutex room_mutex_;
    std::unique_ptr<livekit::Room> room_;
    std::shared_ptr<RobotRoomDelegate> lk_delegate_;
    std::shared_ptr<livekit::VideoSource> video_source_;
    std::shared_ptr<livekit::LocalVideoTrack> video_track_;

    // Data tracks
    std::shared_ptr<livekit::LocalDataTrack> depth_track_;
    std::shared_ptr<livekit::LocalDataTrack> telemetry_track_;
    std::shared_ptr<livekit::LocalDataTrack> config_track_;

    // Telemetry Caching, IMU-LiDAR Sync Buffer & Sequence Counters
    std::mutex data_mutex_;
    std::deque<sensor_msgs::msg::Imu> imu_buffer_;
    sensor_msgs::msg::Imu latest_imu_;
    sensor_msgs::msg::JointState latest_joint_state_;
    bool has_imu_{false};
    bool has_joint_state_{false};
    uint64_t last_imu_push_us_{0};

    std::mutex config_mutex_;
    std::vector<std::string> cached_joint_names_;
    sensor_msgs::msg::CameraInfo depth_cam_info_;
    sensor_msgs::msg::CameraInfo color_cam_info_;
    bool has_depth_info_{false};
    bool has_color_info_{false};

    uint32_t telemetry_seq_{0};
    uint32_t depth_seq_{0};

    std::shared_ptr<CommandDispatcher> dispatcher_;
    std::shared_ptr<LatencyManager> latency_mgr_;

    // Reusable buffers to avoid per-callback heap allocations
    std::mutex telem_send_mutex_;
    std::string serialize_buf_;              // protobuf serialization target
    std::string telem_serialize_buf_;        // telemetry protobuf serialization target
    std::vector<char> lz4_buf_;              // LZ4 compression scratch space
    rover::protocol::DepthFrame depth_pb_;   // reused protobuf message
    rover::protocol::VehicleTelemetry telem_pb_; // reused protobuf message
    

    std::thread                         connect_thread_;
    std::atomic<bool>                   shutting_down_{false};
    std::atomic<bool>                   config_ready_{false};
    rclcpp::TimerBase::SharedPtr        config_timer_;
    std::vector<uint8_t>                config_payload_;
    int                                 video_width_, video_height_;
};
