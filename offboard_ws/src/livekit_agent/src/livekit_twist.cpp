#include "livekit_client/livekit_twist.hpp"
#include "rover_payload.pb.h"

#include <cstring>
#include <algorithm>
#include <lz4.h>
#include <rclcpp_components/register_node_macro.hpp>

// Helper to convert microseconds to ROS 2 builtin_interfaces::msg::Time
inline builtin_interfaces::msg::Time fromMicroseconds(uint64_t us) {
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(us / 1'000'000ULL);
    stamp.nanosec = static_cast<uint32_t>((us % 1'000'000ULL) * 1'000ULL);
    return stamp;
}

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node  –  LivekitAgent
// ─────────────────────────────────────────────────────────────────────────────
LivekitAgent::LivekitAgent(const rclcpp::NodeOptions & options)
: Node("livekit_agent", options)
{
    declare_parameter<std::string>("livekit_url", "");
    declare_parameter<std::string>("livekit_token", "");

    // Publishers
    depth_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_rect_raw", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu", 10);
    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("joint_states", 10);

    // Timer: One-shot initialization
    init_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&LivekitAgent::initLiveKit, this));

    RCLCPP_INFO(get_logger(), "LivekitAgent node loaded. Awaiting incoming Protobuf telemetry.");
}

LivekitAgent::~LivekitAgent() {
    RCLCPP_INFO(get_logger(), "Shutting down LivekitAgent node...");
    if (room_) {
        room_->setDelegate(nullptr);
    }
    room_.reset();
    livekit::shutdown();
}

void LivekitAgent::initLiveKit() {
    init_timer_->cancel();

    std::string url   = get_parameter("livekit_url").as_string();
    std::string token = get_parameter("livekit_token").as_string();

    if (url.empty() || token.empty()) {
        RCLCPP_WARN(get_logger(), "Parameters 'livekit_url' and 'livekit_token' are required.");
        return;
    }

    livekit::initialize();
    livekit::setLogLevel(livekit::LogLevel::Info);

    room_ = std::make_unique<livekit::Room>();
    room_->setDelegate(this);

    livekit::RoomOptions options;
    options.auto_subscribe = true;

    RCLCPP_INFO(get_logger(), "Connecting to LiveKit: %s", url.c_str());

    if (!room_->connect(url, token, options)) {
        RCLCPP_FATAL(get_logger(), "Failed to connect to LiveKit room.");
        return;
    }

    RCLCPP_INFO(get_logger(), "Connected to LiveKit room. Listening for data channels.");
}

void LivekitAgent::onDataTrackPublished(livekit::Room& room,
                                        const livekit::DataTrackPublishedEvent& event) 
{
    std::string track_name = event.track->info().name;
    std::string sender_id  = event.track->publisherIdentity();
    RCLCPP_INFO(get_logger(), "Data track published: %s from %s", track_name.c_str(), sender_id.c_str());

    if (track_name == "config" || track_name == "depth" || track_name == "joint_state") {
        RCLCPP_INFO(get_logger(), "Subscribing to telemetry track from %s: %s", sender_id.c_str(), track_name.c_str());
        
        if (track_name == "depth") {
            auto remote_track = std::dynamic_pointer_cast<livekit::RemoteDataTrack>(event.track);
            if (!remote_track && event.track) {
                remote_track = event.track;
            }

            if (remote_track) {
                remote_track->setPipelineOptions({ .max_partial_frames = 10 });
                RCLCPP_INFO(get_logger(), "Applied PipelineOptions to depth track: max_partial_frames = 10");
            } else {
                RCLCPP_WARN(get_logger(), "Could not cast track to RemoteDataTrack to set PipelineOptions.");
            }
        }

        room.addOnDataFrameCallback(sender_id, track_name, 
            [this, track_name](const std::vector<std::uint8_t>& payload, std::optional<std::uint64_t> /*ts*/) {
                if (track_name == "config") {
                    handleConfigData(payload);
                } else if (track_name == "depth") {
                    handleDepthData(payload);
                } else if (track_name == "joint_state") {
                    handleTelemetryData(payload);
                }
            });
    }
}

void LivekitAgent::onDataTrackUnpublished(livekit::Room& /*room*/,
                                          const livekit::DataTrackUnpublishedEvent& event) 
{
    RCLCPP_INFO(get_logger(), "Data track unpublished: %s", event.sid.c_str());
}

void LivekitAgent::handleConfigData(const std::vector<uint8_t>& data) {
    rover::protocol::RobotConfig config_msg;
    if (!config_msg.ParseFromArray(data.data(), data.size())) {
        RCLCPP_WARN(get_logger(), "Failed to parse RobotConfig protobuf");
        return;
    }

    std::lock_guard<std::mutex> lock(config_mutex_);
    joint_names_.clear();
    for (int i = 0; i < config_msg.joint_names_size(); ++i) {
        joint_names_.push_back(config_msg.joint_names(i));
    }

    imu_frame_id_ = config_msg.imu_frame_id();
    
    // Cache IMU covariances
    imu_orientation_cov_.fill(0.0);
    imu_angular_vel_cov_.fill(0.0);
    imu_linear_acc_cov_.fill(0.0);

    for (int i = 0; i < std::min(9, config_msg.imu_orientation_cov_size()); ++i) {
        imu_orientation_cov_[i] = config_msg.imu_orientation_cov(i);
        imu_angular_vel_cov_[i] = config_msg.imu_angular_vel_cov(i);
        imu_linear_acc_cov_[i]  = config_msg.imu_linear_acc_cov(i);
    }

    RCLCPP_INFO(get_logger(), "Received static RobotConfig. Cached %zu joint names.", joint_names_.size());
}

void LivekitAgent::handleDepthData(const std::vector<uint8_t>& data) {
    rover::protocol::DepthFrame depth_msg;
    
    if (depth_msg.ParseFromArray(data.data(), data.size())) {
        processDepthFrame(depth_msg);
    } else {
        RCLCPP_WARN(get_logger(), "Failed to parse incoming data as a complete DepthFrame.");
    }
}

void LivekitAgent::processDepthFrame(const rover::protocol::DepthFrame& depth_msg) {
    sensor_msgs::msg::Image img;
    img.header.stamp = fromMicroseconds(depth_msg.timestamp_us());
    img.header.frame_id = "depth_camera_link"; 
    img.width = depth_msg.width();
    img.height = depth_msg.height();
    img.is_bigendian = false;

    uint32_t bytes_per_pixel = 1;
    if (depth_msg.encoding() == rover::protocol::ENCODING_16UC1) {
        img.encoding = "16UC1";
        bytes_per_pixel = 2;
    } else if (depth_msg.encoding() == rover::protocol::ENCODING_32FC1) {
        img.encoding = "32FC1";
        bytes_per_pixel = 4;
    } else {
        RCLCPP_WARN(get_logger(), "Received unknown depth encoding.");
        return;
    }
    img.step = img.width * bytes_per_pixel;
    img.data.resize(depth_msg.uncompressed_size());

    // Decompress LZ4 payload
    if (depth_msg.compression() == rover::protocol::COMPRESSION_LZ4) {
        int decompressed_size = LZ4_decompress_safe(
            depth_msg.data().data(),
            reinterpret_cast<char*>(img.data.data()),
            depth_msg.data().size(),
            depth_msg.uncompressed_size());

        if (decompressed_size < 0) {
            RCLCPP_ERROR(get_logger(), "LZ4 decompression failed for depth seq %u!", depth_msg.sequence_id());
            return;
        }
        RCLCPP_INFO(get_logger(), "Received depth frame seq %u (%zu bytes) decompressed using LZ4", depth_msg.sequence_id(), depth_msg.data().size());
    } else {
        // Uncompressed fallback
        std::memcpy(img.data.data(), depth_msg.data().data(), depth_msg.data().size());
    }

    depth_pub_->publish(img);
    RCLCPP_DEBUG(get_logger(), "Published reassembled depth image seq %u (%ux%u %s)",
                 depth_msg.sequence_id(), img.width, img.height, img.encoding.c_str());
}

void LivekitAgent::handleTelemetryData(const std::vector<uint8_t>& data) {
    rover::protocol::VehicleTelemetry telemetry_msg;
    if (!telemetry_msg.ParseFromArray(data.data(), data.size())) {
        return;
    }

    auto stamp = fromMicroseconds(telemetry_msg.timestamp_us());

    std::lock_guard<std::mutex> lock(config_mutex_);

    // 1. Publish JointStates
    if (!joint_names_.empty()) {
        sensor_msgs::msg::JointState js_msg;
        js_msg.header.stamp = stamp;
        js_msg.name = joint_names_;

        for (int i = 0; i < telemetry_msg.joint_position_rad_size(); ++i) {
            js_msg.position.push_back(telemetry_msg.joint_position_rad(i));
        }
        for (int i = 0; i < telemetry_msg.joint_velocity_rad_s_size(); ++i) {
            js_msg.velocity.push_back(telemetry_msg.joint_velocity_rad_s(i));
        }
        for (int i = 0; i < telemetry_msg.joint_effort_nm_size(); ++i) {
            js_msg.effort.push_back(telemetry_msg.joint_effort_nm(i));
        }

        joint_state_pub_->publish(js_msg);
    }

    // 2. Publish IMU
    if (telemetry_msg.has_imu()) {
        sensor_msgs::msg::Imu imu_msg;
        imu_msg.header.stamp = stamp;
        imu_msg.header.frame_id = imu_frame_id_.empty() ? "imu_link" : imu_frame_id_;

        const auto& imu_data = telemetry_msg.imu();
        
        imu_msg.linear_acceleration.x = imu_data.linear_acceleration().x();
        imu_msg.linear_acceleration.y = imu_data.linear_acceleration().y();
        imu_msg.linear_acceleration.z = imu_data.linear_acceleration().z();

        imu_msg.angular_velocity.x = imu_data.angular_velocity().x();
        imu_msg.angular_velocity.y = imu_data.angular_velocity().y();
        imu_msg.angular_velocity.z = imu_data.angular_velocity().z();

        imu_msg.orientation.x = imu_data.orientation().x();
        imu_msg.orientation.y = imu_data.orientation().y();
        imu_msg.orientation.z = imu_data.orientation().z();
        imu_msg.orientation.w = imu_data.orientation().w();

        imu_msg.orientation_covariance = imu_orientation_cov_;
        imu_msg.angular_velocity_covariance = imu_angular_vel_cov_;
        imu_msg.linear_acceleration_covariance = imu_linear_acc_cov_;

        imu_pub_->publish(imu_msg);
    }
}

RCLCPP_COMPONENTS_REGISTER_NODE(LivekitAgent)