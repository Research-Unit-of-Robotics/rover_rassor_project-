#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/command_dispatcher.hpp"
#include "livekit_client/latency_manager.hpp"
#include "livekit_client/room_delegate.hpp"
#include "rover_payload.pb.h"

#include <string>
#include <cstring>
#include <cmath>
#include <mutex>
#include <lz4.h>

#include <rclcpp_components/register_node_macro.hpp>

inline uint64_t toMicroseconds(const builtin_interfaces::msg::Time & stamp) {
    return static_cast<uint64_t>(stamp.sec) * 1'000'000ULL +
           static_cast<uint64_t>(stamp.nanosec) / 1'000ULL;
}

LivekitTwist::LivekitTwist(const rclcpp::NodeOptions & options)
: Node("livekit_node", options),
  dispatcher_(std::make_shared<CommandDispatcher>()),
  latency_mgr_(std::make_shared<LatencyManager>()),
  telemetry_seq_(0),
  depth_seq_(0)
{
    declare_parameter<std::string>("livekit_url", "");
    declare_parameter<std::string>("livekit_token", "");

    declare_parameter<int>("video_width", 640);
    declare_parameter<int>("video_height", 480);
    declare_parameter<int>("video_max_bitrate_kbps", 1500);
    declare_parameter<double>("video_max_fps", 20.0);
    video_width_  = get_parameter("video_width").as_int();
    video_height_ = get_parameter("video_height").as_int();

    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);

    rclcpp::SubscriptionOptions sub_options;
    sub_options.use_intra_process_comm = rclcpp::IntraProcessSetting::Enable;

    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "image_raw", rclcpp::QoS(1).best_effort(),
        std::bind(&LivekitTwist::imageCallback, this, std::placeholders::_1),
        sub_options);

    depth_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "depth/image_rect_raw", rclcpp::QoS(1).best_effort(),
        std::bind(&LivekitTwist::depthCallback, this, std::placeholders::_1),
        sub_options);

    depth_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "depth/camera_info", rclcpp::QoS(1).best_effort(),
        std::bind(&LivekitTwist::depthInfoCallback, this, std::placeholders::_1),
        sub_options);

    color_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "color/camera_info", rclcpp::QoS(1).best_effort(),
        std::bind(&LivekitTwist::colorInfoCallback, this, std::placeholders::_1),
        sub_options);

    // realsense2_camera publica "imu" con rclcpp::QoS(5) (RELIABLE) en rs_node_setup.cpp:28
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu", rclcpp::QoS(5),
        std::bind(&LivekitTwist::imuCallback, this, std::placeholders::_1));

    imu_best_effort_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS(),
        std::bind(&LivekitTwist::imuCallback, this, std::placeholders::_1),
        sub_options);

    joint_state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS(),
        std::bind(&LivekitTwist::jointStateCallback, this, std::placeholders::_1),
        sub_options);

    dispatch_timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&LivekitTwist::dispatchCallback, this));

    config_timer_ = create_wall_timer(std::chrono::seconds(1), [this] {
        if (!config_ready_) return;
        std::shared_ptr<livekit::LocalDataTrack> track;
        { std::lock_guard<std::mutex> l(room_mutex_); track = config_track_; }
        if (track) {
            std::lock_guard<std::mutex> cl(config_mutex_);
            track->tryPush(config_payload_.data(), config_payload_.size());
        }
    });

    // Inicializar configuración base (para que IMU y cámaras se anuncien aunque joint_states no publique)
    buildConfigPayload({});

    connect_thread_ = std::thread([this] { connectAndPublish(); });

    RCLCPP_INFO(get_logger(), "LivekitTwist node loaded with IMU-LiDAR timestamp sync.");
}

LivekitTwist::~LivekitTwist() {
    RCLCPP_INFO(get_logger(), "Shutting down LivekitTwist node...");
    shutting_down_ = true;
    if (connect_thread_.joinable()) connect_thread_.join();

    releaseLivekitResources();

    if (room_) room_->setDelegate(nullptr);
    room_.reset();
    livekit::shutdown();
}

void LivekitTwist::enqueueCommand(const RoverCommand& cmd) {
    dispatcher_->enqueue(cmd);
}


void LivekitTwist::connectAndPublish() {
    const std::string url   = get_parameter("livekit_url").as_string();
    const std::string token = get_parameter("livekit_token").as_string();

    if (url.empty() || token.empty()) {
        RCLCPP_WARN(get_logger(), "Parameters 'livekit_url' and 'livekit_token' are required.");
        return;
    }

    livekit::initialize();
    livekit::setLogLevel(livekit::LogLevel::Info);

    lk_delegate_ = std::make_shared<RobotRoomDelegate>(this);
    auto room = std::make_unique<livekit::Room>();
    room->setDelegate(lk_delegate_.get());

    livekit::RoomOptions options;
    options.auto_subscribe = true;
    options.dynacast       = false;

    RCLCPP_INFO(get_logger(), "Connecting to LiveKit: %s", url.c_str());
    try {
        if (!room->connect(url, token, options)) {
            RCLCPP_FATAL(get_logger(), "Failed to connect to LiveKit room (returned false).");
            return;
        }
    } catch (const std::exception& e) {
        RCLCPP_FATAL(get_logger(), "LiveKit connection threw an exception: %s", e.what());
        return;
    }
    if (shutting_down_) return;

    auto info = room->roomInfo();
    RCLCPP_INFO(get_logger(), "Connected to room '%s' participants=%d",
                info.name.c_str(), info.num_participants);

    auto lp = room->localParticipant().lock();
    if (!lp) {
        RCLCPP_FATAL(get_logger(), "No local participant after connect.");
        return;
    }

    // Video track
    auto source = std::make_shared<livekit::VideoSource>(video_width_, video_height_);
    auto vtrack = livekit::LocalVideoTrack::createLocalVideoTrack("camera", source);

    livekit::VideoEncodingOptions enc;
    enc.max_bitrate   = static_cast<std::uint64_t>(get_parameter("video_max_bitrate_kbps").as_int()) * 1000ULL;
    enc.max_framerate = get_parameter("video_max_fps").as_double();

    livekit::TrackPublishOptions opts;
    opts.source         = livekit::TrackSource::SOURCE_CAMERA;
    opts.video_codec    = livekit::VideoCodec::VP8;   
    opts.simulcast      = false;                      
    opts.video_encoding = enc;

    try {
        lp->publishTrack(vtrack, opts);   
    } catch (const std::exception& e) {
        RCLCPP_FATAL(get_logger(), "publishTrack failed: %s", e.what());
        return;
    }

    // Data tracks
    auto res_depth     = lp->publishDataTrack("depth");
    auto res_telemetry = lp->publishDataTrack("joint_state");
    auto res_config    = lp->publishDataTrack("config");
    if (!res_depth || !res_telemetry || !res_config) {
        RCLCPP_ERROR(get_logger(), "One or more data tracks failed to publish.");
    }

    {
        std::lock_guard<std::mutex> lock(room_mutex_);
        room_            = std::move(room);
        video_source_    = source;
        video_track_     = vtrack;
        depth_track_     = res_depth     ? res_depth.value()     : nullptr;
        telemetry_track_ = res_telemetry ? res_telemetry.value() : nullptr;
        config_track_    = res_config    ? res_config.value()    : nullptr;
    }
    RCLCPP_INFO(get_logger(), "Published video track %dx%d and data tracks.",
                video_width_, video_height_);
}

void LivekitTwist::releaseLivekitResources() {
    std::lock_guard<std::mutex> lock(room_mutex_);
    video_track_.reset();
    video_source_.reset();
    depth_track_.reset();
    telemetry_track_.reset();
    config_track_.reset();
}

void LivekitTwist::dispatchCallback() {
    RoverCommand cmd;
    while (dispatcher_->dequeue(cmd)) {
        uint32_t latency = latency_mgr_->calculateOneWayLatency(cmd.timestamp);
        (void)latency;
        geometry_msgs::msg::TwistStamped twist;
        twist.header.stamp    = now();
        twist.header.frame_id = "base_link";
        twist.twist.linear.x  = static_cast<double>(cmd.x);
        twist.twist.angular.z = static_cast<double>(cmd.y);
        cmd_pub_->publish(twist);
    }
}

void LivekitTwist::buildConfigPayload(const std::vector<std::string>& joint_names) {
    std::lock_guard<std::mutex> lock(config_mutex_);
    if (!joint_names.empty()) {
        cached_joint_names_ = joint_names;
    }

    rover::protocol::RobotConfig config;
    config.set_schema_version(1);
    config.set_imu_frame_id("imu_link");
    for (const auto& name : cached_joint_names_) config.add_joint_names(name);

    for (int i = 0; i < 9; ++i) {
        config.add_imu_orientation_cov(i % 4 == 0 ? 0.01  : 0.0);
        config.add_imu_angular_vel_cov(i % 4 == 0 ? 0.001 : 0.0);
        config.add_imu_linear_acc_cov(i % 4 == 0 ? 0.01  : 0.0);
    }

    auto fill_cam_info = [](rover::protocol::CameraInfo* proto_cam,
                            const sensor_msgs::msg::CameraInfo& ros_cam,
                            float depth_scale) {
        proto_cam->set_frame_id(ros_cam.header.frame_id);
        proto_cam->set_width(ros_cam.width);
        proto_cam->set_height(ros_cam.height);
        proto_cam->set_distortion_model(ros_cam.distortion_model);
        for (double val : ros_cam.d) proto_cam->add_d(val);
        for (double val : ros_cam.k) proto_cam->add_k(val);
        for (double val : ros_cam.r) proto_cam->add_r(val);
        for (double val : ros_cam.p) proto_cam->add_p(val);
        proto_cam->set_depth_scale_m(depth_scale);
    };

    if (has_depth_info_) {
        fill_cam_info(config.mutable_depth_camera(), depth_cam_info_, 0.001f);
    }
    if (has_color_info_) {
        fill_cam_info(config.mutable_rgb_camera(), color_cam_info_, 0.0f);
    }

    config_payload_.resize(config.ByteSizeLong());
    config.SerializeToArray(config_payload_.data(), static_cast<int>(config_payload_.size()));
    config_ready_ = true;
}

void LivekitTwist::publishTelemetryPacket(uint64_t timestamp_us, const sensor_msgs::msg::Imu* imu_sample) {
    std::shared_ptr<livekit::LocalDataTrack> track;
    { std::lock_guard<std::mutex> l(room_mutex_); track = telemetry_track_; }
    if (!track) return;

    std::lock_guard<std::mutex> send_lock(telem_send_mutex_);
    telem_pb_.Clear();
    telem_pb_.set_sequence_id(telemetry_seq_++);
    telem_pb_.set_timestamp_us(timestamp_us);

    {
        std::lock_guard<std::mutex> l(data_mutex_);
        if (has_joint_state_) {
            const size_t n = latest_joint_state_.position.size();
            for (double v : latest_joint_state_.position) telem_pb_.add_joint_position_rad(static_cast<float>(v));
            if (latest_joint_state_.velocity.size() == n)
                for (double v : latest_joint_state_.velocity) telem_pb_.add_joint_velocity_rad_s(static_cast<float>(v));
            if (latest_joint_state_.effort.size() == n)
                for (double v : latest_joint_state_.effort) telem_pb_.add_joint_effort_nm(static_cast<float>(v));
        }

        const sensor_msgs::msg::Imu* src_imu = imu_sample ? imu_sample : (has_imu_ ? &latest_imu_ : nullptr);
        if (src_imu) {
            auto* imu = telem_pb_.mutable_imu();
            auto set3 = [](auto* d, const auto& s) { d->set_x(s.x); d->set_y(s.y); d->set_z(s.z); };
            set3(imu->mutable_linear_acceleration(), src_imu->linear_acceleration);
            set3(imu->mutable_angular_velocity(),    src_imu->angular_velocity);
            auto* q = imu->mutable_orientation();
            q->set_x(src_imu->orientation.x); q->set_y(src_imu->orientation.y);
            q->set_z(src_imu->orientation.z); q->set_w(src_imu->orientation.w);
        }
    }

    telem_serialize_buf_.clear();
    if (telem_pb_.SerializeToString(&telem_serialize_buf_)) {
        auto result = track->tryPush(
            reinterpret_cast<const uint8_t*>(telem_serialize_buf_.data()), telem_serialize_buf_.size());
        if (!result) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Failed to push telemetry to DataTrack.");
        }
    }
}

// Callbacks

void LivekitTwist::imageCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame) return;

    std::shared_ptr<livekit::VideoSource> source;
    { std::lock_guard<std::mutex> l(room_mutex_); source = video_source_; }
    if (!source) return;   

    if (static_cast<int>(frame->width)  != video_width_ ||
        static_cast<int>(frame->height) != video_height_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Frame %ux%u != configured %dx%d, dropped (set video_width/video_height)",
            frame->width, frame->height, video_width_, video_height_);
        return;
    }

    livekit::VideoBufferType buf_type;
    if      (frame->encoding == "rgba8") buf_type = livekit::VideoBufferType::RGBA;
    else if (frame->encoding == "bgra8") buf_type = livekit::VideoBufferType::BGRA;
    else if (frame->encoding == "rgb8")  buf_type = livekit::VideoBufferType::RGB24;
    else return;

    livekit::VideoCaptureOptions capture_opts;
    capture_opts.timestamp_us = toMicroseconds(frame->header.stamp);
    capture_opts.rotation     = livekit::VideoRotation::VIDEO_ROTATION_0;

    livekit::VideoFrame vf(
        static_cast<int>(frame->width), static_cast<int>(frame->height),
        buf_type, std::move(frame->data));

    source->captureFrame(vf, capture_opts);
}

void LivekitTwist::depthCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame) return;

    std::shared_ptr<livekit::LocalDataTrack> track;
    { std::lock_guard<std::mutex> l(room_mutex_); track = depth_track_; }
    if (!track) return;

    const uint64_t depth_ts_us = toMicroseconds(frame->header.stamp);

    depth_pb_.Clear();
    depth_pb_.set_sequence_id(depth_seq_++);
    depth_pb_.set_timestamp_us(depth_ts_us);
    depth_pb_.set_width(frame->width);
    depth_pb_.set_height(frame->height);

    if      (frame->encoding == "16UC1") depth_pb_.set_encoding(rover::protocol::ENCODING_16UC1);
    else if (frame->encoding == "32FC1") depth_pb_.set_encoding(rover::protocol::ENCODING_32FC1);
    else                                 depth_pb_.set_encoding(rover::protocol::ENCODING_UNKNOWN);

    const int src_size = static_cast<int>(frame->data.size());
    const int max_dst  = LZ4_compressBound(src_size);
    lz4_buf_.resize(max_dst);

    const int csize = LZ4_compress_default(
        reinterpret_cast<const char*>(frame->data.data()),
        lz4_buf_.data(), src_size, max_dst);

    if (csize > 0) {
        depth_pb_.set_compression(rover::protocol::COMPRESSION_LZ4);
        depth_pb_.set_uncompressed_size(src_size);
        depth_pb_.set_data(lz4_buf_.data(), csize);
    } else {
        depth_pb_.set_compression(rover::protocol::COMPRESSION_NONE);
        depth_pb_.set_uncompressed_size(src_size);
        depth_pb_.set_data(frame->data.data(), src_size);
    }

    serialize_buf_.clear();
    if (depth_pb_.SerializeToString(&serialize_buf_)) {
        auto result = track->tryPush(
            reinterpret_cast<const uint8_t*>(serialize_buf_.data()), serialize_buf_.size());
        if (!result) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Failed to push depth frame to DataTrack.");
        }
    }

    // Sincronizar IMU con el frame de LiDAR usando el buffer de timestamps del L515
    sensor_msgs::msg::Imu synced_imu;
    bool found_imu = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (!imu_buffer_.empty()) {
            uint64_t best_diff = UINT64_MAX;
            for (const auto& candidate : imu_buffer_) {
                uint64_t c_us = toMicroseconds(candidate.header.stamp);
                uint64_t diff = (c_us > depth_ts_us) ? (c_us - depth_ts_us) : (depth_ts_us - c_us);
                if (diff < best_diff) {
                    best_diff = diff;
                    synced_imu = candidate;
                    found_imu = true;
                }
            }
        } else if (has_imu_) {
            synced_imu = latest_imu_;
            found_imu = true;
        }
        if (found_imu) {
            last_imu_push_us_ = depth_ts_us;
        }
    }
    if (found_imu) {
        // Publicar paquete IMU sincronizado al timestamp del LiDAR
        publishTelemetryPacket(depth_ts_us, &synced_imu);
    }
}

void LivekitTwist::depthInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg) {
    if (!msg) return;
    bool rebuild = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        if (!has_depth_info_ || depth_cam_info_.width != msg->width || depth_cam_info_.height != msg->height) {
            depth_cam_info_ = *msg;
            has_depth_info_ = true;
            rebuild = true;
        }
    }
    if (rebuild) buildConfigPayload({});
}

void LivekitTwist::colorInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg) {
    if (!msg) return;
    bool rebuild = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        if (!has_color_info_ || color_cam_info_.width != msg->width || color_cam_info_.height != msg->height) {
            color_cam_info_ = *msg;
            has_color_info_ = true;
            rebuild = true;
        }
    }
    if (rebuild) buildConfigPayload({});
}

void LivekitTwist::imuCallback(sensor_msgs::msg::Imu::UniquePtr msg) {
    if (!msg) return;
    const uint64_t imu_ts_us = toMicroseconds(msg->header.stamp);
    sensor_msgs::msg::Imu copy_msg = *msg;
    bool should_push = false;
    {
        std::lock_guard<std::mutex> lock(data_mutex_);
        latest_imu_ = copy_msg;
        has_imu_ = true;
        imu_buffer_.push_back(copy_msg);
        while (imu_buffer_.size() > 60) {
            imu_buffer_.pop_front();
        }
        // Enviar muestras intermedias a ~30 Hz aunque no haya joint_states
        if (imu_ts_us >= last_imu_push_us_ + 33'000ULL || imu_ts_us < last_imu_push_us_) {
            last_imu_push_us_ = imu_ts_us;
            should_push = true;
        }
    }
    if (should_push) {
        publishTelemetryPacket(imu_ts_us, &copy_msg);
    }
}

void LivekitTwist::jointStateCallback(sensor_msgs::msg::JointState::UniquePtr msg) {
    if (!msg) return;

    bool need_joints = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        need_joints = cached_joint_names_.empty() && !msg->name.empty();
    }
    if (!config_ready_ || need_joints) buildConfigPayload(msg->name);

    uint64_t ts_us = toMicroseconds(msg->header.stamp);
    {
        std::lock_guard<std::mutex> l(data_mutex_);
        latest_joint_state_ = *msg;
        has_joint_state_ = true;
        if (has_imu_) {
            ts_us = toMicroseconds(latest_imu_.header.stamp);
        }
    }
    publishTelemetryPacket(ts_us, nullptr);
}

RCLCPP_COMPONENTS_REGISTER_NODE(LivekitTwist)
