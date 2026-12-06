#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/command_dispatcher.hpp"
#include "livekit_client/room_delegate.hpp"
#include "rover_payload.pb.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <lz4.h>

#include <rclcpp_components/register_node_macro.hpp>

namespace {
std::mutex g_sdk_mutex;
int g_active_instances = 0;

inline uint64_t toMicroseconds(const builtin_interfaces::msg::Time & stamp) {
    return static_cast<uint64_t>(stamp.sec) * 1'000'000ULL +
           static_cast<uint64_t>(stamp.nanosec) / 1'000ULL;
}

inline uint64_t computeGateIntervalUs(double max_fps) {
    if (max_fps <= 0.0) return 0;
    const auto period_us = static_cast<uint64_t>(1'000'000.0 / max_fps);
    // Subtract a small jitter margin (up to 2 ms) so integer camera rate ratios
    // (e.g. 30 Hz -> 10 Hz or 15 Hz) do not skip extra frames on sub-ms sensor jitter.
    const uint64_t margin_us = std::min<uint64_t>(2'000ULL, period_us / 10ULL);
    return period_us - margin_us;
}

bool hasValidCovariance(const std::array<double, 9>& cov) {
    // ROS 2 convention: covariance[0] == -1 means unknown, all-zeros means unpopulated.
    if (cov[0] < 0.0) return false;
    for (double v : cov) {
        if (v != 0.0) return true;
    }
    return false;
}
} // namespace

LivekitTwist::LivekitTwist(const rclcpp::NodeOptions & options)
: Node("livekit_node", options),
  dispatcher_(std::make_shared<CommandDispatcher>())
{
    {
        std::lock_guard<std::mutex> lock(g_sdk_mutex);
        if (g_active_instances++ == 0) {
            livekit::initialize(livekit::LogLevel::Info);
        }
    }

    declare_parameter<std::string>("livekit_url", "");
    declare_parameter<std::string>("livekit_token", "");
    declare_parameter<std::string>("control_required_role", "");

    declare_parameter<int>("video_width", 640);
    declare_parameter<int>("video_height", 480);
    declare_parameter<int>("video_max_bitrate_kbps", 1500);
    declare_parameter<double>("video_max_fps", 20.0);
    declare_parameter<double>("depth_max_fps", 10.0);
    declare_parameter<double>("imu_max_fps", 30.0);
    declare_parameter<double>("depth_scale_m", 0.001);

    video_width_           = static_cast<int>(get_parameter("video_width").as_int());
    video_height_          = static_cast<int>(get_parameter("video_height").as_int());
    depth_scale_m_         = static_cast<float>(get_parameter("depth_scale_m").as_double());
    control_required_role_ = get_parameter("control_required_role").as_string();
    depth_gate_interval_us_ = computeGateIntervalUs(get_parameter("depth_max_fps").as_double());
    imu_gate_interval_us_   = computeGateIntervalUs(get_parameter("imu_max_fps").as_double());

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

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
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
        if (!config_ready_.load(std::memory_order_acquire) ||
            !tracks_ready_.load(std::memory_order_acquire)) {
            return;
        }
        std::shared_ptr<livekit::LocalDataTrack> track;
        { std::lock_guard<std::mutex> l(room_mutex_); track = config_track_; }
        if (track) {
            std::lock_guard<std::mutex> cl(config_mutex_);
            (void)track->tryPush(config_payload_.data(), config_payload_.size());
        }
    });

    buildConfigPayload();

    connect_thread_ = std::thread([this] { connectLoop(); });

    RCLCPP_INFO(get_logger(),
                "LivekitTwist loaded (video=%dx%d, depth_max_fps=%.1f, imu_max_fps=%.1f).",
                video_width_, video_height_,
                get_parameter("depth_max_fps").as_double(),
                get_parameter("imu_max_fps").as_double());
}

LivekitTwist::~LivekitTwist() {
    RCLCPP_INFO(get_logger(), "Shutting down LivekitTwist node...");

    if (dispatch_timer_) dispatch_timer_->cancel();
    if (config_timer_) config_timer_->cancel();
    image_sub_.reset();
    depth_sub_.reset();
    depth_info_sub_.reset();
    color_info_sub_.reset();
    imu_sub_.reset();
    joint_state_sub_.reset();

    {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        shutting_down_.store(true, std::memory_order_release);
    }
    shutdown_cv_.notify_all();

    if (connect_thread_.joinable()) {
        connect_thread_.join();
    }

    {
        std::lock_guard<std::mutex> lock(g_sdk_mutex);
        if (--g_active_instances == 0) {
            livekit::shutdown();
        }
    }
}

void LivekitTwist::enqueueCommand(const RoverCommand& cmd) {
    dispatcher_->setLatest(cmd);
}

void LivekitTwist::handleControlLost(const char* reason) {
    dispatcher_->clear();
    if (shutting_down_.load(std::memory_order_acquire)) return;
    RCLCPP_WARN(get_logger(), "Control link interrupted (%s) — publishing zero velocity.", reason);
    publishZeroTwist();
}

void LivekitTwist::requestReconnect() {
    {
        std::lock_guard<std::mutex> lock(lifecycle_mutex_);
        reconnect_requested_.store(true, std::memory_order_release);
    }
    shutdown_cv_.notify_all();
}

void LivekitTwist::publishZeroTwist() {
    if (!cmd_pub_) return;
    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp    = now();
    twist.header.frame_id = "base_link";
    twist.twist.linear.x  = 0.0;
    twist.twist.angular.z = 0.0;
    cmd_pub_->publish(twist);
}

uint64_t LivekitTwist::stampOrNowUs(const builtin_interfaces::msg::Time& stamp) const {
    const uint64_t us = toMicroseconds(stamp);
    if (us > 0) return us;
    return static_cast<uint64_t>(now().nanoseconds()) / 1'000ULL;
}

void LivekitTwist::connectLoop() {
    const std::string url   = get_parameter("livekit_url").as_string();
    const std::string token = get_parameter("livekit_token").as_string();

    if (url.empty() || token.empty()) {
        RCLCPP_WARN(get_logger(), "Parameters 'livekit_url' and 'livekit_token' are required.");
        return;
    }

    auto backoff = std::chrono::seconds(1);
    constexpr auto kMaxBackoff = std::chrono::seconds(5);

    while (!shutting_down_.load(std::memory_order_acquire)) {
        auto delegate = std::make_shared<RobotRoomDelegate>(this);
        auto room     = std::make_unique<livekit::Room>();
        room->setDelegate(delegate.get());

        livekit::RoomOptions options;
        options.auto_subscribe  = true;
        options.dynacast        = false;
        options.join_retries    = 1;
        options.connect_timeout = std::chrono::milliseconds(5000);

        RCLCPP_INFO(get_logger(), "Connecting to LiveKit: %s", url.c_str());
        bool connected = false;
        try {
            connected = room->connect(url, token, options);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "LiveKit connect threw exception: %s", e.what());
        }

        if (!connected || shutting_down_.load(std::memory_order_acquire)) {
            delegate->clearSubscriptions(room.get());
            room->setDelegate(nullptr);
            room.reset();

            if (shutting_down_.load(std::memory_order_acquire)) break;

            RCLCPP_WARN(get_logger(), "LiveKit connection failed; retrying in %lds...",
                        static_cast<long>(backoff.count()));
            std::unique_lock<std::mutex> lock(lifecycle_mutex_);
            shutdown_cv_.wait_for(lock, backoff, [this] {
                return shutting_down_.load(std::memory_order_acquire);
            });
            backoff = std::min(backoff * 2, kMaxBackoff);
            continue;
        }

        auto lp = room->localParticipant().lock();
        if (!lp) {
            RCLCPP_ERROR(get_logger(), "No local participant after connect; retrying...");
            delegate->clearSubscriptions(room.get());
            room->setDelegate(nullptr);
            room.reset();
            continue;
        }

        auto info = room->roomInfo();
        RCLCPP_INFO(get_logger(), "Connected to room '%s' (participants=%u)",
                    info.name.c_str(), info.num_participants);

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

        bool video_ok = false;
        try {
            lp->publishTrack(vtrack, opts);
            video_ok = true;
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "publishTrack failed: %s", e.what());
        }

        if (!video_ok) {
            delegate->clearSubscriptions(room.get());
            room->setDelegate(nullptr);
            room->disconnect();
            room.reset();
            std::unique_lock<std::mutex> lock(lifecycle_mutex_);
            shutdown_cv_.wait_for(lock, backoff, [this] {
                return shutting_down_.load(std::memory_order_acquire);
            });
            backoff = std::min(backoff * 2, kMaxBackoff);
            continue;
        }

        auto res_depth     = lp->publishDataTrack("depth");
        auto res_telemetry = lp->publishDataTrack("joint_state");
        auto res_config    = lp->publishDataTrack("config");
        if (!res_depth || !res_telemetry || !res_config) {
            RCLCPP_ERROR(get_logger(), "One or more data tracks failed to publish.");
        }

        {
            std::lock_guard<std::mutex> lock(room_mutex_);
            video_source_    = source;
            video_track_     = vtrack;
            depth_track_     = res_depth     ? res_depth.value()     : nullptr;
            telemetry_track_ = res_telemetry ? res_telemetry.value() : nullptr;
            config_track_    = res_config    ? res_config.value()    : nullptr;
        }

        {
            std::lock_guard<std::mutex> lock(lifecycle_mutex_);
            reconnect_requested_.store(false, std::memory_order_release);
        }
        tracks_ready_.store(true, std::memory_order_release);
        backoff = std::chrono::seconds(1);

        RCLCPP_INFO(get_logger(), "Published video track %dx%d and data tracks.",
                    video_width_, video_height_);

        // Park connection thread until shutdown or permanent room disconnect
        {
            std::unique_lock<std::mutex> lock(lifecycle_mutex_);
            shutdown_cv_.wait(lock, [this] {
                return shutting_down_.load(std::memory_order_acquire) ||
                       reconnect_requested_.load(std::memory_order_acquire);
            });
        }

        tracks_ready_.store(false, std::memory_order_release);
        {
            std::lock_guard<std::mutex> lock(room_mutex_);
            video_track_.reset();
            video_source_.reset();
            depth_track_.reset();
            telemetry_track_.reset();
            config_track_.reset();
        }

        delegate->clearSubscriptions(room.get());
        room->setDelegate(nullptr);
        room->disconnect();
        room.reset();

        if (!shutting_down_.load(std::memory_order_acquire)) {
            RCLCPP_WARN(get_logger(), "Reconnecting to LiveKit in 1s...");
            std::unique_lock<std::mutex> lock(lifecycle_mutex_);
            shutdown_cv_.wait_for(lock, std::chrono::seconds(1), [this] {
                return shutting_down_.load(std::memory_order_acquire);
            });
        }
    }
}

void LivekitTwist::dispatchCallback() {
    RoverCommand cmd;
    if (!dispatcher_->takeLatest(cmd)) return;

    geometry_msgs::msg::TwistStamped twist;
    twist.header.stamp    = now();
    twist.header.frame_id = "base_link";
    twist.twist.linear.x  = static_cast<double>(cmd.x);
    twist.twist.angular.z = static_cast<double>(cmd.y);
    cmd_pub_->publish(twist);
}

void LivekitTwist::buildConfigPayload() {
    std::lock_guard<std::mutex> lock(config_mutex_);

    rover::protocol::RobotConfig config;
    config.set_schema_version(1);
    config.set_imu_frame_id(imu_frame_id_);
    for (const auto& name : cached_joint_names_) config.add_joint_names(name);

    for (size_t i = 0; i < 9; ++i) {
        config.add_imu_orientation_cov(imu_ori_cov_[i]);
        config.add_imu_angular_vel_cov(imu_gyr_cov_[i]);
        config.add_imu_linear_acc_cov(imu_acc_cov_[i]);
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
        fill_cam_info(config.mutable_depth_camera(), depth_cam_info_, depth_scale_m_);
    }
    if (has_color_info_) {
        fill_cam_info(config.mutable_rgb_camera(), color_cam_info_, 0.0f);
    }

    config_payload_.resize(config.ByteSizeLong());
    config.SerializeToArray(config_payload_.data(), static_cast<int>(config_payload_.size()));
    config_ready_.store(true, std::memory_order_release);
}

// Callbacks

void LivekitTwist::imageCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame || !tracks_ready_.load(std::memory_order_acquire)) return;

    if (static_cast<int>(frame->width)  != video_width_ ||
        static_cast<int>(frame->height) != video_height_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Frame %ux%u != configured %dx%d, dropped (set video_width/video_height)",
            frame->width, frame->height, video_width_, video_height_);
        return;
    }

    livekit::VideoBufferType buf_type;
    size_t bpp = 0;
    if      (frame->encoding == "rgba8") { buf_type = livekit::VideoBufferType::RGBA;  bpp = 4; }
    else if (frame->encoding == "bgra8") { buf_type = livekit::VideoBufferType::BGRA;  bpp = 4; }
    else if (frame->encoding == "rgb8")  { buf_type = livekit::VideoBufferType::RGB24; bpp = 3; }
    else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Unsupported image encoding '%s' (expected rgb8/rgba8/bgra8)",
            frame->encoding.c_str());
        return;
    }

    const size_t row_bytes     = static_cast<size_t>(frame->width) * bpp;
    const size_t expected_size = row_bytes * static_cast<size_t>(frame->height);
    if (frame->data.size() < expected_size) return;

    std::shared_ptr<livekit::VideoSource> source;
    { std::lock_guard<std::mutex> l(room_mutex_); source = video_source_; }
    if (!source) return;

    std::vector<uint8_t> pixels;
    if (frame->step == row_bytes && frame->data.size() == expected_size) {
        pixels = std::move(frame->data);
    } else if (frame->step >= row_bytes &&
               frame->data.size() >= static_cast<size_t>(frame->step) * frame->height) {
        pixels.resize(expected_size);
        for (uint32_t y = 0; y < frame->height; ++y) {
            std::memcpy(pixels.data() + y * row_bytes,
                        frame->data.data() + static_cast<size_t>(y) * frame->step,
                        row_bytes);
        }
    } else {
        return;
    }

    livekit::VideoCaptureOptions capture_opts;
    capture_opts.timestamp_us = static_cast<int64_t>(stampOrNowUs(frame->header.stamp));
    capture_opts.rotation     = livekit::VideoRotation::VIDEO_ROTATION_0;

    livekit::VideoFrame vf(
        static_cast<int>(frame->width), static_cast<int>(frame->height),
        buf_type, std::move(pixels));

    source->captureFrame(vf, capture_opts);
}

void LivekitTwist::depthCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame || !tracks_ready_.load(std::memory_order_acquire)) return;

    // Ultra-lightweight software FPS limiter: drop excess frames before any mutex,
    // compression, or protobuf serialization work occurs.
    const uint64_t depth_ts_us = stampOrNowUs(frame->header.stamp);
    if (depth_gate_interval_us_ > 0) {
        const uint64_t prev_us = last_depth_push_us_.load(std::memory_order_relaxed);
        if (prev_us != 0 && depth_ts_us >= prev_us &&
            (depth_ts_us - prev_us) < depth_gate_interval_us_) {
            return;
        }
        last_depth_push_us_.store(depth_ts_us, std::memory_order_relaxed);
    }

    std::shared_ptr<livekit::LocalDataTrack> track;
    { std::lock_guard<std::mutex> l(room_mutex_); track = depth_track_; }
    if (!track) return;

    std::lock_guard<std::mutex> send_lock(depth_send_mutex_);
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
}

void LivekitTwist::depthInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg) {
    if (!msg) return;
    bool rebuild = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        if (!has_depth_info_ || depth_cam_info_ != *msg) {
            depth_cam_info_ = *msg;
            has_depth_info_ = true;
            rebuild = true;
        }
    }
    if (rebuild) buildConfigPayload();
}

void LivekitTwist::colorInfoCallback(sensor_msgs::msg::CameraInfo::UniquePtr msg) {
    if (!msg) return;
    bool rebuild = false;
    {
        std::lock_guard<std::mutex> lock(config_mutex_);
        if (!has_color_info_ || color_cam_info_ != *msg) {
            color_cam_info_ = *msg;
            has_color_info_ = true;
            rebuild = true;
        }
    }
    if (rebuild) buildConfigPayload();
}

void LivekitTwist::imuCallback(sensor_msgs::msg::Imu::UniquePtr msg) {
    if (!msg) return;

    if (!has_imu_info_.exchange(true, std::memory_order_acq_rel)) {
        bool rebuild = false;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            if (!msg->header.frame_id.empty() && imu_frame_id_ != msg->header.frame_id) {
                imu_frame_id_ = msg->header.frame_id;
                rebuild = true;
            }
            if (hasValidCovariance(msg->orientation_covariance)) {
                imu_ori_cov_ = msg->orientation_covariance;
                rebuild = true;
            }
            if (hasValidCovariance(msg->angular_velocity_covariance)) {
                imu_gyr_cov_ = msg->angular_velocity_covariance;
                rebuild = true;
            }
            if (hasValidCovariance(msg->linear_acceleration_covariance)) {
                imu_acc_cov_ = msg->linear_acceleration_covariance;
                rebuild = true;
            }
        }
        if (rebuild) buildConfigPayload();
    }

    if (!tracks_ready_.load(std::memory_order_acquire)) return;

    const uint64_t imu_ts_us = stampOrNowUs(msg->header.stamp);
    if (imu_gate_interval_us_ > 0) {
        const uint64_t prev_us = last_imu_push_us_.load(std::memory_order_relaxed);
        if (prev_us != 0 && imu_ts_us >= prev_us &&
            (imu_ts_us - prev_us) < imu_gate_interval_us_) {
            return;
        }
        last_imu_push_us_.store(imu_ts_us, std::memory_order_relaxed);
    }

    std::shared_ptr<livekit::LocalDataTrack> track;
    { std::lock_guard<std::mutex> l(room_mutex_); track = telemetry_track_; }
    if (!track) return;

    std::lock_guard<std::mutex> send_lock(telem_send_mutex_);
    telem_pb_.Clear();
    telem_pb_.set_sequence_id(telemetry_seq_++);
    telem_pb_.set_timestamp_us(imu_ts_us);

    auto* imu = telem_pb_.mutable_imu();
    auto set3 = [](auto* d, const auto& s) { d->set_x(s.x); d->set_y(s.y); d->set_z(s.z); };
    set3(imu->mutable_linear_acceleration(), msg->linear_acceleration);
    set3(imu->mutable_angular_velocity(),    msg->angular_velocity);
    auto* q = imu->mutable_orientation();
    q->set_x(msg->orientation.x); q->set_y(msg->orientation.y);
    q->set_z(msg->orientation.z); q->set_w(msg->orientation.w);

    telem_serialize_buf_.clear();
    if (telem_pb_.SerializeToString(&telem_serialize_buf_)) {
        auto result = track->tryPush(
            reinterpret_cast<const uint8_t*>(telem_serialize_buf_.data()),
            telem_serialize_buf_.size());
        if (!result) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Failed to push IMU telemetry to DataTrack.");
        }
    }
}

void LivekitTwist::jointStateCallback(sensor_msgs::msg::JointState::UniquePtr msg) {
    if (!msg) return;

    if (!msg->name.empty()) {
        bool rebuild = false;
        {
            std::lock_guard<std::mutex> lock(config_mutex_);
            if (cached_joint_names_ != msg->name) {
                cached_joint_names_ = msg->name;
                rebuild = true;
            }
        }
        if (rebuild) buildConfigPayload();
    }

    if (!tracks_ready_.load(std::memory_order_acquire)) return;

    std::shared_ptr<livekit::LocalDataTrack> track;
    { std::lock_guard<std::mutex> l(room_mutex_); track = telemetry_track_; }
    if (!track) return;

    const uint64_t ts_us = stampOrNowUs(msg->header.stamp);

    std::lock_guard<std::mutex> send_lock(telem_send_mutex_);
    telem_pb_.Clear();
    telem_pb_.set_sequence_id(telemetry_seq_++);
    telem_pb_.set_timestamp_us(ts_us);

    const size_t n = msg->position.size();
    for (double v : msg->position) telem_pb_.add_joint_position_rad(static_cast<float>(v));
    if (msg->velocity.size() == n) {
        for (double v : msg->velocity) telem_pb_.add_joint_velocity_rad_s(static_cast<float>(v));
    }
    if (msg->effort.size() == n) {
        for (double v : msg->effort) telem_pb_.add_joint_effort_nm(static_cast<float>(v));
    }

    telem_serialize_buf_.clear();
    if (telem_pb_.SerializeToString(&telem_serialize_buf_)) {
        auto result = track->tryPush(
            reinterpret_cast<const uint8_t*>(telem_serialize_buf_.data()),
            telem_serialize_buf_.size());
        if (!result) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Failed to push JointState telemetry to DataTrack.");
        }
    }
}

RCLCPP_COMPONENTS_REGISTER_NODE(LivekitTwist)
