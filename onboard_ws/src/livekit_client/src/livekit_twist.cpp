#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/command_dispatcher.hpp"
#include "livekit_client/room_delegate.hpp"
#include "rover_payload.pb.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <lz4.h>
#ifdef LIVEKIT_CLIENT_HAS_ZSTD
#include <zstd.h>
#endif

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
    const uint64_t margin_us = std::min<uint64_t>(2'000ULL, period_us / 10ULL);
    return period_us - margin_us;
}

std::string toLowerCopy(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

livekit::VideoCodec parseVideoCodec(const std::string& name, const rclcpp::Logger& logger) {
    const std::string s = toLowerCopy(name);
    if (s == "vp8")  return livekit::VideoCodec::VP8;
    if (s == "vp9")  return livekit::VideoCodec::VP9;
    if (s == "h264") return livekit::VideoCodec::H264;
    if (s == "av1")  return livekit::VideoCodec::AV1;
    if (s == "h265" || s == "hevc") return livekit::VideoCodec::H265;
    RCLCPP_WARN(logger, "Unknown video_codec '%s'; defaulting to VP8.", name.c_str());
    return livekit::VideoCodec::VP8;
}

livekit::VideoEncoderBackend parseEncoderBackend(const std::string& name, const rclcpp::Logger& logger) {
    const std::string s = toLowerCopy(name);
    if (s == "auto")     return livekit::VideoEncoderBackend::Auto;
    if (s == "software") return livekit::VideoEncoderBackend::Software;
    if (s == "hardware") return livekit::VideoEncoderBackend::Hardware;
    if (s == "vaapi")    return livekit::VideoEncoderBackend::Vaapi;
    if (s == "nvenc")    return livekit::VideoEncoderBackend::Nvenc;
    RCLCPP_WARN(logger, "Unknown video_encoder_backend '%s'; defaulting to Auto.", name.c_str());
    return livekit::VideoEncoderBackend::Auto;
}

livekit::DegradationPreference parseDegradation(const std::string& name, const rclcpp::Logger& logger) {
    const std::string s = toLowerCopy(name);
    if (s == "balanced")            return livekit::DegradationPreference::Balanced;
    if (s == "maintain_framerate")  return livekit::DegradationPreference::MaintainFramerate;
    if (s == "maintain_resolution") return livekit::DegradationPreference::MaintainResolution;
    if (s == "maintain_both")       return livekit::DegradationPreference::MaintainFramerateAndResolution;
    RCLCPP_WARN(logger, "Unknown video_degradation '%s'; defaulting to Balanced.", name.c_str());
    return livekit::DegradationPreference::Balanced;
}

bool hasValidCovariance(const std::array<double, 9>& cov) {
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

    // Video parameters & experimental codec/format options
    declare_parameter<int>("video_width", 640);
    declare_parameter<int>("video_height", 480);
    declare_parameter<int>("video_max_bitrate_kbps", 1200);
    declare_parameter<double>("video_max_fps", 15.0);
    declare_parameter<std::string>("video_codec", "vp8");
    declare_parameter<std::string>("video_encoder_backend", "auto");
    declare_parameter<std::string>("video_degradation", "balanced");
    declare_parameter<bool>("video_simulcast", false);
    declare_parameter<bool>("room_dynacast", false);
    declare_parameter<bool>("video_convert_i420", false);
    declare_parameter<bool>("video_embed_timestamp", true);

    // Depth & telemetry rate / compression / preprocessing parameters
    declare_parameter<double>("depth_max_fps", 10.0);
    declare_parameter<double>("imu_max_fps", 20.0);
    declare_parameter<double>("depth_scale_m", 0.001);
    declare_parameter<std::string>("depth_compression", "zstd"); // none | lz4 | lz4_fast | zstd
    declare_parameter<int>("depth_lz4_acceleration", 4);
    declare_parameter<int>("depth_zstd_level", 1);
    declare_parameter<int>("depth_decimation", 2);
    declare_parameter<int>("depth_quantize_shift", 2);
    declare_parameter<int>("depth_max_range_mm", 6000);
    declare_parameter<bool>("enable_bandwidth_stats", false);

    video_width_            = static_cast<int>(get_parameter("video_width").as_int());
    video_height_           = static_cast<int>(get_parameter("video_height").as_int());
    video_codec_            = parseVideoCodec(get_parameter("video_codec").as_string(), get_logger());
    video_encoder_backend_  = parseEncoderBackend(get_parameter("video_encoder_backend").as_string(), get_logger());
    video_degradation_      = parseDegradation(get_parameter("video_degradation").as_string(), get_logger());
    video_simulcast_        = get_parameter("video_simulcast").as_bool();
    room_dynacast_          = get_parameter("room_dynacast").as_bool();
    video_convert_i420_     = get_parameter("video_convert_i420").as_bool();
    video_embed_timestamp_  = get_parameter("video_embed_timestamp").as_bool();

    depth_scale_m_          = static_cast<float>(get_parameter("depth_scale_m").as_double());
    depth_lz4_acceleration_ = std::max(1, static_cast<int>(get_parameter("depth_lz4_acceleration").as_int()));
    depth_zstd_level_       = std::clamp(static_cast<int>(get_parameter("depth_zstd_level").as_int()), -5, 19);
    depth_decimation_       = std::clamp(static_cast<int>(get_parameter("depth_decimation").as_int()), 1, 8);
    depth_quantize_shift_   = std::clamp(static_cast<int>(get_parameter("depth_quantize_shift").as_int()), 0, 8);
    depth_max_range_mm_     = static_cast<uint16_t>(
        std::clamp<int64_t>(get_parameter("depth_max_range_mm").as_int(), 0, 65535));
    enable_bandwidth_stats_ = get_parameter("enable_bandwidth_stats").as_bool();
    control_required_role_  = get_parameter("control_required_role").as_string();

    const std::string comp_str = toLowerCopy(get_parameter("depth_compression").as_string());
    if (comp_str == "none") {
        depth_compression_ = DepthCompressionMethod::None;
    } else if (comp_str == "lz4") {
        depth_compression_ = DepthCompressionMethod::Lz4Default;
    } else if (comp_str == "lz4_fast") {
        depth_compression_ = DepthCompressionMethod::Lz4Fast;
    } else if (comp_str == "zstd") {
#ifdef LIVEKIT_CLIENT_HAS_ZSTD
        depth_compression_ = DepthCompressionMethod::Zstd;
#else
        RCLCPP_WARN(get_logger(),
                    "depth_compression='zstd' requested, but built without libzstd; falling back to lz4_fast.");
        depth_compression_ = DepthCompressionMethod::Lz4Fast;
#endif
    } else {
        RCLCPP_WARN(get_logger(), "Unknown depth_compression '%s'; defaulting to lz4.", comp_str.c_str());
        depth_compression_ = DepthCompressionMethod::Lz4Default;
    }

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
                "LivekitTwist loaded (video=%dx%d codec=%s, depth_comp=%s decimation=%d max_fps=%.1f, imu_max_fps=%.1f).",
                video_width_, video_height_,
                get_parameter("video_codec").as_string().c_str(),
                comp_str.c_str(),
                depth_decimation_,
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
        options.dynacast        = room_dynacast_;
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
        opts.source                 = livekit::TrackSource::SOURCE_CAMERA;
        opts.video_codec            = video_codec_;
        opts.video_encoder          = video_encoder_backend_;
        opts.degradation_preference = video_degradation_;
        opts.simulcast              = video_simulcast_;
        opts.video_encoding         = enc;
        if (video_embed_timestamp_) {
            livekit::FrameMetadataFeatures meta_feat;
            meta_feat.user_timestamp = true;
            opts.frame_metadata_features = meta_feat;
        }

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
                            float depth_scale,
                            int decimation) {
        const double inv_dec = 1.0 / static_cast<double>(std::max(1, decimation));
        proto_cam->set_frame_id(ros_cam.header.frame_id);
        proto_cam->set_width(ros_cam.width / static_cast<uint32_t>(std::max(1, decimation)));
        proto_cam->set_height(ros_cam.height / static_cast<uint32_t>(std::max(1, decimation)));
        proto_cam->set_distortion_model(ros_cam.distortion_model);
        for (double val : ros_cam.d) proto_cam->add_d(val);

        for (size_t i = 0; i < ros_cam.k.size(); ++i) {
            // Scale focal lengths and principal point (rows 0 and 1 of 3x3 K) when decimated
            const double scale = (i < 6) ? inv_dec : 1.0;
            proto_cam->add_k(ros_cam.k[i] * scale);
        }
        for (double val : ros_cam.r) proto_cam->add_r(val);
        for (size_t i = 0; i < ros_cam.p.size(); ++i) {
            // Scale rows 0 and 1 of 3x4 projection matrix P when decimated
            const double scale = (i < 8) ? inv_dec : 1.0;
            proto_cam->add_p(ros_cam.p[i] * scale);
        }
        proto_cam->set_depth_scale_m(depth_scale);
    };

    if (has_depth_info_) {
        fill_cam_info(config.mutable_depth_camera(), depth_cam_info_, depth_scale_m_, depth_decimation_);
    }
    if (has_color_info_) {
        fill_cam_info(config.mutable_rgb_camera(), color_cam_info_, 0.0f, 1);
    }

    config_payload_.resize(config.ByteSizeLong());
    config.SerializeToArray(config_payload_.data(), static_cast<int>(config_payload_.size()));
    config_ready_.store(true, std::memory_order_release);
}

// Callbacks

void LivekitTwist::imageCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame || !tracks_ready_.load(std::memory_order_acquire)) return;

    const int w = static_cast<int>(frame->width);
    const int h = static_cast<int>(frame->height);
    if (w != video_width_ || h != video_height_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Frame %dx%d != configured %dx%d, dropped (set video_width/video_height)",
            w, h, video_width_, video_height_);
        return;
    }

    std::shared_ptr<livekit::VideoSource> source;
    { std::lock_guard<std::mutex> l(room_mutex_); source = video_source_; }
    if (!source) return;

    livekit::VideoBufferType buf_type;
    std::vector<uint8_t> pixels;

    const auto unpackTightOrStrided = [&](size_t bpp) -> bool {
        const size_t row_bytes = static_cast<size_t>(w) * bpp;
        const size_t tight_size = row_bytes * static_cast<size_t>(h);
        if (frame->step == row_bytes && frame->data.size() == tight_size) {
            pixels = std::move(frame->data);
            return true;
        }
        if (frame->step >= row_bytes &&
            frame->data.size() >= static_cast<size_t>(frame->step) * static_cast<size_t>(h)) {
            pixels.resize(tight_size);
            for (int y = 0; y < h; ++y) {
                std::memcpy(pixels.data() + static_cast<size_t>(y) * row_bytes,
                            frame->data.data() + static_cast<size_t>(y) * frame->step,
                            row_bytes);
            }
            return true;
        }
        return false;
    };

    if (frame->encoding == "rgba8") {
        buf_type = livekit::VideoBufferType::RGBA;
        if (!unpackTightOrStrided(4)) return;
    } else if (frame->encoding == "bgra8") {
        buf_type = livekit::VideoBufferType::BGRA;
        if (!unpackTightOrStrided(4)) return;
    } else if (frame->encoding == "rgb8") {
        buf_type = livekit::VideoBufferType::RGB24;
        if (!unpackTightOrStrided(3)) return;
    } else if (frame->encoding == "bgr8") {
        buf_type = livekit::VideoBufferType::RGB24;
        if (!unpackTightOrStrided(3)) return;
        const size_t n_bytes = pixels.size();
        for (size_t i = 0; i + 2 < n_bytes; i += 3) {
            std::swap(pixels[i], pixels[i + 2]);
        }
    } else if (frame->encoding == "mono8") {
        if ((w & 1) != 0 || (h & 1) != 0) return;
        if (frame->step < static_cast<uint32_t>(w) ||
            frame->data.size() < static_cast<size_t>(frame->step) * static_cast<size_t>(h)) {
            return;
        }
        buf_type = livekit::VideoBufferType::I420;
        const size_t y_size  = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t uv_size = y_size / 2;
        pixels.resize(y_size + uv_size);
        for (int y = 0; y < h; ++y) {
            std::memcpy(pixels.data() + static_cast<size_t>(y) * static_cast<size_t>(w),
                        frame->data.data() + static_cast<size_t>(y) * frame->step,
                        static_cast<size_t>(w));
        }
        std::memset(pixels.data() + y_size, 128, uv_size);
    } else if (frame->encoding == "yuv422_yuy2" || frame->encoding == "yuyv") {
        if ((w & 1) != 0 || (h & 1) != 0) return;
        const size_t row_bytes = static_cast<size_t>(w) * 2;
        if (frame->step < row_bytes ||
            frame->data.size() < static_cast<size_t>(frame->step) * static_cast<size_t>(h)) {
            return;
        }
        buf_type = livekit::VideoBufferType::I420;
        const size_t y_size = static_cast<size_t>(w) * static_cast<size_t>(h);
        const size_t u_size = y_size / 4;
        pixels.resize(y_size + u_size * 2);
        uint8_t* dst_y = pixels.data();
        uint8_t* dst_u = dst_y + y_size;
        uint8_t* dst_v = dst_u + u_size;
        for (int y = 0; y < h; ++y) {
            const uint8_t* src = frame->data.data() + static_cast<size_t>(y) * frame->step;
            uint8_t* y_row = dst_y + static_cast<size_t>(y) * static_cast<size_t>(w);
            const bool even_row = ((y & 1) == 0);
            uint8_t* u_row = dst_u + static_cast<size_t>(y / 2) * static_cast<size_t>(w / 2);
            uint8_t* v_row = dst_v + static_cast<size_t>(y / 2) * static_cast<size_t>(w / 2);
            for (int x = 0; x < w; x += 2) {
                y_row[x]     = src[0];
                y_row[x + 1] = src[2];
                if (even_row) {
                    u_row[x / 2] = src[1];
                    v_row[x / 2] = src[3];
                }
                src += 4;
            }
        }
    } else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Unsupported image encoding '%s' (supported: rgb8, bgr8, rgba8, bgra8, mono8, yuv422_yuy2)",
            frame->encoding.c_str());
        return;
    }

    const uint64_t ts_us = stampOrNowUs(frame->header.stamp);
    livekit::VideoCaptureOptions capture_opts;
    capture_opts.timestamp_us = static_cast<int64_t>(ts_us);
    capture_opts.rotation     = livekit::VideoRotation::VIDEO_ROTATION_0;
    if (video_embed_timestamp_) {
        livekit::VideoFrameMetadata meta;
        meta.user_timestamp_us = ts_us;
        capture_opts.metadata = std::move(meta);
    }

    livekit::VideoFrame vf(w, h, buf_type, std::move(pixels));
    if (video_convert_i420_ && buf_type != livekit::VideoBufferType::I420) {
        try {
            livekit::VideoFrame i420 = vf.convert(livekit::VideoBufferType::I420);
            source->captureFrame(i420, capture_opts);
            return;
        } catch (const std::exception& e) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                                 "I420 conversion failed (%s); sending native buffer.", e.what());
        }
    }
    source->captureFrame(vf, capture_opts);
}

void LivekitTwist::depthCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    if (!frame || !tracks_ready_.load(std::memory_order_acquire)) return;

    // Ultra-lightweight software FPS limiter: reject excess frames before locking or compressing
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

    const bool is_16uc1 = (frame->encoding == "16UC1");
    const bool is_32fc1 = (frame->encoding == "32FC1");
    const size_t bpp = is_16uc1 ? 2 : (is_32fc1 ? 4 : 0);
    if (bpp == 0) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Unsupported depth encoding '%s'", frame->encoding.c_str());
        return;
    }

    const uint32_t out_w = frame->width / static_cast<uint32_t>(depth_decimation_);
    const uint32_t out_h = frame->height / static_cast<uint32_t>(depth_decimation_);
    if (out_w == 0 || out_h == 0) return;

    std::lock_guard<std::mutex> send_lock(depth_send_mutex_);

    const uint8_t* raw_ptr = nullptr;
    size_t raw_size = static_cast<size_t>(out_w) * static_cast<size_t>(out_h) * bpp;

    const uint16_t qmask = (depth_quantize_shift_ > 0)
        ? static_cast<uint16_t>(~((1u << depth_quantize_shift_) - 1u))
        : static_cast<uint16_t>(0xFFFFu);
    const uint16_t max_mm = depth_max_range_mm_;

    if (depth_decimation_ == 1 && frame->step == frame->width * bpp &&
        frame->data.size() >= raw_size) {
        // In-place preprocessing directly inside the UniquePtr buffer (zero allocation/copy)
        if (is_16uc1 && (max_mm > 0 || qmask != 0xFFFFu)) {
            auto* px = reinterpret_cast<uint16_t*>(frame->data.data());
            const size_t count = static_cast<size_t>(out_w) * static_cast<size_t>(out_h);
            for (size_t i = 0; i < count; ++i) {
                uint16_t v = px[i];
                if (max_mm > 0 && v > max_mm) v = 0;
                px[i] = static_cast<uint16_t>(v & qmask);
            }
        }
        raw_ptr = frame->data.data();
    } else {
        if (frame->data.size() < static_cast<size_t>(frame->step) * frame->height) return;
        decimated_depth_buf_.resize(raw_size);
        if (is_16uc1) {
            auto* dst = reinterpret_cast<uint16_t*>(decimated_depth_buf_.data());
            for (uint32_t y = 0; y < out_h; ++y) {
                const auto* src_row = reinterpret_cast<const uint16_t*>(
                    frame->data.data() + static_cast<size_t>(y * depth_decimation_) * frame->step);
                for (uint32_t x = 0; x < out_w; ++x) {
                    uint16_t v = src_row[x * depth_decimation_];
                    if (max_mm > 0 && v > max_mm) v = 0;
                    *dst++ = static_cast<uint16_t>(v & qmask);
                }
            }
        } else {
            auto* dst = reinterpret_cast<uint32_t*>(decimated_depth_buf_.data());
            for (uint32_t y = 0; y < out_h; ++y) {
                const auto* src_row = reinterpret_cast<const uint32_t*>(
                    frame->data.data() + static_cast<size_t>(y * depth_decimation_) * frame->step);
                for (uint32_t x = 0; x < out_w; ++x) {
                    *dst++ = src_row[x * depth_decimation_];
                }
            }
        }
        raw_ptr = decimated_depth_buf_.data();
    }

    depth_pb_.Clear();
    depth_pb_.set_sequence_id(depth_seq_++);
    depth_pb_.set_timestamp_us(depth_ts_us);
    depth_pb_.set_width(out_w);
    depth_pb_.set_height(out_h);
    depth_pb_.set_encoding(is_16uc1 ? rover::protocol::ENCODING_16UC1
                                    : rover::protocol::ENCODING_32FC1);
    depth_pb_.set_uncompressed_size(static_cast<uint32_t>(raw_size));

    bool compressed_ok = false;
    if (depth_compression_ == DepthCompressionMethod::Lz4Default ||
        depth_compression_ == DepthCompressionMethod::Lz4Fast) {
        const int src_size = static_cast<int>(raw_size);
        const int max_dst  = LZ4_compressBound(src_size);
        compress_buf_.resize(static_cast<size_t>(max_dst));

        const int csize = (depth_compression_ == DepthCompressionMethod::Lz4Fast)
            ? LZ4_compress_fast(reinterpret_cast<const char*>(raw_ptr),
                                compress_buf_.data(), src_size, max_dst,
                                depth_lz4_acceleration_)
            : LZ4_compress_default(reinterpret_cast<const char*>(raw_ptr),
                                   compress_buf_.data(), src_size, max_dst);

        if (csize > 0) {
            depth_pb_.set_compression(rover::protocol::COMPRESSION_LZ4);
            depth_pb_.set_data(compress_buf_.data(), static_cast<size_t>(csize));
            compressed_ok = true;
        }
    }
#ifdef LIVEKIT_CLIENT_HAS_ZSTD
    else if (depth_compression_ == DepthCompressionMethod::Zstd) {
        const size_t max_dst = ZSTD_compressBound(raw_size);
        compress_buf_.resize(max_dst);
        const size_t csize = ZSTD_compress(
            compress_buf_.data(), max_dst, raw_ptr, raw_size, depth_zstd_level_);
        if (!ZSTD_isError(csize) && csize > 0) {
            depth_pb_.set_compression(rover::protocol::COMPRESSION_ZSTD);
            depth_pb_.set_data(compress_buf_.data(), csize);
            compressed_ok = true;
        }
    }
#endif

    if (!compressed_ok) {
        depth_pb_.set_compression(rover::protocol::COMPRESSION_NONE);
        depth_pb_.set_data(raw_ptr, raw_size);
    }

    serialize_buf_.clear();
    if (depth_pb_.SerializeToString(&serialize_buf_)) {
        auto result = track->tryPush(
            reinterpret_cast<const uint8_t*>(serialize_buf_.data()), serialize_buf_.size());
        if (!result) {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000,
                                  "Failed to push depth frame to DataTrack.");
        } else if (enable_bandwidth_stats_) {
            stats_depth_raw_bytes_  += raw_size;
            stats_depth_wire_bytes_ += serialize_buf_.size();
            stats_depth_frames_     += 1;

            const auto now_tp = std::chrono::steady_clock::now();
            const double elapsed_s = std::chrono::duration<double>(now_tp - stats_window_start_).count();
            if (elapsed_s >= 5.0 && stats_depth_frames_ > 0) {
                const double fps = stats_depth_frames_ / elapsed_s;
                const double avg_wire_kb = (static_cast<double>(stats_depth_wire_bytes_) / stats_depth_frames_) / 1024.0;
                const double avg_raw_kb  = (static_cast<double>(stats_depth_raw_bytes_) / stats_depth_frames_) / 1024.0;
                const double ratio       = stats_depth_wire_bytes_ > 0
                    ? static_cast<double>(stats_depth_raw_bytes_) / static_cast<double>(stats_depth_wire_bytes_)
                    : 1.0;
                const double kbps        = (static_cast<double>(stats_depth_wire_bytes_) * 8.0) / (elapsed_s * 1000.0);
                RCLCPP_INFO(get_logger(),
                            "[BW] depth %ux%u: %.1f FPS | wire=%.1f KB (raw=%.1f KB, %.2fx) | %.0f kbps",
                            out_w, out_h, fps, avg_wire_kb, avg_raw_kb, ratio, kbps);
                stats_window_start_     = now_tp;
                stats_depth_raw_bytes_  = 0;
                stats_depth_wire_bytes_ = 0;
                stats_depth_frames_     = 0;
            }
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
