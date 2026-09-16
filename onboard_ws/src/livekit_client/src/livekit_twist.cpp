#include "livekit_client/livekit_twist.hpp"
#include "livekit_client/command_dispatcher.hpp"
#include "livekit_client/latency_manager.hpp"
#include "livekit_client/room_delegate.hpp"

#include <cstring>
#include <rclcpp_components/register_node_macro.hpp>

// ─────────────────────────────────────────────────────────────────────────────
// ROS 2 Node  –  LivekitTwist
// ─────────────────────────────────────────────────────────────────────────────
LivekitTwist::LivekitTwist(const rclcpp::NodeOptions & options)
: Node("livekit_node", options),
  dispatcher_(std::make_shared<CommandDispatcher>()),
  latency_mgr_(std::make_shared<LatencyManager>())
{
    declare_parameter<std::string>("livekit_url", "");
    declare_parameter<std::string>("livekit_token", "");

    // Publisher: TwistStamped on relative topic "cmd_vel" (depth 10) - supports topic remapping
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);

    // Subscription: 0-copy video input on relative topic "image_raw" - supports topic remapping
    image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        "image_raw",
        rclcpp::SensorDataQoS(),
        std::bind(&LivekitTwist::imageCallback, this, std::placeholders::_1));

    // Subscription: JointCommand on relative topic "joint_commands" - supports topic remapping
    joint_cmd_sub_ = create_subscription<rassor_interfaces::msg::JointCommand>(
        "joint_commands",
        10,
        std::bind(&LivekitTwist::jointCommandCallback, this, std::placeholders::_1));

    // Timer: drain the command queue at 100 Hz and publish
    dispatch_timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&LivekitTwist::dispatchCallback, this));

    // Timer: One-shot initialization to connect to LiveKit without blocking component load
    init_timer_ = create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&LivekitTwist::initLiveKit, this));

    RCLCPP_INFO(get_logger(), "LivekitTwist node loaded.");
}

LivekitTwist::~LivekitTwist() {
    RCLCPP_INFO(get_logger(), "Shutting down LivekitTwist node...");

    // 1. MUST release video sources/tracks BEFORE the room is destroyed.
    releaseLivekitResources();

    // 2. Stop receiving callbacks during teardown
    if (room_) {
        room_->setDelegate(nullptr);
    }

    // 3. Destroy the room object
    room_.reset();

    // 4. Tear down LiveKit core globally
    livekit::shutdown();
}

void LivekitTwist::enqueueCommand(const RoverCommand& cmd) {
    dispatcher_->enqueue(cmd);
}

void LivekitTwist::initLiveKit() {
    init_timer_->cancel(); // Fire only once

    std::string url   = get_parameter("livekit_url").as_string();
    std::string token = get_parameter("livekit_token").as_string();

    if (url.empty() || token.empty()) {
        RCLCPP_WARN(get_logger(), "Parameters 'livekit_url' and 'livekit_token' are required to connect to LiveKit.");
        return;
    }

    // Initialize LiveKit SDK
    livekit::initialize(livekit::LogLevel::Info, livekit::LogSink::kConsole);

    lk_delegate_ = std::make_shared<RobotRoomDelegate>(this);
    room_ = std::make_unique<livekit::Room>();
    room_->setDelegate(lk_delegate_.get());

    livekit::RoomOptions options;
    options.auto_subscribe = true;
    options.dynacast       = false;

    RCLCPP_INFO(get_logger(), "Connecting to LiveKit: %s", url.c_str());

    if (!room_->Connect(url, token, options)) {
        RCLCPP_FATAL(get_logger(), "Failed to connect to LiveKit room.");
        return;
    }

    auto info = room_->room_info();
    RCLCPP_INFO(get_logger(), "Connected to room '%s' participants=%d", info.name.c_str(), info.num_participants);
}

void LivekitTwist::releaseLivekitResources() {
    std::lock_guard<std::mutex> lock(room_mutex_);
    video_track_.reset();
    video_source_.reset();
}

void LivekitTwist::dispatchCallback() {
    RoverCommand cmd;
    while (dispatcher_->dequeue(cmd)) {
        uint32_t latency = latency_mgr_->calculateOneWayLatency(cmd.timestamp);

        RCLCPP_INFO(get_logger(),
                    "Dispatching cmd | x=%.3f  angular_z=%.3f  latency=%u ms",
                    cmd.x, cmd.y, latency);

        geometry_msgs::msg::TwistStamped twist;
        twist.header.stamp    = now();           // ROS time
        twist.header.frame_id = "base_link";
        twist.twist.linear.x  = static_cast<double>(cmd.x);
        twist.twist.angular.z = static_cast<double>(cmd.y);

        cmd_pub_->publish(twist);
    }
}

void LivekitTwist::imageCallback(sensor_msgs::msg::Image::UniquePtr frame) {
    livekit::Room* current_room = nullptr;
    {
        std::lock_guard<std::mutex> lock(room_mutex_);
        current_room = room_.get();

        // Lazy-init: create source + publish track on the first frame
        if (!video_source_ && current_room && current_room->localParticipant()) {
            video_source_ = std::make_shared<livekit::VideoSource>(frame->width, frame->height);
            auto track = livekit::LocalVideoTrack::createLocalVideoTrack("camera", video_source_);

            livekit::TrackPublishOptions opts;
            opts.source = livekit::TrackSource::SOURCE_CAMERA;

            current_room->localParticipant()->publishTrack(track, opts);
            video_track_ = track;

            RCLCPP_INFO(get_logger(), "Published video track | %ux%u encoding=%s",
                        frame->width, frame->height, frame->encoding.c_str());
        }
    }

    if (!video_source_) return; // room not set/connected yet

    livekit::VideoBufferType buf_type;
    if      (frame->encoding == "rgba8")  buf_type = livekit::VideoBufferType::RGBA;
    else if (frame->encoding == "bgra8")  buf_type = livekit::VideoBufferType::BGRA;
    else if (frame->encoding == "rgb8")   buf_type = livekit::VideoBufferType::RGB24;
    else {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                            "Unsupported encoding '%s' — dropping frame.",
                            frame->encoding.c_str());
        return;
    }

    // Zero-copy: move image buffer directly into livekit::VideoFrame
    livekit::VideoFrame vf(
        static_cast<int>(frame->width),
        static_cast<int>(frame->height),
        buf_type,
        std::move(frame->data));

    const int64_t ts_us =
        static_cast<int64_t>(frame->header.stamp.sec)  * 1'000'000LL +
        static_cast<int64_t>(frame->header.stamp.nanosec) / 1'000LL;

    livekit::VideoCaptureOptions capture_opts;
    capture_opts.timestamp_us = ts_us;
    capture_opts.rotation     = livekit::VideoRotation::VIDEO_ROTATION_0;

    video_source_->captureFrame(vf, capture_opts);
}

void LivekitTwist::jointCommandCallback(const rassor_interfaces::msg::JointCommand::SharedPtr msg) {
    livekit::Room* current_room = nullptr;
    {
        std::lock_guard<std::mutex> lock(room_mutex_);
        current_room = room_.get();
    }

    if (!current_room || !current_room->localParticipant()) {
        return;
    }

    JointCommandPacket packet;
    for (size_t i = 0; i < 8; ++i) {
        packet.step_frequency[i] = (i < msg->step_frequency.size()) ? msg->step_frequency[i] : 0;
        packet.enable[i] = (i < msg->enable.size()) ? (msg->enable[i] ? 1 : 0) : 0;
    }

    std::vector<uint8_t> payload(sizeof(JointCommandPacket));
    std::memcpy(payload.data(), &packet, sizeof(JointCommandPacket));

    try {
        current_room->localParticipant()->publishData(payload, true, {}, "joint_commands");
    } catch (const std::exception& e) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                             "Failed to publish joint command to LiveKit: %s", e.what());
    }
}

RCLCPP_COMPONENTS_REGISTER_NODE(LivekitTwist)
