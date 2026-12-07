import os

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv

def generate_launch_description():
    load_dotenv()
    livekit_url = os.getenv('LIVEKIT_URL', '')
    livekit_token = os.getenv('LIVEKIT_TOKEN', '')

    if not livekit_url or not livekit_token:
        print("WARNING: LIVEKIT_URL or LIVEKIT_TOKEN not found in the environment!")

    container = ComposableNodeContainer(
        name='teleop_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container',
        output='screen',
        composable_node_descriptions=[
            
            ComposableNode(
                package='realsense2_camera',
                plugin='realsense2_camera::RealSenseNodeFactory',
                name='camera',
                parameters=[{
                    'enable_color': True,
                    'enable_depth': True,
                    'enable_accel': True,
                    'enable_gyro': True,

                    'unite_imu_method': 1, 
                    'rgb_camera.profile': '640x480x15',
                    'depth_module.profile': '320x240x30',

                    'enable_infra': False,
                    'enable_infra1': False,
                    'enable_infra2': False,
                    'enable_confidence': False,

                    'color_qos': 'SENSOR_DATA',
                    'depth_qos': 'SENSOR_DATA',
                    'gyro_qos': 'SENSOR_DATA',
                    'accel_qos': 'SENSOR_DATA',
                    
                    'align_depth.enable': False,
                    'pointcloud.enable': False,
                    'colorizer.enable': False,
                    'decimation_filter.enable': False,
                    'spatial_filter.enable': False,
                    'temporal_filter.enable': False,
                    'hole_filling_filter.enable': False,
                    'disparity_filter.enable': False,
                    'disparity_to_depth.enable': False,
                    'hdr_merge.enable': False,

                    'enable_sync': False,
                    'publish_tf': False,
                    'publish_odom_tf': False,
                    'tf_publish_rate': 0.0,
                }],
                extra_arguments=[
                    {'use_intra_process_comms': True},
                ],
            ),

            ComposableNode(
                 package='livekit_client',
                 plugin='LivekitTwist',   
                 name='livekit_node',
                 parameters=[{
                     'livekit_url': livekit_url,
                     'livekit_token': livekit_token,
                     # Video codec & transport:
                     #   video_codec: 'vp8' | 'vp9' | 'h264' | 'av1' | 'h265'
                     #   video_encoder_backend: 'auto' | 'software' | 'hardware' | 'vaapi' | 'nvenc'
                     #   video_degradation: 'balanced' | 'maintain_framerate' | 'maintain_resolution' | 'maintain_both'
                     'video_codec': 'vp8',
                     'video_encoder_backend': 'auto',
                     'video_degradation': 'balanced',
                     'video_max_bitrate_kbps': 1200,
                     'video_max_fps': 15.0,
                     'video_convert_i420': False,
                     'video_embed_timestamp': True,
                     # Depth / LiDAR bandwidth (benchmarked optimal defaults for L515 320x240@30):
                     #   depth_compression: 'zstd' | 'lz4_fast' | 'lz4' | 'none'
                     #   depth_decimation: 1 (320x240), 2 (160x120), 4 (80x60)
                     #   depth_quantize_shift: 2 => 4 mm steps (RMSE ~1.9 mm, below L515 noise floor)
                     #   depth_max_range_mm: clamp background beyond range to 0 (6000 mm = 6 m)
                     'depth_max_fps': 10.0,
                     'depth_compression': 'zstd',
                     'depth_lz4_acceleration': 4,
                     'depth_zstd_level': 1,
                     'depth_decimation': 2,
                     'depth_quantize_shift': 2,
                     'depth_max_range_mm': 6000,
                     'imu_max_fps': 20.0,
                     # Set True when diagnosing live DataTrack wire bitrate
                     'enable_bandwidth_stats': False,
                 }],
                 remappings=[
                     ('image_raw', '/color/image_raw'),
                     ('cmd_vel', '/teleop/cmd_vel'),
                 ],
                 extra_arguments=[
                     {'use_intra_process_comms': True},
                 ],
            ),
        ]
    )

    micro_ros_agent_node = Node(
        package='micro_ros_agent',
        executable='micro_ros_agent',
        name='micro_ros_agent',
        output='screen',
        arguments=['serial', '--dev', '/dev/ttyUSB0', "-b", "921600"] 
    )

    pkg_rassor_bringup = get_package_share_directory('rassor_bringup')

    twist_mux_config = os.path.join(
        pkg_rassor_bringup,
        'config',
        'twist_mux.yaml'
    )

    # Twist Mux Node
    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[twist_mux_config],
        remappings=[
            ('/cmd_vel_out', '/cmd_vel')  # Ensures output publishes directly to /cmd_vel
        ]
    )
    
    kinematics_config = os.path.join(
        pkg_rassor_bringup,
        'config',
        'rassor_kinematics.yaml',
    )

    # Kinematics bridge — converts TwistStamped → JointCommands for Micro-ROS
    kinematics_node = Node(
        package='rassor_kinematics',
        executable='rassor_kinematics_node',
        name='rassor_kinematics',
        output='screen',
        parameters=[kinematics_config],
    )

    return LaunchDescription([
        micro_ros_agent_node,
        container,
        twist_mux_node,
        kinematics_node,
    ])