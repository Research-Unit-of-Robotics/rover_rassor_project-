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
                    # --- Required sensors ---
                    'enable_color': True,
                    'enable_depth': True,
                    'enable_accel': True,
                    'enable_gyro': True,

                    # --- Disable unused streams ---
                    'enable_infra': False,
                    'enable_confidence': False,

                    # --- Stream profiles ---
                    'rgb_camera.profile': '1280x720x15',
                    'depth_module.profile': '1024x768x15',

                    # --- QoS ---
                    'color_qos': 'SENSOR_DATA',
                    'depth_qos': 'SENSOR_DATA',
                    'gyro_qos': 'SENSOR_DATA',
                    'accel_qos': 'SENSOR_DATA',

                    # --- Disable all post-processing ---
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
                    'filter_by_sequence_id.enable': False,
                    'motion_module.enable_motion_correction': False,

                    # --- Synchronization ---
                    'enable_sync': False,

                    # --- Don't publish TF ---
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
                     'livekit_token': livekit_token
                 }],
                 remappings=[
                     ('image_raw', '/color/image_raw'),
                     ('cmd_vel', '/teleop/cmd_vel'),
                     ('joint_commands', '/joint_commands')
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