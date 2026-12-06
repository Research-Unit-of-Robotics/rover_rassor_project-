import os

from launch import LaunchDescription
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv

def generate_launch_description():
    env_path = os.path.expanduser('~/rover_rassor_project-/onboard_ws/.env')
    load_dotenv(dotenv_path=env_path)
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
                package='camera_ros',
                plugin='camera::CameraNode',
                name='camera',
                parameters=[{
                    'width': 1280,
                    'height': 720,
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
                     'video_width': 1280,
                     'video_height': 720,
                 }],
                 remappings=[
                     ('image_raw', '/camera/image_raw'),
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
        container,
        micro_ros_agent_node,
        twist_mux_node,
        kinematics_node,
    ])