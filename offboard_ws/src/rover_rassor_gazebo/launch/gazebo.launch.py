import os
import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, RegisterEventHandler, AppendEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Gather package directories
    pkg_description = get_package_share_directory('rover_rassor_description')
    pkg_gazebo = get_package_share_directory('rover_rassor_gazebo')
    pkg_control = get_package_share_directory('rover_rassor_control')

    # Path to your new Xacro file
    xacro_file = os.path.join(pkg_description, 'urdf', 'rover_rassor.urdf.xacro')
    
    # CRITICAL CHANGE: Use the xacro library to process the file dynamically
    robot_description_config = xacro.process_file(xacro_file)
    robot_desc = robot_description_config.toxml()

    # Environment Fixes for Gazebo Asset Discovery
    description_package_parent_dir = os.path.dirname(pkg_description)
    set_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        description_package_parent_dir
    )

    control_package_parent_dir = os.path.dirname(pkg_control)
    set_control_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        control_package_parent_dir
    )

    # Node: Robot State Publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_desc, 
            'use_sim_time': True
        }]
    )

    # Include: Official Gazebo Launch File
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf'}.items()
    )

    # Node: Spawn Robot Mesh into Gazebo World
    spawn_robot_node = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_rover',
        arguments=[
            '-name', 'rover_rassor',
            '-topic', 'robot_description',
            '-x', '0.0', '-y', '0.0', '-z', '1.0'
        ],
        output='screen'
    )

    # Node: Spawners for the ros2_control managers
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster'],
        output='screen'
    )

    rover_base_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['rover_base_controller'],
        output='screen'
    )

    # Node: Topic Bridge for simulation time sync
    ros_gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # Delay loading controllers until the robot is fully spawned to prevent crashes
    delay_controllers = RegisterEventHandler(
        event_handler=OnProcessExit(
            target_action=spawn_robot_node,
            on_exit=[joint_state_broadcaster_spawner, rover_base_controller_spawner],
        )
    )

    return LaunchDescription([
        set_resource_path,
        set_control_path,
        robot_state_publisher_node,
        gazebo_launch,
        spawn_robot_node,
        ros_gz_bridge,
        delay_controllers
    ])