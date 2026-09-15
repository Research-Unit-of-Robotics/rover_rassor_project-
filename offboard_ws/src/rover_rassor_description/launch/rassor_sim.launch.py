#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro  # <-- Import the xacro library

def generate_launch_description():
    pkg_control = get_package_share_directory('rover_rassor_control')
    pkg_share = get_package_share_directory('rover_rassor_description')
    world_path = os.path.join(pkg_share, 'worlds', 'small_house.world')

    # 1. Process the Xacro file into raw URDF text
    xacro_file = os.path.join(pkg_share, 'urdf', 'rover_rassor.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 2. Setup environment variables for meshes/worlds
    gz_resource_path = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_share, 'worlds') + ':' + 
        os.path.join(pkg_share, 'meshes') + ':' + 
        os.path.join(pkg_share, 'models')
    )

    # 3. Include Gazebo Sim
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ]),
        launch_arguments={'gz_args': f'-r "{world_path}"'}.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': True
        }]
    )

    # 4. Spawn Node using the processed string instead of a file path
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-string', robot_description_raw,
            '-name', 'rassor_rover',
            '-z', '0.5'
        ],
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # 1. Only bridge the velocity commands
            '/cmd_vel@geometry_msgs/msg/Twist@gz.msgs.Twist',
            '/model/rassor_rover/cmd_vel@geometry_msgs/msg/TwistStamped@gz.msgs.Twist',
            
            # 2. Only bridge the clock/simulation time from Gazebo
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',

            #imu sensor 
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',

            #LiDAR sensor
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
        ],
        output='screen'
    )

    # Node to spawn the Joint State Broadcaster (handles encoder tracking data)
    spawn_joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
        output="screen",
    )

    # Node to spawn your actual movement controller
    spawn_base_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rover_base_controller"], 
        output="screen",
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            os.path.join(pkg_control, 'config', 'ekf.yaml'),
            {'use_sim_time': True}
        ]
    )

    return LaunchDescription([
        gz_resource_path,
        gazebo_launch,
        spawn_robot,
        bridge,
        robot_state_publisher,
        spawn_joint_state_broadcaster, 
        spawn_base_controller,
        #ekf_node
    ])