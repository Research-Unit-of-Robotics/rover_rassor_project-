import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
from dotenv import load_dotenv

def generate_launch_description():
    # Cargar variables de entorno si existen en el workspace
    load_dotenv(os.path.join(os.path.expanduser('~/RUR/rover_rassor_project-/offboard_ws'), '.env'))

    use_rviz_arg = DeclareLaunchArgument(
        'use_rviz',
        default_value='true',
        description='Iniciar RViz2 con visualizador de nube de puntos'
    )

    enable_laser_arg = DeclareLaunchArgument(
        'enable_laser_scan',
        default_value='true',
        description='Convertir profundidad a /scan para SLAM y navegación'
    )

    use_rviz = LaunchConfiguration('use_rviz')
    enable_laser_scan = LaunchConfiguration('enable_laser_scan')

    # 1. Nodo receptor de LiveKit (RGB, Depth, PointCloud2, IMU, JointStates, TF)
    receiver_node = Node(
        package='livekit_agent',
        executable='livekit_camera_receiver.py',
        name='livekit_camera_receiver',
        output='screen'
    )

    # 2. Conversor depthimage_to_laserscan para conectar con slam_toolbox y Nav2
    depth_to_laser_node = Node(
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='depthimage_to_laserscan',
        output='screen',
        condition=IfCondition(enable_laser_scan),
        remappings=[
            ('depth', '/camera/depth/image_rect_raw'),
            ('depth_camera_info', '/camera/depth/camera_info'),
            ('scan', '/scan')
        ],
        parameters=[{
            'scan_time': 0.033,
            'range_min': 0.2,
            'range_max': 6.0,
            'scan_height': 80,
            'output_frame': 'camera_link'
        }]
    )

    # 3. RViz2 con configuración de nube de puntos y cámara
    rviz_config_path = PathJoinSubstitution([
        FindPackageShare('rover_rassor_bringup'),
        'rviz',
        'l515_pointcloud.rviz'
    ])

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_path],
        condition=IfCondition(use_rviz)
    )

    return LaunchDescription([
        use_rviz_arg,
        enable_laser_arg,
        receiver_node,
        depth_to_laser_node,
        rviz_node
    ])
