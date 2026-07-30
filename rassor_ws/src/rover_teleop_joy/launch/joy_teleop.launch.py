from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory('rover_teleop_joy')
    default_config = os.path.join(pkg_share, 'config', 'joy_teleop.yaml')

    config_file = LaunchConfiguration('config_file')

    declare_config_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to YAML file with joy_node and joy_teleop_node parameters'
    )

    joy_node = Node(
        package='joy',
        executable='joy_node',
        name='joy_node',
        output='screen',
        parameters=[config_file],
    )

    teleop_node = Node(
        package='rover_teleop_joy',
        executable='joy_teleop_node',
        name='joy_teleop_node',
        output='screen',
        parameters=[config_file],
    )

    return LaunchDescription([
        declare_config_arg,
        joy_node,
        teleop_node,
    ])
