import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_rover_rassor_control = get_package_share_directory('rover_rassor_control')

    # Path to twist_mux configuration file
    twist_mux_config = os.path.join(
        pkg_rover_rassor_control,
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

    return LaunchDescription([
        twist_mux_node
    ])