import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # 1. Path to your mux config file
    pkg_share = get_package_share_directory('rover_teleop_joy')
    mux_config = os.path.join(pkg_share, 'config', 'twist_mux.yaml')

    # 2. Joystick Driver Node
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node"
    )

    # 3. Your Custom Teleop Node (with parameter change)
    joy_teleop_node = Node(
        package="rover_teleop_joy",
        executable="joy_teleop_node",
        parameters=[{"cmd_vel_topic": "cmd_vel_joy"}] 
    )

    # 4. The Multiplexer Node
    twist_mux_node = Node(
        package="twist_mux",
        executable="twist_mux",
        output="screen",
        parameters=[mux_config],
        remappings=[("cmd_vel_out", "/rover_base_controller/cmd_vel")]
    )

    joy_relay_node = Node(
        package="twist_mux",
        executable="joystick_relay.py",  # <--- Change this from "joystick_relay" to "joystick_relay.py"
        name="joystick_relay",
        output="screen",
        parameters=[os.path.join(
            get_package_share_directory('rover_teleop_joy'),
            'config',
            'twist_mux_joy.yaml'
        )]
    )

    # 5. Return everything to ROS 2 so it knows to run them
    return LaunchDescription([
        joy_node,
        joy_teleop_node,
        twist_mux_node,
        joy_relay_node  
    ])