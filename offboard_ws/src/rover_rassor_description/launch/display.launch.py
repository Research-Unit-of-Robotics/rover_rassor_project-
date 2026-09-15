import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_description = get_package_share_directory('rover_rassor_description')
    
    # 1. Target your exact URDF file path
    urdf_file = os.path.join(pkg_description, 'urdf', 'rover_rassor.urdf')
    
    # 2. Target your saved RViz configuration file path (if you made it, otherwise leave empty or commented out)
    rviz_config_file = os.path.join(pkg_description, 'rviz', 'urdf.rviz')

    # 3. CRITICAL FIX: Explicitly open and read the URDF file contents as an XML string
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # Node to publish robot transforms (TFs)
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        # Pass the actual file contents (robot_desc), not the path string (urdf_file)
        parameters=[{'robot_description': robot_desc}] 
    )

    # GUI sliders for wheel testing
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    # RViz2 Node
    # If you haven't saved an rviz config yet, you can comment out the 'arguments' line temporarily
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config_file] if os.path.exists(rviz_config_file) else []
    )

    return LaunchDescription([
        robot_state_publisher_node,
        joint_state_publisher_gui_node,
        rviz_node
    ])