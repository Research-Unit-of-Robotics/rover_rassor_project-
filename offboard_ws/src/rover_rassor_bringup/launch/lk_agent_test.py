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

    livekit_node = Node(
        package='livekit_agent',
        executable='livekit_node',
        name='livekit_agent',
        output='screen',
        parameters=[{
                     'livekit_url': livekit_url,
                     'livekit_token': livekit_token
                 }],
    )

   

    return LaunchDescription([
        livekit_node
    ])