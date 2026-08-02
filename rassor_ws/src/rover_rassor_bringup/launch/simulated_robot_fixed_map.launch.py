import os 
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.conditions import UnlessCondition, IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node 
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    use_slam_arg = DeclareLaunchArgument(
        "use_slam",
        default_value="false"
    )

   
    map_name_arg = DeclareLaunchArgument(
        "map_name",
        default_value="small_house", 
        description="Folder name of the map inside rover_rassor_mapping/maps/"
    )

    use_slam = LaunchConfiguration("use_slam")
    map_name = LaunchConfiguration("map_name")

    # Starts the simulation of the rover rassor 
    gazebo = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("rover_rassor_description"),
            "launch",
            "rassor_sim.launch.py"
        ),
    )

    # Starts the controllers 
    joystick = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("rover_teleop_joy"),
            "launch",
            "joy_teleop.launch.py"
        ),
    )

    # Starts localization node just if argument use_slam is set to false
    localization = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("rover_rassor_localization"),
            "launch",
            "global_localization.launch.py"
        ),
        launch_arguments={"map_name": map_name}.items(),
        condition=UnlessCondition(use_slam)
    )

    # Starts the graph slam node just if argument use_slam is set to true
    slam = IncludeLaunchDescription(
        os.path.join(
            get_package_share_directory("rover_rassor_mapping"),
            "launch",
            "slam.launch.py"
        ),
        condition=IfCondition(use_slam)
    )

    # Safety stop node start 
    safety_stop = Node(
        package="rover_rassor_utils",
        executable="safety_stop.py",
        output="screen"
    )

    rviz_localization = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(
            get_package_share_directory("rover_rassor_localization"),
            "rviz",
            "global_localization.rviz"
        )],
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=UnlessCondition(use_slam)
    )

    rviz_slam = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(
            get_package_share_directory("rover_rassor_mapping"),
            "rviz",
            "slam.rviz"
        )],
        output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(use_slam)
    )

    return LaunchDescription([
        use_slam_arg,
        map_name_arg,
        gazebo, 
        joystick,
        safety_stop,
        localization,
        slam,
        rviz_localization,
        rviz_slam
    ])