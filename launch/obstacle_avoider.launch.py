# obstacle_avoider.launch.py
# Uses the official webots_ros2_turtlebot launch but passes our custom
# world file (with plants removed) instead of the default one.

import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    package_dir = get_package_share_directory('reactive_nav_pkg')

    # Path to our edited world file (plants removed)
    our_world = os.path.join(package_dir, 'worlds', 'turtlebot3_world.wbt')

    # Include the official turtlebot launch but point it to our world file
    turtlebot_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory('webots_ros2_turtlebot'),
                'launch',
                'robot_launch.py'
            )
        ),
        launch_arguments={'world': our_world}.items()
    )

    # Our obstacle avoidance node
    avoider_node = Node(
        package='reactive_nav_pkg',
        executable='obstacle_avoider_node',
        name='obstacle_avoider_node',
        output='screen'
    )

    return LaunchDescription([
        turtlebot_launch,
        avoider_node,
    ])
