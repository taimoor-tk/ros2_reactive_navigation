# obstacle_avoider.launch.py
# Author: [Your Name]
#
# Launch file that starts everything needed to run the project in one command:
#   ros2 launch reactive_nav_pkg obstacle_avoider.launch.py
#
# This starts:
#   1. The Webots simulator with our arena world
#   2. The Webots-ROS 2 driver that exposes robot sensors and actuators
#   3. Our obstacle_avoider_node that reads /scan and writes /cmd_vel
#
# Webots and the driver are linked — when you close Webots, the driver
# shuts down automatically, and vice versa.

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from webots_ros2_driver.webots_launcher import WebotsLauncher
from webots_ros2_driver.webots_controller import WebotsController


def generate_launch_description():

    # Find the shared directory of our package so we can locate the world file
    package_dir = get_package_share_directory('reactive_nav_pkg')

    # Path to the Webots world file that defines our arena and robot
    world_file = os.path.join(package_dir, 'worlds', 'obstacle_arena.wbt')

    # --- Webots simulator process ---
    # WebotsLauncher starts the Webots application and loads our world.
    # mode='realtime' means the simulation runs at the same speed as the wall clock.
    webots = WebotsLauncher(
        world=world_file,
        mode='realtime',
        ros2_supervisor=True  # Enables the ROS 2 supervisor for reset/control features
    )

    # --- Webots ROS 2 driver ---
    # This bridges Webots sensor/actuator data into ROS 2 topics.
    # robot_description contains the URDF telling the driver which
    # Webots devices to expose and under what ROS 2 topic names.
    robot_description_path = os.path.join(package_dir, 'resource', 'turtlebot3_burger.urdf')

    webots_driver = WebotsController(
        robot_name='TurtleBot3Burger',
        parameters=[
            {'robot_description': robot_description_path}
        ]
    )

    # --- Our obstacle avoidance node ---
    # This is the node we wrote. It subscribes to /scan and publishes to /cmd_vel.
    avoider_node = Node(
        package='reactive_nav_pkg',
        executable='obstacle_avoider_node',
        name='obstacle_avoider_node',
        output='screen',  # Print log messages to the terminal
        # Uncomment the line below to see debug-level logs (sensor readings each cycle)
        # arguments=['--ros-args', '--log-level', 'debug']
    )

    # Return all three actions — LaunchDescription runs them in order
    return LaunchDescription([
        webots,
        webots_driver,
        avoider_node,

        # ShutdownHandler makes sure everything stops cleanly when Webots closes
        # (requires webots_ros2 >= 2023.0.4)
    ])
