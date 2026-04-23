# setup.py
# Tells colcon (the ROS 2 build tool) how to install this Python package.
# The entry_points section is important — it registers our node as a
# command-line executable so it can be run with:
#   ros2 run reactive_nav_pkg obstacle_avoider_node

from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'reactive_nav_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        # Required — registers the package with ROS 2 resource index
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),

        # Required — installs the package manifest
        ('share/' + package_name, ['package.xml']),

        # Install all launch files so they are available to ros2 launch
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),

        # Install Webots world file
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*.wbt'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Your Name',
    maintainer_email='your.email@university.ac.uk',
    description='Reactive obstacle avoidance using ROS 2 and Webots',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            # Format: 'executable_name = package_name.module_name:function_name'
            'obstacle_avoider_node = reactive_nav_pkg.obstacle_avoider_node:main',
        ],
    },
)
