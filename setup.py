# setup.py
# Tells colcon (the ROS 2 build tool) how to install this Python package.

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

        # Install all launch files
        (os.path.join('share', package_name, 'launch'),
            glob(os.path.join('launch', '*.launch.py'))),

        # Install Webots world files
        (os.path.join('share', package_name, 'worlds'),
            glob(os.path.join('worlds', '*.wbt'))),

        # Install URDF and resource files
        (os.path.join('share', package_name, 'resource'),
            glob(os.path.join('resource', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Taimoor',
    maintainer_email='your.email@university.ac.uk',
    description='Reactive obstacle avoidance using ROS 2 and Webots',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'obstacle_avoider_node = reactive_nav_pkg.obstacle_avoider_node:main',
        ],
    },
)
