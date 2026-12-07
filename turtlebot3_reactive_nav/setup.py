from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'turtlebot3_reactive_nav'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'param'), glob('param/*.yaml')),
        (os.path.join('share', package_name, 'param', 'controllers'),
         glob('param/controllers/*.yaml')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='IsaacDisnaut',
    maintainer_email='tawan.por96@gmail.com',
    description='Reactive avoidance for TurtleBot3: Nav2 DWB/MPPI + EKF + velocity PID',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'ekf_node = turtlebot3_reactive_nav.ekf_node:main',
            'velocity_pid_node = turtlebot3_reactive_nav.velocity_pid_node:main',
            'scan_filter_node = turtlebot3_reactive_nav.scan_filter_node:main',
            'scan_map_corrector_node = turtlebot3_reactive_nav.scan_map_corrector_node:main',
            'obstacle_identifier_node = turtlebot3_reactive_nav.obstacle_identifier_node:main',
            'semantic_map_node = turtlebot3_reactive_nav.semantic_map_node:main',
        ],
    },
)
