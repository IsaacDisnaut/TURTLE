"""Shortcut for the 2 m x 10 m corridor world: sim.launch.py world:=corridor.

  ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py controller:=dwb

All other sim.launch.py arguments pass through.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('turtlebot3_reactive_sim'), 'launch', 'sim.launch.py')),
        launch_arguments={'world': 'corridor'}.items())])
