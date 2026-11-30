"""Camera -> AprilTag detector -> trajectory plotter (PNG files).  Headless by default."""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open an OpenCV window with tag trajectories'),
        DeclareLaunchArgument('output_dir', default_value=os.path.expanduser('~/leg_plots'),
                              description='Where the plotter saves PNG files'),
        Node(package='object_detection_tracking', executable='camera_publisher'),
        Node(package='object_detection_tracking', executable='apriltag_detector',
             parameters=[{'display': ParameterValue(gui, value_type=bool)}]),
        Node(package='object_detection_tracking', executable='apriltag_plotter',
             parameters=[{'output_dir': LaunchConfiguration('output_dir')}]),
    ])
