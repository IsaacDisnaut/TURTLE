"""Camera -> YOLO detector -> tracker.  Headless by default.

    ros2 launch object_detection_tracking detection_launch.py            # no GUI
    ros2 launch object_detection_tracking detection_launch.py gui:=true  # OpenCV window
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open an OpenCV window with detections'),
        Node(package='object_detection_tracking', executable='camera_publisher'),
        Node(package='object_detection_tracking', executable='object_detector',
             parameters=[{'show_window': ParameterValue(gui, value_type=bool)}]),
        Node(package='object_detection_tracking', executable='object_tracker',
             output='screen'),
    ])
