"""RViz2 only, for viewing the fusion from another PC on the same ROS_DOMAIN_ID.

    ros2 launch object_detection_tracking fusion_rviz.launch.py            # fixed frame odom
    ros2 launch object_detection_tracking fusion_rviz.launch.py fixed_frame:=map
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('fixed_frame', default_value='odom'),
        Node(package='rviz2', executable='rviz2', name='fusion_rviz',
             arguments=['-d', PathJoinSubstitution(
                            [FindPackageShare('object_detection_tracking'),
                             'rviz', 'fusion.rviz']),
                        '-f', LaunchConfiguration('fixed_frame')]),
    ])
