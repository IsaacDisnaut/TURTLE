"""Gazebo corridor simulation + reactive navigation + moving obstacles.

  ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py                    # MPPI
  ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py controller:=dwb
  ros2 launch turtlebot3_reactive_sim corridor_sim.launch.py auto_spawn_period:=6.0

World: walls around a 2 m x 10 m interior (x 0..10, y -1..1). The robot starts at the
x=0 end facing +x. Send a goal near (9.5, 0) to drive the whole 10 m straight, then
click points in RViz with "Publish Point" to throw moving obstacles in its way.

Bridged (gz <-> ROS): /clock /scan /imu /odom /joint_states, /cmd_vel (TwistStamped),
and the services /world/corridor/create and /world/corridor/remove used by the spawner.
The DiffDrive TF is not bridged; the EKF publishes odom -> base_footprint.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro

PKG = 'turtlebot3_reactive_sim'
WORLD_NAME = 'corridor'


def as_bool(value):
    return str(value).lower() in ('true', '1', 'yes', 'on')


def setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'gui', 'headless_rendering', 'nav', 'controller', 'ekf', 'use_pid', 'rviz',
        'x_pose', 'y_pose', 'yaw', 'auto_spawn_period', 'obstacle_speed',
        'obstacle_distance', 'direction_mode', 'obstacle_shape')}
    pkg_dir = get_package_share_directory(PKG)
    desc_dir = get_package_share_directory('turtlebot3_description')

    world = os.path.join(pkg_dir, 'worlds', 'corridor.sdf')
    gz_args = ['-r', '-v', '2']
    if not as_bool(cfg['gui']):
        gz_args.append('-s')
    if as_bool(cfg['headless_rendering']):
        gz_args.append('--headless-rendering')
    gz_args.append(world)

    actions = [
        # package://turtlebot3_description/... mesh URIs resolve through this path.
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(desc_dir)),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg_dir, 'models')),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': ' '.join(gz_args),
                              'on_exit_shutdown': 'true'}.items()),

        Node(
            package='ros_gz_sim', executable='create', output='screen',
            arguments=['-world', WORLD_NAME,
                       '-file', os.path.join(pkg_dir, 'models', 'turtlebot3_burger', 'model.sdf'),
                       '-name', 'burger',
                       '-x', cfg['x_pose'], '-y', cfg['y_pose'], '-z', '0.01',
                       '-Y', cfg['yaw']]),

        Node(
            package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
            output='screen',
            parameters=[{'use_sim_time': True}],
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
                '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/cmd_vel@geometry_msgs/msg/TwistStamped]gz.msgs.Twist',
                f'/world/{WORLD_NAME}/create@ros_gz_interfaces/srv/SpawnEntity',
                f'/world/{WORLD_NAME}/remove@ros_gz_interfaces/srv/DeleteEntity',
            ]),

        Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'robot_description': xacro.process_file(
                    os.path.join(desc_dir, 'urdf', 'turtlebot3_burger.urdf'),
                    mappings={'namespace': ''}).toxml(),
            }]),

        Node(
            package=PKG, executable='obstacle_spawner', output='screen',
            parameters=[{
                'use_sim_time': True,
                'world': WORLD_NAME,
                'speed': float(cfg['obstacle_speed']),
                'distance': float(cfg['obstacle_distance']),
                'auto_spawn_period': float(cfg['auto_spawn_period']),
                'direction_mode': cfg['direction_mode'],
                'shape': cfg['obstacle_shape'],
            }]),
    ]

    if as_bool(cfg['nav']):
        actions.append(TimerAction(period=3.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('turtlebot3_reactive_nav'), 'launch',
                'reactive_navigation.launch.py')),
            launch_arguments={
                'use_sim_time': 'true',
                'model': 'burger',
                'map': os.path.join(pkg_dir, 'maps', 'corridor.yaml'),
                'controller': cfg['controller'],
                'ekf': cfg['ekf'],
                'use_pid': cfg['use_pid'],
                'rviz': cfg['rviz'],
                'rviz_config': os.path.join(pkg_dir, 'rviz', 'corridor_sim.rviz'),
                'initial_pose': f"{cfg['x_pose']},{cfg['y_pose']},{cfg['yaw']}",
            }.items())]))

    return actions


def generate_launch_description():
    args = [
        ('gui', 'true', 'Show the Gazebo GUI'),
        ('headless_rendering', 'false', 'EGL rendering for the GPU lidar without a display'),
        ('nav', 'true', 'Start turtlebot3_reactive_nav (Nav2 + EKF + PID + RViz)'),
        ('controller', 'mppi', 'dwb | mppi'),
        ('ekf', 'custom', 'custom | robot_localization | none'),
        ('use_pid', 'true', 'Velocity PID before /cmd_vel'),
        ('rviz', 'true', 'Start RViz'),
        ('x_pose', '0.3', 'Robot start x (short end of the corridor)'),
        ('y_pose', '0.0', 'Robot start y'),
        ('yaw', '0.0', 'Robot start yaw (0 = facing along the 10 m side)'),
        ('auto_spawn_period', '0.0', '>0: spawn an obstacle ahead of the robot every N s'),
        ('obstacle_speed', '0.3', 'Obstacle speed [m/s]'),
        ('obstacle_distance', '1.0', 'Distance each obstacle travels before despawning [m]'),
        ('direction_mode', 'cross', 'Clicked obstacles: cross | toward_robot'),
        ('obstacle_shape', 'cylinder', 'cylinder | box'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=setup)])
