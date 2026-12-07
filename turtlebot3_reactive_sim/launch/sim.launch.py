"""Gazebo simulation + reactive navigation + moving obstacles.

  ros2 launch turtlebot3_reactive_sim sim.launch.py                         # l_wall_real, MPPI
  ros2 launch turtlebot3_reactive_sim sim.launch.py controller:=dwb
  ros2 launch turtlebot3_reactive_sim sim.launch.py world:=corridor
  ros2 launch turtlebot3_reactive_sim sim.launch.py auto_spawn_period:=6.0
  ros2 launch turtlebot3_reactive_sim sim.launch.py perception:=true obstacle_shape:=person

Worlds (world frame == Nav2 map frame in both):
  l_wall_real : generated from the real SLAM map turtlebot3_reactive_nav/maps/l_wall_real
                (map_to_world.py); robot starts at the map origin (0, 0) facing +x,
                where the real map was started.
  corridor    : walls around a 2 m x 10 m interior (x 0..10, y -1..1), start (0.3, 0).

Click points in RViz with "Publish Point" to throw moving obstacles in the robot's way.

Bridged (gz <-> ROS): /clock /scan /imu /odom /joint_states, /cmd_vel (TwistStamped),
/camera/image_raw /camera/camera_info,
and the services /world/<world>/create and /world/<world>/remove used by the spawner.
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

# world name -> (sdf in this package, (package, map yaml), default spawn x, y, yaw)
WORLDS = {
    'l_wall_real': ('worlds/l_wall_real.sdf',
                    ('turtlebot3_reactive_nav', 'maps/l_wall_real.yaml'), ('0.0', '0.0', '0.0')),
    'corridor': ('worlds/corridor.sdf',
                 (PKG, 'maps/corridor.yaml'), ('0.3', '0.0', '0.0')),
}


def as_bool(value):
    return str(value).lower() in ('true', '1', 'yes', 'on')


def setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'world', 'gui', 'headless_rendering', 'nav', 'controller', 'ekf', 'use_pid', 'rviz',
        'x_pose', 'y_pose', 'yaw', 'auto_spawn_period', 'obstacle_speed',
        'obstacle_distance', 'direction_mode', 'obstacle_shape', 'perception')}
    world_name = cfg['world']
    if world_name not in WORLDS:
        raise RuntimeError(f'world must be one of {tuple(WORLDS)}, got "{world_name}"')
    sdf_rel, (map_pkg, map_rel), default_pose = WORLDS[world_name]
    x, y, yaw = (cfg[k] or d for k, d in zip(('x_pose', 'y_pose', 'yaw'), default_pose))

    pkg_dir = get_package_share_directory(PKG)
    desc_dir = get_package_share_directory('turtlebot3_description')
    world = os.path.join(pkg_dir, sdf_rel)
    map_yaml = os.path.join(get_package_share_directory(map_pkg), map_rel)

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
            arguments=['-world', world_name,
                       '-file', os.path.join(pkg_dir, 'models', 'turtlebot3_burger', 'model.sdf'),
                       '-name', 'burger', '-x', x, '-y', y, '-z', '0.01', '-Y', yaw]),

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
                '/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                '/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                f'/world/{world_name}/create@ros_gz_interfaces/srv/SpawnEntity',
                f'/world/{world_name}/remove@ros_gz_interfaces/srv/DeleteEntity',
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
                'world': world_name,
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
                'map': map_yaml,
                'controller': cfg['controller'],
                'ekf': cfg['ekf'],
                'use_pid': cfg['use_pid'],
                'rviz': cfg['rviz'],
                'rviz_config': os.path.join(pkg_dir, 'rviz', 'corridor_sim.rviz'),
                'initial_pose': f'{x},{y},{yaw}',
                # Gazebo's DiffDrive TF is not bridged, so the EKF must publish it.
                'ekf_publish_tf': 'true',
                # camera + YOLO + LiDAR fusion on the bridged /camera/image_raw
                'perception': cfg['perception'],
            }.items())]))

    return actions


def generate_launch_description():
    args = [
        ('world', 'l_wall_real', 'l_wall_real (real SLAM map) | corridor (2 x 10 m)'),
        ('gui', 'true', 'Show the Gazebo GUI'),
        ('headless_rendering', 'false', 'EGL rendering for the GPU lidar without a display'),
        ('nav', 'true', 'Start turtlebot3_reactive_nav (Nav2 + EKF + PID + RViz)'),
        ('controller', 'mppi', 'dwb | mppi'),
        ('ekf', 'custom', 'custom | robot_localization | none'),
        ('use_pid', 'true', 'Velocity PID before /cmd_vel'),
        ('rviz', 'true', 'Start RViz'),
        ('x_pose', '', 'Robot start x (default: per world)'),
        ('y_pose', '', 'Robot start y (default: per world)'),
        ('yaw', '', 'Robot start yaw (default: per world)'),
        ('auto_spawn_period', '0.0', '>0: spawn an obstacle ahead of the robot every N s'),
        ('obstacle_speed', '0.3', 'Obstacle speed [m/s]'),
        ('obstacle_distance', '1.0', 'Distance each obstacle travels before despawning [m]'),
        ('direction_mode', 'cross', 'Clicked obstacles: cross | toward_robot'),
        ('obstacle_shape', 'cylinder',
         'cylinder | box | person (Fuel mesh, YOLO can recognise it; needs internet once)'),
        ('perception', 'false', 'Camera + YOLO + LiDAR fusion: name the obstacle ahead'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=setup)])
