"""TurtleBot3 reactive navigation: Nav2 (DWB | MPPI) + EKF + velocity PID.

Command flow (use_pid:=true):
  bt_navigator -> planner -> controller_server [DWB|MPPI] -> cmd_vel_nav
    -> velocity_smoother -> cmd_vel_smoothed -> collision_monitor -> cmd_vel_ref
    -> velocity_pid (feedback: /odometry/filtered) -> /cmd_vel -> turtlebot3_node

TF:
  map -> odom            : AMCL
  odom -> base_footprint : real robot: turtlebot3_node (stock bringup, run separately);
                           the EKF only publishes /odometry/filtered (ekf_publish_tf:=false)
                           Gazebo sim: the EKF (sim.launch.py sets ekf_publish_tf:=true)

Examples:
  ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py controller:=mppi
  ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py controller:=dwb \
      ekf:=robot_localization use_pid:=false map:=$HOME/map.yaml
  ros2 launch turtlebot3_reactive_nav reactive_navigation.launch.py perception:=true  # + YOLO on /camera/image_raw
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from turtlebot3_reactive_nav.param_utils import (CONTROLLERS, EKF_TYPES, MODEL_LIMITS,
                                                 build_nav2_params, deep_merge, odom_topic_for,
                                                 semantic_mask_overlay, write_temp_yaml,
                                                 add_perception_displays, drive_through_overlay)

PKG = 'turtlebot3_reactive_nav'


def as_bool(value):
    return str(value).lower() in ('true', '1', 'yes', 'on')


def setup(context):
    pkg_dir = get_package_share_directory(PKG)
    cfg = {name: LaunchConfiguration(name).perform(context) for name in (
        'controller', 'ekf', 'use_pid', 'model', 'map', 'use_sim_time', 'autostart',
        'rviz', 'slam', 'use_composition', 'params_file', 'initial_pose', 'rviz_config',
        'ekf_publish_tf', 'perception', 'image_topic', 'semantic_map_file',
        'pass_through_classes')}

    controller = cfg['controller'].lower()
    ekf_type = cfg['ekf'].lower()
    model = cfg['model'].lower()
    use_pid = as_bool(cfg['use_pid'])
    use_sim_time = as_bool(cfg['use_sim_time'])
    ekf_tf = as_bool(cfg['ekf_publish_tf'])

    if controller not in CONTROLLERS:
        raise RuntimeError(f'controller must be one of {CONTROLLERS}, got "{controller}"')
    if ekf_type not in EKF_TYPES:
        raise RuntimeError(f'ekf must be one of {EKF_TYPES}, got "{ekf_type}"')
    if model not in MODEL_LIMITS:
        raise RuntimeError(f'model must be one of {tuple(MODEL_LIMITS)}, got "{model}"')

    # ---------------------------------------------------------------- Nav2
    if cfg['params_file']:
        nav2_params = cfg['params_file']
    else:
        data = build_nav2_params(
            os.path.join(pkg_dir, 'param', 'nav2_base.yaml'),
            os.path.join(pkg_dir, 'param', 'controllers', f'{controller}.yaml'),
            model, controller, ekf_type, use_pid)
        if cfg['initial_pose']:
            x, y, yaw = (float(v) for v in cfg['initial_pose'].split(','))
            data = deep_merge(data, {'amcl': {'ros__parameters': {
                'set_initial_pose': True,
                'initial_pose': {'x': x, 'y': y, 'z': 0.0, 'yaw': yaw}}}})
        if as_bool(cfg['perception']):
            # semantic objects (bottle, chair, person, ...) as keep-out zones in both costmaps
            data = deep_merge(data, semantic_mask_overlay())
            if cfg['pass_through_classes'].strip():
                # drive into e.g. people: Nav2 reads scans without them
                data = deep_merge(data, drive_through_overlay())
        nav2_params = write_temp_yaml(data, f'tb3_nav2_{controller}_')

    actions = [
        LogInfo(msg=f'[{PKG}] model={model} controller={controller.upper()} '
                    f'ekf={ekf_type} pid={use_pid} params={nav2_params}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('nav2_bringup'), 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': cfg['map'],
                'slam': cfg['slam'],
                'use_sim_time': cfg['use_sim_time'],
                'params_file': nav2_params,
                'autostart': cfg['autostart'],
                'use_composition': cfg['use_composition'],
            }.items()),
    ]

    # ----------------------------------------------------------------- EKF
    if ekf_type == 'custom':
        actions.append(Node(
            package=PKG, executable='ekf_node', name='ekf_node', output='screen',
            parameters=[os.path.join(pkg_dir, 'param', 'ekf.yaml'),
                        {'use_sim_time': use_sim_time, 'publish_tf': ekf_tf}]))
    elif ekf_type == 'robot_localization':
        actions.append(Node(
            package='robot_localization', executable='ekf_node', name='ekf_filter_node',
            output='screen',
            parameters=[os.path.join(pkg_dir, 'param', 'robot_localization_ekf.yaml'),
                        {'use_sim_time': use_sim_time, 'publish_tf': ekf_tf}]))

    # ------------------------------------------------------- lidar noise filter
    # /scan -> /scan_filtered for the costmaps (collision_monitor and AMCL keep raw /scan)
    actions.append(Node(
        package=PKG, executable='scan_filter_node', name='scan_filter', output='screen',
        parameters=[os.path.join(pkg_dir, 'param', 'scan_filter.yaml'),
                    {'use_sim_time': use_sim_time}]))

    # ------------------------------------------- scan-to-map re-localisation
    # Checks how well the lidar fits the map at AMCL's pose; if a nearby pose fits clearly
    # better (e.g. heading drift from a biased gyro) it sends it to AMCL on /initialpose.
    if not as_bool(cfg['slam']):
        actions.append(Node(
            package=PKG, executable='scan_map_corrector_node', name='scan_map_corrector',
            output='screen',
            parameters=[os.path.join(pkg_dir, 'param', 'scan_map_corrector.yaml'),
                        {'use_sim_time': use_sim_time}]))

    # ----------------------------------------------------------------- PID
    if use_pid:
        actions.append(Node(
            package=PKG, executable='velocity_pid_node', name='velocity_pid', output='screen',
            parameters=[os.path.join(pkg_dir, 'param', 'velocity_pid.yaml'), {
                'use_sim_time': use_sim_time,
                'feedback_topic': odom_topic_for(ekf_type),
            }]))

    # ------------------------------------------- camera + YOLO + LiDAR fusion
    # Names the obstacle ahead (/obstacle_ahead) and slows Nav2 near people (/speed_limit)
    if as_bool(cfg['perception']):
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_dir, 'launch', 'perception.launch.py')),
            launch_arguments={'image_topic': cfg['image_topic'],
                              'use_sim_time': cfg['use_sim_time'],
                              'semantic_map_file': cfg['semantic_map_file'],
                              'pass_through_classes': cfg['pass_through_classes'],
                              'robot_radius': str(MODEL_LIMITS[model]['robot_radius']),
                              # real robot publishes base_link -> camera_link; Gazebo does not
                              'camera_tf': 'true' if use_sim_time else 'false'}.items()))

    # ---------------------------------------------------------------- RViz
    if as_bool(cfg['rviz']):
        rviz_config = cfg['rviz_config'] or os.path.join(
            get_package_share_directory('turtlebot3_navigation2'), 'rviz', 'tb3_navigation2.rviz')
        if as_bool(cfg['perception']):
            # + labelled obstacles, semantic map, keep-out mask and the YOLO image
            rviz_config = write_temp_yaml(add_perception_displays(rviz_config), 'tb3_rviz_',
                                          '.rviz')
        actions.append(Node(
            package='rviz2', executable='rviz2', name='rviz2', output='screen',
            arguments=['-d', rviz_config],
            parameters=[{'use_sim_time': use_sim_time}]))

    return actions


def generate_launch_description():
    default_map = os.path.join(
        get_package_share_directory(PKG), 'maps', 'l_wall_real.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='mppi',
                              description='Local controller: dwb | mppi'),
        DeclareLaunchArgument('ekf', default_value='custom',
                              description='Odometry EKF: custom | robot_localization | none'),
        DeclareLaunchArgument('ekf_publish_tf', default_value='false',
                              description='EKF also publishes TF odom->base_footprint. Keep false '
                                          'with the stock turtlebot3 bringup (the driver publishes '
                                          'it); the Gazebo sim sets true'),
        DeclareLaunchArgument('use_pid', default_value='true',
                              description='Insert closed-loop velocity PID before /cmd_vel'),
        DeclareLaunchArgument('model', default_value=os.environ.get('TURTLEBOT3_MODEL', 'burger'),
                              description='burger | waffle | waffle_pi'),
        DeclareLaunchArgument('map', default_value=default_map,
                              description='Full path to map yaml (default: maps/l_wall_real.yaml)'),
        DeclareLaunchArgument('slam', default_value='False',
                              description='Run SLAM instead of map_server + AMCL'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use /clock from Gazebo'),
        DeclareLaunchArgument('autostart', default_value='true',
                              description='Automatically activate Nav2 lifecycle nodes'),
        DeclareLaunchArgument('use_composition', default_value='False',
                              description='Run Nav2 in a single component container'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('rviz_config', default_value='',
                              description='RViz config (default: turtlebot3_navigation2)'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='"x,y,yaw" in map frame: AMCL starts here '
                                          '(no need for 2D Pose Estimate)'),
        DeclareLaunchArgument('params_file', default_value='',
                              description='Use this Nav2 params file as-is instead of the '
                                          'generated one (controller/model args ignored)'),
        DeclareLaunchArgument('perception', default_value='false',
                              description='Camera + YOLO + LiDAR fusion: name the obstacle ahead '
                                          '(perception.launch.py)'),
        DeclareLaunchArgument('pass_through_classes', default_value='person',
                              description='perception: comma-separated YOLO classes the robot '
                                          'drives into instead of avoiding; everything else is '
                                          'avoided ("" = avoid all)'),
        DeclareLaunchArgument('semantic_map_file', default_value='',
                              description='perception: JSON file to keep the semantic object '
                                          'map between runs ("" = in memory only)'),
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw',
                              description='perception: camera image topic from the robot'),
        OpaqueFunction(function=setup),
    ])
