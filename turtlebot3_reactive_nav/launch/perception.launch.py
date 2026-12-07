"""Camera topic -> YOLO -> LiDAR fusion: tell what the obstacle ahead is.

Does NOT start a camera: the robot (or the Gazebo bridge) already publishes the image.

  /camera/image_raw (from the robot)
     -> object_detector (YOLOv5 ONNX, object_detection_tracking) -> /detections
  /detections + /scan (+ /camera/camera_info if available)
     -> obstacle_identifier (this package) -> /obstacle_ahead, /obstacles/markers,
                                              /speed_limit (Nav2 slows down near people)
  /obstacles/labeled + TF map -> semantic_map -> /semantic_map/objects, /semantic_map/markers
                                                 (persistent "bottle at x, y" in the map frame)

Started by reactive_navigation.launch.py with perception:=true, or on its own:
  ros2 launch turtlebot3_reactive_nav perception.launch.py
  ros2 launch turtlebot3_reactive_nav perception.launch.py image_topic:=/my_cam/image_raw
  ros2 launch turtlebot3_reactive_nav perception.launch.py rviz:=true   # RViz with labels

Camera mounting = TF base_link -> camera_link. The robot publishes it (0.04, 0, 0.11);
camera_tf:=true publishes it from cam_x/y/z/yaw instead (metres / rad), e.g. in Gazebo.
Without CameraInfo the horizontal FOV comes from hfov_deg and width (image width in px).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'turtlebot3_reactive_nav'


def as_bool(value):
    return str(value).lower() in ('true', '1', 'yes', 'on')


def find_model(name):
    """Look for the YOLO ONNX file in the usual places (workspace root, ~/turtlebot3)."""
    share = get_package_share_directory(PKG)
    # share = <ws>/install/<pkg>/share/<pkg>
    ws_root = os.path.abspath(os.path.join(share, '..', '..', '..', '..'))
    for d in (ws_root, os.path.expanduser('~/TURTLE'), os.path.expanduser('~/turtlebot3')):
        path = os.path.join(d, name)
        if os.path.isfile(path):
            return path
    return ''


def setup(context):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'use_sim_time', 'image_topic', 'camera_info_topic', 'yolo_model', 'input_size',
        'conf_threshold', 'cam_x', 'cam_y', 'cam_z', 'cam_yaw', 'camera_tf', 'width',
        'hfov_deg', 'scan_topic', 'speed_limit', 'semantic_map', 'map_frame',
        'semantic_map_file', 'robot_radius', 'mask', 'rviz', 'pass_through_classes')}
    pass_classes = [c.strip() for c in cfg['pass_through_classes'].split(',') if c.strip()]
    sim = as_bool(cfg['use_sim_time'])
    model = cfg['yolo_model'] or find_model(f'yolov5s_{cfg["input_size"]}.onnx')
    if not model:
        raise RuntimeError(f'yolov5s_{cfg["input_size"]}.onnx not found; pass yolo_model:=/path')

    actions = [LogInfo(msg=f'[{PKG}] perception: image={cfg["image_topic"]} yolo={model}')]

    if as_bool(cfg['camera_tf']):
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher', name='camera_static_tf',
            arguments=['--x', cfg['cam_x'], '--y', cfg['cam_y'], '--z', cfg['cam_z'],
                       '--yaw', cfg['cam_yaw'], '--pitch', '0', '--roll', '0',
                       '--frame-id', 'base_link', '--child-frame-id', 'camera_link'],
            parameters=[{'use_sim_time': sim}]))

    actions.append(Node(
        package='object_detection_tracking', executable='object_detector', output='screen',
        parameters=[{'use_sim_time': sim, 'model_path': model,
                     'input_size': int(cfg['input_size']),
                     'conf_threshold': float(cfg['conf_threshold']),
                     'image_topic': cfg['image_topic'], 'detections_topic': '/detections'}]))

    actions.append(Node(
        package=PKG, executable='obstacle_identifier_node', name='obstacle_identifier',
        output='screen',
        parameters=[os.path.join(get_package_share_directory(PKG), 'param',
                                 'obstacle_identifier.yaml'),
                    {'use_sim_time': sim, 'scan_topic': cfg['scan_topic'],
                     'camera_info_topic': cfg['camera_info_topic'],
                     'hfov_deg': float(cfg['hfov_deg']), 'image_width': int(cfg['width']),
                     'enable_speed_limit': as_bool(cfg['speed_limit']),
                     'pass_through_classes': pass_classes or ['']}]))

    # camera FOV wedge + one labelled wedge per YOLO box (object_detection_tracking)
    actions.append(Node(
        package='object_detection_tracking', executable='fusion_visualizer',
        parameters=[{'use_sim_time': sim, 'camera_frame': 'camera_link',
                     'hfov_deg': float(cfg['hfov_deg']), 'image_width': int(cfg['width']),
                     'camera_info_topic': cfg['camera_info_topic']}]))

    if as_bool(cfg['rviz']):
        actions.append(Node(
            package='rviz2', executable='rviz2', name='perception_rviz', output='screen',
            arguments=['-d', os.path.join(get_package_share_directory(PKG), 'rviz',
                                          'perception.rviz')],
            parameters=[{'use_sim_time': sim}]))

    if as_bool(cfg['semantic_map']):
        actions.append(Node(
            package=PKG, executable='semantic_map_node', name='semantic_map', output='screen',
            parameters=[os.path.join(get_package_share_directory(PKG), 'param',
                                     'semantic_map.yaml'),
                        {'use_sim_time': sim, 'scan_topic': cfg['scan_topic'],
                         'map_frame': cfg['map_frame'],
                         'map_file': cfg['semantic_map_file'],
                         'robot_radius': float(cfg['robot_radius']),
                         'enable_mask': as_bool(cfg['mask']),
                         # never make a keep-out zone around something we drive through
                         'mask_ignore_classes': pass_classes or ['']}]))
    return actions


def generate_launch_description():
    args = [
        ('use_sim_time', 'false', 'Use /clock'),
        ('image_topic', '/camera/image_raw', 'Image topic published by the robot'),
        ('camera_info_topic', '/camera/camera_info',
         'CameraInfo topic (optional: hfov_deg/width are used until it arrives)'),
        ('yolo_model', '', 'YOLOv5 ONNX file (default: yolov5s_<input_size>.onnx in the '
                           'workspace root or ~/turtlebot3)'),
        ('input_size', '320', 'YOLO input size the ONNX was exported with'),
        ('conf_threshold', '0.4', 'YOLO confidence threshold'),
        ('camera_tf', 'false', 'Publish static TF base_link -> camera_link (the robot already '
                               'publishes it; set true only if it does not)'),
        ('cam_x', '0.04', 'Camera forward of base_link [m]'),
        ('cam_y', '0.0', 'Camera left of base_link [m]'),
        ('cam_z', '0.11', 'Camera above base_link [m]'),
        ('cam_yaw', '0.0', 'Camera yaw, + = left [rad]'),
        ('width', '320', 'Image width [px] (fallback until CameraInfo arrives)'),
        ('hfov_deg', '62.2', 'Camera horizontal FOV [deg] (fallback until CameraInfo arrives)'),
        ('scan_topic', 'scan', 'LiDAR topic'),
        ('speed_limit', 'true', 'Slow Nav2 down while a person/animal is in the path'),
        ('semantic_map', 'true', 'Remember labelled objects in the map frame (semantic_map_node)'),
        ('map_frame', 'map', "Frame of the semantic map: 'map' (AMCL/SLAM) or 'odom'"),
        ('pass_through_classes', 'person',
         'Comma-separated classes to drive into (everything else is avoided): removed from /scan_filtered_semantic and '
         '/scan_semantic (Nav2 must read those: reactive_navigation.launch.py does it)'),
        ('rviz', 'false', 'Start RViz with Nav2 + perception displays (rviz/perception.rviz); '
                          'reactive_navigation.launch.py perception:=true adds them itself'),
        ('mask', 'true', 'Publish the semantic objects as a Nav2 keep-out mask '
                         '(/semantic_map/mask + /semantic_map/filter_info)'),
        ('robot_radius', '0.105', 'Robot radius added to every keep-out zone [m]'),
        ('semantic_map_file', '', 'JSON file to load/save the semantic map ("" = in memory '
                                  'only), e.g. ~/.ros/semantic_map.json'),
    ]
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in args]
        + [OpaqueFunction(function=setup)])
