"""Camera + YOLO detector + scan_detection_fusion fuser_node (+ optional RViz).

Requires (started separately, SAME ROS_DOMAIN_ID):
  * turtlebot3_bringup robot.launch.py   -> /scan, odom TF, robot_description
  * optional SLAM / AMCL                 -> map TF (then use map_frame:=map)

    ros2 launch object_detection_tracking fusion_launch.py              # headless
    ros2 launch object_detection_tracking fusion_launch.py rviz:=true   # + RViz2
    # RViz on another PC instead:  ros2 launch object_detection_tracking fusion_rviz.launch.py

Camera mounting (static TF base_link -> camera_link).  Default: front edge of the
Raspberry Pi deck of a TurtleBot3 Burger, looking straight ahead.  Measure yours
and override cam_x / cam_y / cam_z (metres) and cam_yaw / cam_pitch (radians).

Data flow:
  camera_publisher  -> /camera/image_raw, /camera/camera_info
  object_detector   -> /detections, /detections/image
  fuser_node        -> /detected_objects (JSON), /object_markers, /object_footprints
  fusion_visualizer -> /fusion_viz/markers (camera FOV, detection wedges, footprints)
  object_tracker    -> terminal log
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    gui = LaunchConfiguration('gui')
    width = LaunchConfiguration('width')
    hfov = LaunchConfiguration('hfov_deg')
    cam_frame = LaunchConfiguration('camera_frame')
    map_frame = LaunchConfiguration('map_frame')

    args = [
        DeclareLaunchArgument('gui', default_value='false',
                              description='Open an OpenCV window with detections'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz2 with the fusion view'),
        DeclareLaunchArgument('width', default_value='320'),
        DeclareLaunchArgument('height', default_value='240'),
        DeclareLaunchArgument('hfov_deg', default_value='62.2',
                              description='Camera horizontal FOV in degrees'),
        DeclareLaunchArgument('camera_frame', default_value='camera_link'),
        DeclareLaunchArgument('cam_x', default_value='0.04',
                              description='Camera forward offset from base_link (m)'),
        DeclareLaunchArgument('cam_y', default_value='0.0',
                              description='Camera left offset from base_link (m)'),
        DeclareLaunchArgument('cam_z', default_value='0.11',
                              description='Camera height above base_link (m)'),
        DeclareLaunchArgument('cam_yaw', default_value='0.0',
                              description='Camera yaw, + = turned left (rad)'),
        DeclareLaunchArgument('cam_pitch', default_value='0.0',
                              description='Camera pitch, + = tilted down (rad)'),
        DeclareLaunchArgument('map_frame', default_value='odom',
                              description="Fixed frame for fused objects: 'odom' "
                                          "(bringup only) or 'map' (with SLAM/AMCL)"),
        DeclareLaunchArgument('scan_topic', default_value='/scan'),
        DeclareLaunchArgument('estimator', default_value='adaptive',
                              description='q1 | median | mean | trimmed_mean | adaptive'),
        DeclareLaunchArgument('conf_threshold', default_value='0.4'),
        DeclareLaunchArgument('use_tracker', default_value='true',
                              description='Log detections/fused objects to terminal'),
    ]

    camera_tf = Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='camera_static_tf',
        arguments=['--x', LaunchConfiguration('cam_x'),
                   '--y', LaunchConfiguration('cam_y'),
                   '--z', LaunchConfiguration('cam_z'),
                   '--yaw', LaunchConfiguration('cam_yaw'),
                   '--pitch', LaunchConfiguration('cam_pitch'),
                   '--roll', '0',
                   '--frame-id', 'base_link', '--child-frame-id', cam_frame])

    camera = Node(
        package='object_detection_tracking', executable='camera_publisher',
        parameters=[{
            'width': ParameterValue(width, value_type=int),
            'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
            'hfov_deg': ParameterValue(hfov, value_type=float),
            'frame_id': cam_frame,
        }])

    detector = Node(
        package='object_detection_tracking', executable='object_detector',
        parameters=[{
            'show_window': ParameterValue(gui, value_type=bool),
            'conf_threshold': ParameterValue(LaunchConfiguration('conf_threshold'),
                                             value_type=float),
            'detections_topic': '/detections',
        }])

    fuser = Node(
        package='scan_detection_fusion', executable='fuser_node', output='screen',
        parameters=[{
            'topic_scan': LaunchConfiguration('scan_topic'),
            'topic_detections': '/detections',
            'topic_camera_info': '/camera/camera_info',
            # Fallbacks used only until the first CameraInfo arrives
            'hfov_deg': ParameterValue(hfov, value_type=float),
            'image_width': ParameterValue(width, value_type=int),
            'camera_frame': cam_frame,
            'map_frame': map_frame,
            'base_frame': 'base_footprint',
            'estimator': LaunchConfiguration('estimator'),
        }])

    visualizer = Node(
        package='object_detection_tracking', executable='fusion_visualizer',
        parameters=[{
            'camera_frame': cam_frame,
            'hfov_deg': ParameterValue(hfov, value_type=float),
            'image_width': ParameterValue(width, value_type=int),
        }])

    tracker = Node(
        package='object_detection_tracking', executable='object_tracker', output='screen',
        condition=IfCondition(LaunchConfiguration('use_tracker')))

    rviz = Node(
        package='rviz2', executable='rviz2', name='fusion_rviz',
        arguments=['-d', PathJoinSubstitution(
                       [FindPackageShare('object_detection_tracking'), 'rviz', 'fusion.rviz']),
                   '-f', map_frame],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(
        args + [camera_tf, camera, detector, fuser, visualizer, tracker, rviz])
