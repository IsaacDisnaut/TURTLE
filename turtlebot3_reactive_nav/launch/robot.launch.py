"""Run on the TurtleBot3 (SBC): turtlebot3_bringup with the driver's odom TF disabled.

When an EKF is used, the EKF must be the only publisher of odom -> base_footprint.
This wraps turtlebot3_bringup/robot.launch.py and feeds it a copy of the model's param
file with `odometry.publish_tf: false`.

  ros2 launch turtlebot3_reactive_nav robot.launch.py              # EKF owns the TF
  ros2 launch turtlebot3_reactive_nav robot.launch.py ekf:=false   # stock behaviour
"""

import os
import re
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    model = LaunchConfiguration('model').perform(context)
    ekf = LaunchConfiguration('ekf').perform(context).lower() in ('true', '1', 'yes')
    bringup_dir = get_package_share_directory('turtlebot3_bringup')

    distro = os.environ.get('ROS_DISTRO', '')
    sub = [distro] if distro == 'humble' else []
    src = os.path.join(bringup_dir, 'param', *sub, f'{model}.yaml')

    # The stock file repeats the '/**' key, so edit it as text instead of round-tripping YAML.
    with open(src) as f:
        text = f.read()
    publish_tf = 'false' if ekf else 'true'
    text, n = re.subn(r'(publish_tf:\s*)(true|false)', rf'\g<1>{publish_tf}', text)
    if n == 0:
        raise RuntimeError(f'publish_tf not found in {src}')
    fd, param_file = tempfile.mkstemp(prefix=f'tb3_{model}_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(text)

    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup_dir, 'launch', 'robot.launch.py')),
        launch_arguments={
            'tb3_param_dir': param_file,
            'usb_port': LaunchConfiguration('usb_port').perform(context),
            'use_sim_time': 'false',
        }.items())]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value=os.environ.get('TURTLEBOT3_MODEL', 'burger')),
        DeclareLaunchArgument('usb_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('ekf', default_value='true',
                              description='true: disable driver odom TF (EKF publishes it)'),
        OpaqueFunction(function=setup),
    ])
