"""scan_map_corrector: re-localise AMCL when the lidar scan does not fit the map.

Every `period` seconds:
  1. take the latest /scan and the robot pose map->base_footprint (AMCL's estimate) at the
     scan time,
  2. score how well the scan fits the map at that pose (likelihood field, 1.0 = perfect),
  3. search x/y/yaw around it for the best fit (scan_matcher.match),
  4. if the best fit is good (>= min_score), clearly better than the current one
     (>= min_gain) and the correction is not negligible, publish the corrected pose on
     /initialpose. AMCL re-seeds its particles around it.

Diagnostics on /scan_match (Float32MultiArray):
  [current_score, best_score, dx, dy, dyaw_deg, applied(0/1)]
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32MultiArray
import tf2_ros

from turtlebot3_reactive_nav.scan_matcher import LikelihoodField, match, scan_points
from turtlebot3_reactive_nav.velocity_pid_node import install_signal_handlers


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class ScanMapCorrector(Node):
    def __init__(self):
        super().__init__('scan_map_corrector')
        p = self.declare_parameter
        p('enabled', True)
        p('scan_topic', 'scan')
        p('map_topic', 'map')
        p('odom_topic', 'odom')
        p('global_frame', 'map')
        p('base_frame', 'base_footprint')
        p('period', 1.0)                 # [s] how often to check
        p('sigma', 0.05)                 # [m] likelihood field width
        p('lin_window', 0.25)            # [m] search +- in x and y
        p('ang_window_deg', 35.0)        # [deg] search +- in yaw
        p('prior_weight', 0.05)          # penalty for big corrections (corridor ambiguity)
        p('min_score', 0.6)              # best fit must be at least this good
        p('min_gain', 0.15)              # and this much better than the current pose
        p('min_correction', 0.04)        # [m] ignore smaller position corrections ...
        p('min_correction_deg', 3.0)     # ... and smaller yaw corrections (both small -> skip)
        p('apply_fraction', 1.0)         # 1 = jump to the matched pose, <1 = move part way
        p('max_angular_speed', 0.6)      # [rad/s] skip while turning faster (scan/TF timing)
        p('cov_xy', 0.0025)              # [m^2] covariance sent to AMCL (0.05 m std)
        p('cov_yaw', 0.003)              # [rad^2] (~3 deg std)
        g = lambda k: self.get_parameter(k).value  # noqa: E731
        self.g = g

        self.field = None
        self.scan = None
        self.wz = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(OccupancyGrid, g('map_topic'), self.on_map, map_qos)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, g('odom_topic'), self.on_odom, 10)
        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, 'initialpose', 10)
        self.diag_pub = self.create_publisher(Float32MultiArray, 'scan_match', 10)
        self.create_timer(g('period'), self.tick)

    def on_map(self, msg):
        occ = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.field = LikelihoodField(occ, msg.info.resolution, msg.info.origin.position.x,
                                     msg.info.origin.position.y, sigma=self.g('sigma'))
        self.get_logger().info(
            f'map {msg.info.width}x{msg.info.height} loaded for scan matching')

    def on_scan(self, msg):
        self.scan = msg

    def on_odom(self, msg):
        self.wz = msg.twist.twist.angular.z

    def tick(self):
        g = self.g
        if not g('enabled') or self.field is None or self.scan is None:
            return
        if abs(self.wz) > g('max_angular_speed'):
            return
        scan = self.scan
        try:
            base = self.tf_buffer.lookup_transform(
                g('global_frame'), g('base_frame'), Time.from_msg(scan.header.stamp),
                timeout=Duration(seconds=0.1))
            sensor = self.tf_buffer.lookup_transform(
                g('base_frame'), scan.header.frame_id, Time(), timeout=Duration(seconds=0.1))
        except Exception as e:  # noqa: BLE001  (no AMCL pose yet / TF gap)
            self.get_logger().debug(f'no pose for scan: {e}')
            return
        x = base.transform.translation.x
        y = base.transform.translation.y
        yaw = yaw_of(base.transform.rotation)
        off = (sensor.transform.translation.x, sensor.transform.translation.y)
        syaw = yaw_of(sensor.transform.rotation)
        a, r = scan_points(scan.ranges, scan.angle_min + syaw, scan.angle_increment,
                           max(0.12, scan.range_min), min(3.5, scan.range_max))
        if r.size < 30:
            return
        bx, by, byaw, best, cur = match(
            self.field, a, r, x, y, yaw, sensor_offset=off,
            lin_window=g('lin_window'), ang_window=math.radians(g('ang_window_deg')),
            prior_weight=g('prior_weight'))
        dx, dy, dyaw = bx - x, by - y, wrap(byaw - yaw)
        big = (math.hypot(dx, dy) >= g('min_correction') or
               abs(math.degrees(dyaw)) >= g('min_correction_deg'))
        apply = best >= g('min_score') and best - cur >= g('min_gain') and big
        self.diag_pub.publish(Float32MultiArray(
            data=[cur, best, dx, dy, math.degrees(dyaw), 1.0 if apply else 0.0]))
        if not apply:
            return
        f = g('apply_fraction')
        nx, ny, nyaw = x + f * dx, y + f * dy, yaw + f * dyaw
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = g('global_frame')
        msg.header.stamp = scan.header.stamp
        msg.pose.pose.position.x = nx
        msg.pose.pose.position.y = ny
        msg.pose.pose.orientation.z = math.sin(nyaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(nyaw / 2.0)
        cov = [0.0] * 36
        cov[0] = cov[7] = g('cov_xy')
        cov[35] = g('cov_yaw')
        msg.pose.covariance = cov
        self.pose_pub.publish(msg)
        self.get_logger().info(
            f'scan/map mismatch (fit {cur:.2f} -> {best:.2f}): corrected pose by '
            f'dx={dx:+.2f} m dy={dy:+.2f} m dyaw={math.degrees(dyaw):+.1f} deg')


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = ScanMapCorrector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
