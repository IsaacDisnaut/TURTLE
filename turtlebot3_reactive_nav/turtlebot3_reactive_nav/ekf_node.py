"""EKF localization node for TurtleBot3.

Fuses wheel odometry velocities (/odom) with the IMU gyro (and optionally IMU yaw)
and publishes:
    * nav_msgs/Odometry on `output_topic` (default: odometry/filtered)
    * TF  odom -> base_footprint   (the robot driver's own odom TF must be disabled)

Global localization (map -> odom) is still done by AMCL inside Nav2; this node provides
the smooth, continuous odom -> base frame transform that AMCL and the controllers use.
"""

import math

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

from turtlebot3_reactive_nav.ekf_core import DiffDriveEKF, TH, V, W, X, Y


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class EkfNode(Node):

    def __init__(self):
        super().__init__('ekf_node')

        p = self.declare_parameter
        self.odom_topic = p('odom_topic', '/odom').value
        self.imu_topic = p('imu_topic', '/imu').value
        self.output_topic = p('output_topic', 'odometry/filtered').value
        self.odom_frame = p('odom_frame', 'odom').value
        self.base_frame = p('base_frame', 'base_footprint').value
        self.publish_tf = p('publish_tf', True).value
        self.frequency = p('frequency', 50.0).value
        self.use_imu = p('use_imu', True).value
        self.use_imu_yaw = p('use_imu_yaw', False).value
        self.sensor_timeout = p('sensor_timeout', 0.5).value

        # Measurement variances (sigma^2)
        self.r_odom_v = p('odom_v_variance', 0.0025).value     # (0.05 m/s)^2
        self.r_odom_w = p('odom_w_variance', 0.01).value       # (0.1 rad/s)^2
        self.r_imu_w = p('imu_w_variance', 0.0004).value       # (0.02 rad/s)^2
        self.r_imu_yaw = p('imu_yaw_variance', 0.0025).value   # (0.05 rad)^2

        process_noise = p('process_noise', [1e-4, 1e-4, 1e-4, 0.5, 1.0]).value
        initial_cov = p('initial_covariance', [1e-3, 1e-3, 1e-3, 1e-2, 1e-2]).value
        gate = p('mahalanobis_threshold', 0.0).value

        self.ekf = DiffDriveEKF(process_noise, initial_cov, gate)
        self.last_time = None
        self.last_odom_time = None
        self.last_imu_time = None
        self.imu_yaw_offset = None

        self.odom_pub = self.create_publisher(Odometry, self.output_topic, 10)
        self.tf_broadcaster = TransformBroadcaster(self) if self.publish_tf else None

        self.create_subscription(Odometry, self.odom_topic, self.odom_cb, qos_profile_sensor_data)
        if self.use_imu:
            self.create_subscription(Imu, self.imu_topic, self.imu_cb, qos_profile_sensor_data)

        self.create_service(Trigger, '~/reset', self.reset_cb)
        self.create_timer(1.0 / self.frequency, self.timer_cb)

        self.get_logger().info(
            f'EKF started: odom={self.odom_topic} imu={self.imu_topic if self.use_imu else "off"} '
            f'(yaw {"on" if self.use_imu_yaw else "off"}) -> {self.output_topic}, '
            f'TF {self.odom_frame}->{self.base_frame} {"on" if self.publish_tf else "off"}')

    # ----------------------------------------------------------------- helpers
    def now_sec(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def predict_to_now(self):
        t = self.now_sec()
        if t <= 0.0:          # sim time not received yet
            return None
        if self.last_time is not None:
            dt = t - self.last_time
            if dt < 0.0:      # clock jumped back (e.g. sim reset)
                self.get_logger().warn('Time jumped backwards, resetting EKF')
                self.ekf.reset()
            else:
                self.ekf.predict(min(dt, 1.0))
        self.last_time = t
        return t

    # --------------------------------------------------------------- callbacks
    def odom_cb(self, msg):
        t = self.predict_to_now()
        if t is None:
            return
        self.last_odom_time = t
        self.ekf.update(
            [msg.twist.twist.linear.x, msg.twist.twist.angular.z],
            [V, W],
            [self.r_odom_v, self.r_odom_w])

    def imu_cb(self, msg):
        t = self.predict_to_now()
        if t is None:
            return
        self.last_imu_time = t
        self.ekf.update([msg.angular_velocity.z], [W], [self.r_imu_w])

        if self.use_imu_yaw:
            q = msg.orientation
            if q.w == 0.0 and q.x == 0.0 and q.y == 0.0 and q.z == 0.0:
                return
            yaw = yaw_from_quaternion(q)
            if self.imu_yaw_offset is None:
                # IMU yaw is relative: align its first sample with the current EKF heading.
                self.imu_yaw_offset = yaw - self.ekf.s[TH]
                return
            self.ekf.update([yaw - self.imu_yaw_offset], [TH], [self.r_imu_yaw])

    def reset_cb(self, request, response):
        self.ekf.reset()
        self.imu_yaw_offset = None
        response.success = True
        response.message = 'EKF state reset to origin'
        self.get_logger().info(response.message)
        return response

    def timer_cb(self):
        t = self.predict_to_now()
        if t is None:
            return
        if self.last_odom_time is None or t - self.last_odom_time > self.sensor_timeout:
            self.get_logger().warn(
                f'No odometry on {self.odom_topic} for > {self.sensor_timeout}s',
                throttle_duration_sec=5.0)
        if self.use_imu and (self.last_imu_time is None
                             or t - self.last_imu_time > self.sensor_timeout):
            self.get_logger().warn(
                f'No IMU on {self.imu_topic} for > {self.sensor_timeout}s',
                throttle_duration_sec=5.0)
        self.publish(self.get_clock().now().to_msg())

    def publish(self, stamp):
        s, P = self.ekf.s, self.ekf.P
        qz, qw = math.sin(s[TH] / 2.0), math.cos(s[TH] / 2.0)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.pose.pose.position.x = float(s[X])
        odom.pose.pose.position.y = float(s[Y])
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(s[V])
        odom.twist.twist.angular.z = float(s[W])

        # 6x6 row-major covariance: (x, y, z, roll, pitch, yaw)
        pc = [0.0] * 36
        pc[0], pc[1], pc[5] = P[X, X], P[X, Y], P[X, TH]
        pc[6], pc[7], pc[11] = P[Y, X], P[Y, Y], P[Y, TH]
        pc[30], pc[31], pc[35] = P[TH, X], P[TH, Y], P[TH, TH]
        pc[14] = pc[21] = pc[28] = 1e-6
        odom.pose.covariance = [float(v) for v in pc]

        tc = [0.0] * 36
        tc[0], tc[5], tc[30], tc[35] = P[V, V], P[V, W], P[W, V], P[W, W]
        tc[7] = tc[14] = tc[21] = tc[28] = 1e-6
        odom.twist.covariance = [float(v) for v in tc]
        self.odom_pub.publish(odom)

        if self.tf_broadcaster is not None:
            tf = TransformStamped()
            tf.header.stamp = stamp
            tf.header.frame_id = self.odom_frame
            tf.child_frame_id = self.base_frame
            tf.transform.translation.x = float(s[X])
            tf.transform.translation.y = float(s[Y])
            tf.transform.rotation.z = qz
            tf.transform.rotation.w = qw
            self.tf_broadcaster.sendTransform(tf)


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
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
