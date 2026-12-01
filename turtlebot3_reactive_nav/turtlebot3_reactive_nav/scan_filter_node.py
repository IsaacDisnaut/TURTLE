"""scan_filter_node: /scan -> /scan_filtered with lidar noise removed (see scan_filter.py).

The Nav2 costmaps read /scan_filtered. collision_monitor and AMCL keep the raw /scan
(safety stop must never lose a real return; AMCL has its own noise model).
"""
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan

from turtlebot3_reactive_nav.scan_filter import (TemporalFilter, full_circle, range_check,
                                                 speckle_filter)
from turtlebot3_reactive_nav.velocity_pid_node import install_signal_handlers


class ScanFilterNode(Node):
    def __init__(self):
        super().__init__('scan_filter')
        p = self.declare_parameter
        p('input_topic', 'scan')
        p('output_topic', 'scan_filtered')
        p('min_range', 0.12)            # [m] below the LDS minimum = invalid / robot body
        p('max_range', 3.5)             # [m]
        p('speckle_window', 3)          # beams either side to look for support
        p('neighbor_distance', 0.10)    # [m] a neighbour point this close supports the reading
        p('min_neighbors', 1)           # supporting neighbours needed to keep a reading
        p('temporal_window', 1)         # scans; 1 = off
        p('temporal_min_hits', 2)
        p('temporal_tolerance', 0.05)   # [m]
        g = self.get_parameter
        self.temporal = TemporalFilter(g('temporal_window').value, g('temporal_min_hits').value,
                                       g('temporal_tolerance').value)
        self.pub = self.create_publisher(LaserScan, g('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(LaserScan, g('input_topic').value, self.on_scan,
                                 qos_profile_sensor_data)
        self.prev = None   # previous range-checked scan, for the speckle persistence test
        self.removed = 0
        self.total = 0
        self.create_timer(10.0, self.report)

    def on_scan(self, msg):
        g = self.get_parameter
        min_r = max(g('min_range').value, msg.range_min)
        max_r = min(g('max_range').value, msg.range_max)
        r = range_check(msg.ranges, min_r, max_r)
        valid_in = sum(1 for x in r if x != float('inf'))
        prev = self.prev if self.prev is not None and len(self.prev) == len(r) else None
        self.prev = r
        r = speckle_filter(r, msg.angle_increment, g('speckle_window').value,
                           g('neighbor_distance').value, g('min_neighbors').value,
                           wrap=full_circle(msg.angle_min, msg.angle_increment, len(r)),
                           previous=prev)
        r = self.temporal(r)
        valid_out = sum(1 for x in r if x != float('inf'))
        self.total += valid_in
        self.removed += valid_in - valid_out
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max, out.angle_increment = msg.angle_min, msg.angle_max, msg.angle_increment
        out.time_increment, out.scan_time = msg.time_increment, msg.scan_time
        out.range_min, out.range_max = float(min_r), float(max_r)
        out.ranges = [float(x) for x in r]
        out.intensities = msg.intensities
        self.pub.publish(out)

    def report(self):
        if self.total:
            self.get_logger().info(
                f'removed {self.removed}/{self.total} returns '
                f'({100.0 * self.removed / self.total:.1f}%) in the last 10 s')
        self.removed = self.total = 0


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = ScanFilterNode()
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
