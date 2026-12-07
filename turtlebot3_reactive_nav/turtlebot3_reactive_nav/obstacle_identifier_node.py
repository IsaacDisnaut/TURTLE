"""obstacle_identifier_node: tell what the obstacle in front of the robot is.

Fuses the LiDAR (where the obstacle is) with YOLO detections from the camera (what it is),
see obstacle_fusion.py for the method.

Subscribes
  scan                 sensor_msgs/LaserScan
  detections           vision_msgs/Detection2DArray  (object_detection_tracking/object_detector)
  camera/camera_info   sensor_msgs/CameraInfo        (fx, cx, width; falls back to hfov_deg)
  TF                   scan frame -> base_frame, scan frame -> camera_frame (static)

Publishes
  obstacle_ahead          std_msgs/String (JSON)  nearest obstacle in the robot's path + all
                                                  clusters in view, with labels
  obstacles/labeled       vision_msgs/Detection3DArray  every labelled cluster (base frame)
  obstacles/markers       visualization_msgs/MarkerArray  cylinders + text for RViz
  speed_limit             nav2_msgs/SpeedLimit  (if enable_speed_limit) slows Nav2's controller
                                                when a class in slow_classes is in the path
"""
import json
import math

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import Point
from sensor_msgs.msg import CameraInfo, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection2DArray, Detection3D, Detection3DArray, \
    ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from turtlebot3_reactive_nav.obstacle_fusion import (
    Cluster, Detection, LabelMemory, assign_labels, cluster_scan, cluster_to_dict, fx_from_hfov,
    beams_near, nearest_in_path, pass_through_points, remove_beams, scan_to_points,
    set_image_span, transform_2d)
import numpy as np
from turtlebot3_reactive_nav.velocity_pid_node import install_signal_handlers

try:
    from nav2_msgs.msg import SpeedLimit
except ImportError:            # nav2_msgs missing: run without the speed-limit output
    SpeedLimit = None


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


# label -> RGB for the markers
COLORS = {'person': (0.1, 0.9, 0.2), 'wall': (0.5, 0.5, 0.5), 'unknown': (1.0, 0.6, 0.0)}
DEFAULT_COLOR = (0.2, 0.6, 1.0)


class ObstacleIdentifier(Node):
    def __init__(self):
        super().__init__('obstacle_identifier')
        p = self.declare_parameter
        p('scan_topic', 'scan')
        p('detections_topic', 'detections')
        p('camera_info_topic', 'camera/camera_info')
        p('base_frame', 'base_footprint')
        p('camera_frame', 'camera_link')      # x forward, y left (NOT the optical frame)
        p('hfov_deg', 62.2)                    # used until CameraInfo arrives
        p('image_width', 320)
        p('max_range', 3.5)                    # [m] ignore LiDAR points further away
        p('cluster_gap', 0.15)                 # [m] split clusters at jumps larger than this
        p('min_cluster_points', 3)
        p('min_coverage', 0.5)                 # box must cover this part of a cluster's span
        p('wall_min_extent', 0.8)              # [m] unlabelled clusters longer than this = wall
        p('max_detection_age', 0.7)            # [s] older YOLO results are ignored
        p('label_hold_time', 1.5)              # [s] keep a label after YOLO loses the object
        p('track_match_radius', 0.35)          # [m]
        p('same_object_depth', 0.4)            # [m] clusters this close behind the nearest
                                               # one in a YOLO box are the same object (legs)
        p('sticky_classes', ['person'])        # keep the label while the LiDAR tracks it
        p('sticky_max_time', 60.0)             # [s] ... at most this long without the camera
        p('inherit_radius', 0.5)               # [m] new cluster near a sticky track inherits
        p('inherit_max_extent', 0.3)           # [m] ... if it is small (a leg, not a wall)
        p('sticky_max_extent', 0.6)            # [m] remembered person label only this wide
        p('memory_frame', 'odom')              # tracks are matched in this fixed frame
        p('path_half_width', 0.25)             # [m] corridor the robot drives through
        p('path_length', 1.5)                  # [m] how far ahead counts as "ahead"
        p('min_score', 0.0)                    # extra filter on YOLO confidence
        p('enable_speed_limit', True)
        p('slow_classes', ['person', 'dog', 'cat', 'bicycle'])
        p('slow_distance', 1.5)                # [m]
        p('slow_percent', 40.0)                # % of max speed while such an object is ahead
        p('speed_limit_topic', 'speed_limit')
        # Drive-through classes: their LiDAR points are removed from copies of the scans
        # that Nav2 reads, so the robot does not avoid them (e.g. a water bottle).
        p('pass_through_classes', [''])         # e.g. ['person']; [''] = off
        p('pass_through_max_extent', 0.5)       # [m] never remove anything bigger
        p('pass_through_radius', 0.08)          # [m] beams this close to the object
        p('pass_through_max_age', 0.5)          # [s] label must be this recent
        p('semantic_scan_inputs', ['scan_filtered', 'scan'])
        p('semantic_scan_outputs', ['scan_filtered_semantic', 'scan_semantic'])
        p('clear_range', 2.9)                   # [m] between obstacle_max_range 2.5 and
                                                # raytrace_max_range 3.0: clears, marks nothing

        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g
        self.fx = fx_from_hfov(math.radians(g('hfov_deg')), g('image_width'))
        self.cx = g('image_width') / 2.0
        self.width = float(g('image_width'))
        self.have_info = False
        self.detections, self.det_stamp = [], -math.inf
        self.memory = LabelMemory(g('track_match_radius'), g('label_hold_time'),
                                  [c for c in g('sticky_classes') if c], g('sticky_max_time'),
                                  g('inherit_radius'), g('inherit_max_extent'),
                                  g('sticky_max_extent'))
        self.tf_cache = {}
        self.last_ahead_key = None
        self.speed_limited = None
        self.last_limit_pub = -math.inf

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Detection2DArray, g('detections_topic'), self.on_detections, 10)
        self.create_subscription(CameraInfo, g('camera_info_topic'), self.on_info,
                                 qos_profile_sensor_data)
        self.json_pub = self.create_publisher(String, 'obstacle_ahead', 10)
        self.det3d_pub = self.create_publisher(Detection3DArray, 'obstacles/labeled', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'obstacles/markers', 10)
        self.pass_classes = set(c for c in g('pass_through_classes') if c)
        self.pass_pts, self.pass_stamp = np.zeros((0, 2)), -math.inf
        self.removing = False
        if self.pass_classes:
            ins, outs = g('semantic_scan_inputs'), g('semantic_scan_outputs')
            if len(ins) != len(outs):
                raise ValueError('semantic_scan_inputs and _outputs must have the same length')
            for src, dst in zip(ins, outs):
                pub = self.create_publisher(LaserScan, dst, qos_profile_sensor_data)
                self.create_subscription(
                    LaserScan, src,
                    lambda m, pub=pub, first=(src == ins[0]): self.on_semantic_scan(m, pub, first),
                    qos_profile_sensor_data)
            self.get_logger().info(
                f'Drive-through classes {sorted(self.pass_classes)}: '
                + ', '.join(f'{a} -> {b}' for a, b in zip(ins, outs)))
        self.limit_pub = None
        if g('enable_speed_limit'):
            if SpeedLimit is None:
                self.get_logger().warn('nav2_msgs not found: speed limit output disabled')
            else:
                self.limit_pub = self.create_publisher(SpeedLimit, g('speed_limit_topic'), 10)

        self.get_logger().info(
            f'Obstacle identifier: {g("scan_topic")} + {g("detections_topic")} -> '
            f'/obstacle_ahead; camera frame "{g("camera_frame")}"'
            + (f', slows to {g("slow_percent"):.0f}% for {g("slow_classes")}'
               if self.limit_pub else ''))

    # ------------------------------------------------------------------ inputs
    def on_info(self, msg):
        if msg.k[0] > 0.0 and msg.width > 0:
            self.fx, self.cx, self.width = msg.k[0], msg.k[2], float(msg.width)
            if not self.have_info:
                self.get_logger().info(
                    f'Camera intrinsics: fx={self.fx:.1f} cx={self.cx:.1f} width={msg.width} '
                    f'(hfov {math.degrees(2 * math.atan(msg.width / 2 / self.fx)):.1f} deg)')
            self.have_info = True

    def on_detections(self, msg):
        dets = []
        for d in msg.detections:
            if not d.results:
                continue
            hyp = max(d.results, key=lambda r: r.hypothesis.score)
            if hyp.hypothesis.score < self.g('min_score'):
                continue
            cx, w = d.bbox.center.position.x, d.bbox.size_x
            dets.append(Detection(hyp.hypothesis.class_id, float(hyp.hypothesis.score),
                                  cx - w / 2.0, cx + w / 2.0))
        self.detections = dets
        self.det_stamp = stamp_sec(msg.header.stamp)

    def fixed_tf(self, stamp):
        """(tx, ty, yaw) base -> memory_frame at stamp (latest if needed); None = no TF."""
        g = self.g
        for t in (Time.from_msg(stamp), Time()):
            try:
                tr = self.tf_buffer.lookup_transform(g('memory_frame'), g('base_frame'), t,
                                                     timeout=Duration(seconds=0.0)).transform
                return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)
            except TransformException:
                continue
        return None

    def planar_tf(self, target, source):
        """(tx, ty, yaw) of source in target. Cached: both transforms are static."""
        key = (target, source)
        if key not in self.tf_cache:
            try:
                t = self.tf_buffer.lookup_transform(target, source, Time(),
                                                    timeout=Duration(seconds=0.0))
            except TransformException as e:
                self.get_logger().warn(f'TF {source} -> {target}: {e}',
                                       throttle_duration_sec=5.0)
                return None
            tr = t.transform
            self.tf_cache[key] = (tr.translation.x, tr.translation.y, yaw_of(tr.rotation))
        return self.tf_cache[key]

    # ------------------------------------------------------------------ fusion
    def on_scan(self, msg):
        g = self.g
        scan_frame = msg.header.frame_id
        to_base = self.planar_tf(g('base_frame'), scan_frame)
        to_cam = self.planar_tf(g('camera_frame'), scan_frame)
        if to_base is None:
            return

        pts, beams = scan_to_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                    msg.range_min, min(msg.range_max, g('max_range')))
        groups = cluster_scan(pts, beams, len(msg.ranges), g('cluster_gap'),
                              g('min_cluster_points'))
        clusters = []
        for idx in groups:
            c = Cluster(points=transform_2d(pts[idx], *to_base))
            if to_cam is not None:
                set_image_span(c, transform_2d(pts[idx], *to_cam), self.fx, self.cx, self.width)
            clusters.append(c)

        now = stamp_sec(msg.header.stamp)
        fresh = abs(now - self.det_stamp) <= g('max_detection_age')
        assign_labels(clusters, self.detections if fresh else [],
                      g('min_coverage'), g('wall_min_extent'), g('same_object_depth'))
        self.memory.update(clusters, now, self.fixed_tf(msg.header.stamp))

        ahead = nearest_in_path(clusters, g('path_half_width'), g('path_length'))
        self.publish(msg, clusters, ahead, fresh)
        self.update_speed_limit(ahead, now)
        if self.pass_classes:
            self.pass_pts = pass_through_points(clusters, self.pass_classes,
                                                g('pass_through_max_extent'))
            self.pass_stamp = now

    def on_semantic_scan(self, msg, pub, log=True):
        """Republish a scan without the beams that hit a drive-through object."""
        g = self.g
        out = LaserScan(header=msg.header, angle_min=msg.angle_min, angle_max=msg.angle_max,
                        angle_increment=msg.angle_increment,
                        time_increment=msg.time_increment, scan_time=msg.scan_time,
                        range_min=msg.range_min, range_max=msg.range_max,
                        intensities=msg.intensities)
        out.ranges = msg.ranges
        recent = abs(stamp_sec(msg.header.stamp) - self.pass_stamp) <= g('pass_through_max_age')
        to_base = self.planar_tf(g('base_frame'), msg.header.frame_id)
        if recent and len(self.pass_pts) and to_base is not None:
            n = len(msg.ranges)
            r = np.asarray(msg.ranges, dtype=float)
            a = msg.angle_min + np.arange(n) * msg.angle_increment
            valid = np.isfinite(r) & (r >= msg.range_min) & (r <= msg.range_max)
            rr = np.where(valid, r, 0.0)
            pts = transform_2d(np.column_stack((rr * np.cos(a), rr * np.sin(a))), *to_base)
            mask = beams_near(pts, valid, self.pass_pts, g('pass_through_radius'))
            if mask.any():
                out.ranges = [float(x) for x in remove_beams(
                    r, mask, msg.range_min, msg.range_max, g('clear_range'))]
            removing = bool(mask.any())
        else:
            removing = False
        if log and removing != self.removing:
            self.removing = removing
            self.get_logger().info(
                'Driving through: removed it from the scans Nav2 uses' if removing
                else 'Nothing removed from the scans')
        pub.publish(out)

    # ----------------------------------------------------------------- outputs
    def publish(self, scan, clusters, ahead, fresh):
        g = self.g
        visible = [c for c in clusters if c.in_view or c is ahead]
        report = {
            'stamp': round(stamp_sec(scan.header.stamp), 3),
            'frame': g('base_frame'),
            'camera_fresh': fresh,
            'obstacle': cluster_to_dict(ahead, True) if ahead else None,
            'objects': [cluster_to_dict(c, c is ahead) for c in visible],
        }
        self.json_pub.publish(String(data=json.dumps(report)))

        key = (ahead.label, ahead.track_id) if ahead else None
        if key != self.last_ahead_key:
            if ahead:
                self.get_logger().info(
                    f'Obstacle ahead: {ahead.label} ({ahead.source}'
                    + (f' {ahead.score:.2f}' if ahead.score else '')
                    + f') at {ahead.distance:.2f} m, {math.degrees(ahead.bearing):+.0f} deg')
            else:
                self.get_logger().info('Path ahead is clear')
            self.last_ahead_key = key

        header = scan.header
        header.frame_id = g('base_frame')
        arr = Detection3DArray(header=header)
        markers = MarkerArray()
        markers.markers.append(Marker(header=header, ns='obstacles', action=Marker.DELETEALL))
        for i, c in enumerate(visible):
            cen = c.centroid
            size = max(c.extent, 0.1)
            d = Detection3D(header=header)
            d.bbox.center.position.x, d.bbox.center.position.y = float(cen[0]), float(cen[1])
            d.bbox.size.x = d.bbox.size.y = size
            d.bbox.size.z = 0.3
            # "<track id>:<source>", source = camera | memory | lidar (semantic_map_node only
            # counts 'camera' as a new sighting)
            d.id = f'{c.track_id}:{c.source}'
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = c.label, c.score
            hyp.pose.pose.position = d.bbox.center.position
            d.results.append(hyp)
            arr.detections.append(d)

            r, gr, b = COLORS.get(c.label, DEFAULT_COLOR)
            alpha = 1.0 if c is ahead else 0.7
            # the cluster's real outline (LiDAR points), thick line in the label colour
            m = Marker(header=header, ns='obstacles', id=3 * i, type=Marker.LINE_STRIP)
            m.pose.orientation.w = 1.0
            m.scale.x = 0.04
            m.color.r, m.color.g, m.color.b, m.color.a = r, gr, b, alpha
            m.points = [Point(x=float(px), y=float(py), z=0.05) for px, py in c.points]
            if len(m.points) == 1:
                m.points.append(m.points[0])
            markers.markers.append(m)
            if c.label != 'wall':
                # small objects: a cylinder so they stand out (walls only get the outline)
                cy = Marker(header=header, ns='obstacles', id=3 * i + 2, type=Marker.CYLINDER)
                cy.pose.position.x, cy.pose.position.y, cy.pose.position.z = \
                    float(cen[0]), float(cen[1]), 0.15
                cy.pose.orientation.w = 1.0
                cy.scale.x = cy.scale.y = min(max(size, 0.1), 0.6)
                cy.scale.z = 0.3
                cy.color.r, cy.color.g, cy.color.b, cy.color.a = r, gr, b, 0.5 * alpha
                markers.markers.append(cy)
            t = Marker(header=header, ns='obstacles', id=3 * i + 1, type=Marker.TEXT_VIEW_FACING)
            # to the robot's left of the object (base +y) so it does not cover the camera
            # wedge; dark text (Nav2 free space is white), red = the obstacle in the path
            t.pose.position.x = float(cen[0])
            t.pose.position.y = float(cen[1]) + min(size, 0.6) / 2.0 + 0.25
            t.pose.position.z = 0.5
            t.pose.orientation.w = 1.0
            t.scale.z = 0.18
            t.color.a = 1.0
            if c is ahead:
                t.color.r = 0.9
            t.text = f'{c.label} {c.distance:.2f}m' + (' [AHEAD]' if c is ahead else '')
            markers.markers.append(t)
        self.det3d_pub.publish(arr)
        self.marker_pub.publish(markers)

    def update_speed_limit(self, ahead, now):
        if self.limit_pub is None:
            return
        g = self.g
        slow = bool(ahead and ahead.label in g('slow_classes')
                    and ahead.distance <= g('slow_distance'))
        # publish on change, and re-send every 2 s in case the controller restarted
        if slow == self.speed_limited and now - self.last_limit_pub < 2.0:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = True
        msg.speed_limit = float(g('slow_percent')) if slow else 0.0   # 0 = no limit
        self.limit_pub.publish(msg)
        if slow != self.speed_limited:
            self.get_logger().info(
                f'Speed limit {g("slow_percent"):.0f}% ({ahead.label} ahead)' if slow
                else 'Speed limit removed')
        self.speed_limited = slow
        self.last_limit_pub = now


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = ObstacleIdentifier()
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
