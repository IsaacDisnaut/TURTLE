"""semantic_map_node: a persistent map of labelled objects (bottle at x, y; chair at x, y).

Takes the labelled obstacles of obstacle_identifier_node (robot frame), moves them into the
map frame with TF and keeps them in a SemanticMap (see semantic_map.py).

Subscribes
  obstacles/labeled   vision_msgs/Detection3DArray  (obstacle_identifier_node, base frame)
  scan                sensor_msgs/LaserScan         to remove objects that were moved away
  TF                  map -> base frame, map -> scan frame

Publishes (transient local: RViz / late subscribers get the current map at once)
  semantic_map/objects     std_msgs/String (JSON)        confirmed objects in the map frame
  semantic_map/markers     visualization_msgs/MarkerArray  cylinders + "bottle #3" labels
  semantic_map/detections  vision_msgs/Detection3DArray  same objects, map frame
  /semantic_map/mask       nav_msgs/OccupancyGrid        keep-out mask for Nav2: lethal disc
                                                         (object + class padding + robot
                                                         radius) + cost falloff per object
  /semantic_map/filter_info nav2_msgs/CostmapFilterInfo  tells KeepoutFilter where the mask is

Services
  semantic_map/save   std_srvs/Trigger   write map_file (also on shutdown and every 30 s)
  semantic_map/clear  std_srvs/Trigger   forget all objects
"""
import json
import math
import os

import rclpy
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose
from visualization_msgs.msg import Marker, MarkerArray

from turtlebot3_reactive_nav.obstacle_identifier_node import COLORS, DEFAULT_COLOR, yaw_of
from turtlebot3_reactive_nav.semantic_map import (SemanticMap, parse_class_values,
                                                  rasterize_mask)
from turtlebot3_reactive_nav.velocity_pid_node import install_signal_handlers

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def apply(tf, x, y):
    tx, ty, yaw = tf
    c, s = math.cos(yaw), math.sin(yaw)
    return tx + c * x - s * y, ty + s * x + c * y


class SemanticMapNode(Node):
    def __init__(self):
        super().__init__('semantic_map')
        p = self.declare_parameter
        p('input_topic', 'obstacles/labeled')
        p('scan_topic', 'scan')
        p('map_frame', 'map')
        p('merge_radius', 0.35)          # [m] sightings closer than this = same object
        p('min_observations', 3)         # camera sightings before an object is on the map
        p('max_misses', 15)              # scans seeing through an object before removing it
        p('see_through_margin', 0.3)     # [m] beam must pass this far behind the object
        p('max_check_range', 3.0)        # [m] only clear objects this close (LiDAR is reliable)
        p('dynamic_classes', ['person', 'dog', 'cat', 'bicycle'])
        p('dynamic_ttl', 2.0)            # [s] moving classes vanish this long after last seen
        p('tentative_ttl', 5.0)          # [s] unconfirmed objects vanish
        p('position_alpha', 0.3)         # running-average weight of a new sighting
        p('map_file', '')                # JSON file to load at start and save to ('' = off)
        p('publish_rate', 1.0)           # [Hz]
        # Nav2 keepout mask (nav2_costmap_2d::KeepoutFilter in both costmaps)
        p('enable_mask', True)
        p('mask_topic', '/semantic_map/mask')
        p('filter_info_topic', '/semantic_map/filter_info')
        p('mask_resolution', 0.05)       # [m]
        p('robot_radius', 0.105)         # [m] added to every zone (filter runs after inflation)
        p('mask_default_padding', 0.05)  # [m] clearance around an object
        p('mask_class_padding', ['person:0.4', 'dog:0.3', 'cat:0.3', 'bicycle:0.3'])
        p('mask_falloff', 0.3)           # [m] cost gradient outside the lethal zone
        p('mask_ignore_classes', [''])   # classes never put into the mask
        p('occupancy_map_topic', '/map')  # mask uses this map's origin/size (see rasterize_mask)
        g = lambda n: self.get_parameter(n).value  # noqa: E731
        self.g = g

        self.map = SemanticMap(g('merge_radius'), g('min_observations'), g('max_misses'),
                               g('dynamic_classes'), g('dynamic_ttl'), g('tentative_ttl'),
                               g('position_alpha'))
        self.map_file = os.path.expanduser(g('map_file')) if g('map_file') else ''
        self.load()
        self.known = set(o.id for o in self.map.confirmed())   # for "new object" log lines
        self.dirty = True

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(Detection3DArray, g('input_topic'), self.on_labeled, 10)
        self.create_subscription(LaserScan, g('scan_topic'), self.on_scan,
                                 qos_profile_sensor_data)
        self.json_pub = self.create_publisher(String, 'semantic_map/objects', LATCHED)
        self.marker_pub = self.create_publisher(MarkerArray, 'semantic_map/markers', LATCHED)
        self.det_pub = self.create_publisher(Detection3DArray, 'semantic_map/detections',
                                             LATCHED)
        self.mask_pub = None
        if g('enable_mask'):
            self.padding = parse_class_values(g('mask_class_padding'))
            self.mask_ignore = set(c for c in g('mask_ignore_classes') if c)
            self.mask_pub = self.create_publisher(OccupancyGrid, g('mask_topic'), LATCHED)
            self.map_grid = None
            self.create_subscription(OccupancyGrid, g('occupancy_map_topic'), self.on_map,
                                     LATCHED)
            info_pub = self.create_publisher(CostmapFilterInfo, g('filter_info_topic'), LATCHED)
            info = CostmapFilterInfo(type=0, filter_mask_topic=g('mask_topic'),  # 0 = keepout
                                     base=0.0, multiplier=1.0)
            info.header.frame_id = g('map_frame')
            info.header.stamp = self.get_clock().now().to_msg()
            info_pub.publish(info)
            self.info_pub = info_pub                     # keep it alive (latched)
        self.create_service(Trigger, 'semantic_map/save', self.srv_save)
        self.create_service(Trigger, 'semantic_map/clear', self.srv_clear)
        self.create_timer(1.0 / max(g('publish_rate'), 0.1), self.publish)
        if self.map_file:
            self.create_timer(30.0, self.save)

        self.get_logger().info(
            f'Semantic map in "{g("map_frame")}": {len(self.map.objects)} objects loaded'
            + (f' from {self.map_file}' if self.map_file else '') + '. '
            f'Objects confirmed after {g("min_observations")} camera sightings.')

    # -------------------------------------------------------------------- TF
    def planar_tf(self, target, source, stamp):
        """(tx, ty, yaw) of source in target at stamp (latest if not available yet)."""
        for t in (Time.from_msg(stamp), Time()):
            try:
                tr = self.tf_buffer.lookup_transform(
                    target, source, t, timeout=Duration(seconds=0.0)).transform
                return tr.translation.x, tr.translation.y, yaw_of(tr.rotation)
            except TransformException as e:
                err = e
        self.get_logger().warn(f'TF {source} -> {target}: {err}', throttle_duration_sec=5.0)
        return None

    # ---------------------------------------------------------------- inputs
    def on_labeled(self, msg):
        to_map = self.planar_tf(self.g('map_frame'), msg.header.frame_id, msg.header.stamp)
        if to_map is None:
            return
        now = stamp_sec(msg.header.stamp)
        for d in msg.detections:
            source = d.id.split(':', 1)[1] if ':' in d.id else 'camera'
            if source != 'camera' or not d.results:
                continue          # memory/lidar labels are not new evidence
            hyp = d.results[0].hypothesis
            x, y = apply(to_map, d.bbox.center.position.x, d.bbox.center.position.y)
            obj = self.map.observe(hyp.class_id, hyp.score, x, y, d.bbox.size.x, now)
            if obj and self.map.is_confirmed(obj) and obj.id not in self.known:
                self.known.add(obj.id)
                self.get_logger().info(
                    f'New object on the map: {obj.label} #{obj.id} at '
                    f'({obj.x:.2f}, {obj.y:.2f})')
            self.dirty = True
        for oid in self.map.expire(now):
            self.forget(oid, 'not seen')

    def on_scan(self, msg):
        """Remove objects whose position the LiDAR now sees through (they were moved)."""
        if not self.map.objects:
            return
        to_scan = self.planar_tf(msg.header.frame_id, self.g('map_frame'), msg.header.stamp)
        if to_scan is None:
            return
        n = len(msg.ranges)
        margin, max_r = self.g('see_through_margin'), self.g('max_check_range')
        now = stamp_sec(msg.header.stamp)
        for obj in list(self.map.objects.values()):
            if now - obj.last_seen < 0.5:
                continue                              # the camera just saw it
            x, y = apply(to_scan, obj.x, obj.y)
            dist = math.hypot(x, y)
            if dist > max_r or dist < 0.2:
                continue
            # beams covering the object (at least the one at its centre and the neighbours)
            half = max(1, int(math.ceil(math.atan2(obj.size / 2.0, dist)
                                        / msg.angle_increment)))
            i0 = int(round((math.atan2(y, x) - msg.angle_min) / msg.angle_increment))
            ranges = [msg.ranges[(i0 + k) % n] for k in range(-half, half + 1)]
            hits = [r for r in ranges if math.isfinite(r) and r >= msg.range_min]
            # +inf = beam went to max range (free). 0 / nan = no return (LDS reports 0):
            # could be a black object absorbing the beam, so it is no evidence either way.
            unknown = sum(1 for r in ranges if not math.isinf(r) and r not in hits)
            if any(r < dist + margin for r in hits):
                seen_through = False                  # something is still there
            elif unknown == 0:
                seen_through = True                   # every beam passes behind it
            else:
                continue
            if self.map.check(obj.id, seen_through):
                self.forget(obj.id, 'LiDAR sees through it (moved away)')

    def on_map(self, msg):
        i = msg.info
        grid = (i.origin.position.x, i.origin.position.y, i.width, i.height, i.resolution)
        if grid != self.map_grid:
            self.map_grid = grid
            self._last_mask_key = None               # redraw the mask on the new grid
            self.dirty = True
            self.get_logger().info(
                f'Keep-out mask follows the map: {i.width}x{i.height} @ {i.resolution} m, '
                f'origin ({grid[0]:.2f}, {grid[1]:.2f})')

    def forget(self, oid, why):
        if oid in self.known:
            self.known.discard(oid)
            self.get_logger().info(f'Object #{oid} removed from the map: {why}')
        self.dirty = True

    # --------------------------------------------------------------- outputs
    def publish(self):
        if not self.dirty:
            return
        self.dirty = False
        g = self.g
        objs = self.map.confirmed()
        stamp = self.get_clock().now().to_msg()
        self.json_pub.publish(String(data=json.dumps(
            {'frame': g('map_frame'), 'objects': self.map.to_list()})))

        arr = Detection3DArray()
        arr.header.stamp, arr.header.frame_id = stamp, g('map_frame')
        markers = MarkerArray()
        # robot's right-hand direction in the map frame (labels go there); map -y if no TF
        right = (0.0, -1.0)
        try:
            tr = self.tf_buffer.lookup_transform(g('map_frame'), 'base_footprint', Time())
            yaw = yaw_of(tr.transform.rotation)
            right = (math.sin(yaw), -math.cos(yaw))
        except TransformException:
            pass
        clear = Marker(ns='semantic_map', action=Marker.DELETEALL)
        clear.header = arr.header
        markers.markers.append(clear)
        for o in objs:
            d = Detection3D(header=arr.header, id=str(o.id))
            d.bbox.center.position.x, d.bbox.center.position.y = o.x, o.y
            d.bbox.center.orientation.w = 1.0
            d.bbox.size.x = d.bbox.size.y = max(o.size, 0.05)
            d.bbox.size.z = 0.3
            hyp = ObjectHypothesisWithPose()
            hyp.hypothesis.class_id, hyp.hypothesis.score = o.label, o.confidence
            hyp.pose.pose = d.bbox.center
            d.results.append(hyp)
            arr.detections.append(d)

            r, gr, b = COLORS.get(o.label, DEFAULT_COLOR)
            m = Marker(header=arr.header, ns='semantic_map', id=2 * o.id, type=Marker.CYLINDER)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = o.x, o.y, 0.1
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = min(max(o.size, 0.08), 1.5)
            m.scale.z = 0.2
            m.color.r, m.color.g, m.color.b, m.color.a = r, gr, b, 0.8
            t = Marker(header=arr.header, ns='semantic_map', id=2 * o.id + 1,
                       type=Marker.TEXT_VIEW_FACING)
            # on the robot's RIGHT of the object (the live label from obstacle_identifier
            # is on its left); dark blue = remembered on the map
            off = o.size / 2.0 + 0.3
            t.pose.position.x = o.x + right[0] * off
            t.pose.position.y = o.y + right[1] * off
            t.pose.position.z = 0.4
            t.pose.orientation.w = 1.0
            t.scale.z = 0.18
            t.color.r, t.color.g, t.color.b, t.color.a = 0.0, 0.2, 0.8, 1.0
            t.text = f'[map] {o.label} #{o.id}'
            markers.markers += [m, t]
        self.det_pub.publish(arr)
        self.marker_pub.publish(markers)
        self.publish_mask(objs, arr.header)

    def publish_mask(self, objs, header):
        """Keep-out zones for nav2 KeepoutFilter: lethal disc + falloff around each object."""
        if self.mask_pub is None:
            return
        g = self.g
        zones = [(o.x, o.y, o.size / 2.0 + self.padding.get(o.label, g('mask_default_padding'))
                  + g('robot_radius'))
                 for o in objs if o.label not in self.mask_ignore]
        if self.map_grid is not None:
            ox, oy, w, h, res = self.map_grid
            grid = (ox, oy, w, h)
        else:
            # no occupancy map (yet): small grid around the objects. Jazzy's KeepoutFilter
            # then refreshes the wrong costmap area, so warn.
            res, grid = g('mask_resolution'), None
            if zones:
                self.get_logger().warn(
                    f'No occupancy map on {g("occupancy_map_topic")}: Nav2 may not show the '
                    f'keep-out zones', throttle_duration_sec=30.0)
        # only when the zones really changed (KeepoutFilter reloads the mask on every message)
        key = tuple((round(x / res), round(y / res), round(r / res)) for x, y, r in zones)
        if key == getattr(self, '_last_mask_key', None):
            return
        self._last_mask_key = key
        ox, oy, w, h, data = rasterize_mask(zones, res, g('mask_falloff'), grid=grid)
        grid = OccupancyGrid(header=header)
        grid.info.map_load_time = header.stamp
        grid.info.resolution = float(res)
        grid.info.width, grid.info.height = w, h
        grid.info.origin.position.x, grid.info.origin.position.y = float(ox), float(oy)
        grid.info.origin.orientation.w = 1.0
        grid.data = data.tolist()
        self.mask_pub.publish(grid)

    # ------------------------------------------------------------ save / load
    def load(self):
        if not self.map_file or not os.path.isfile(self.map_file):
            return
        try:
            with open(self.map_file) as f:
                self.map.load(json.load(f).get('objects', []))
        except (OSError, ValueError, KeyError) as e:
            self.get_logger().error(f'Cannot load {self.map_file}: {e}')

    def save(self):
        if not self.map_file:
            return False
        tmp = self.map_file + '.tmp'
        os.makedirs(os.path.dirname(self.map_file) or '.', exist_ok=True)
        with open(tmp, 'w') as f:
            json.dump({'frame': self.g('map_frame'), 'objects': self.map.to_list()}, f, indent=1)
        os.replace(tmp, self.map_file)
        return True

    def srv_save(self, req, res):
        try:
            res.success = self.save()
            res.message = (f'saved {len(self.map.confirmed())} objects to {self.map_file}'
                           if res.success else 'map_file parameter is empty')
        except OSError as e:
            res.success, res.message = False, str(e)
        return res

    def srv_clear(self, req, res):
        n = len(self.map.objects)
        self.map.clear()
        self.known.clear()
        self.dirty = True
        res.success, res.message = True, f'cleared {n} objects'
        return res


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    install_signal_handlers()
    node = SemanticMapNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.save()
        except OSError as e:
            node.get_logger().error(f'save on shutdown failed: {e}')
        if rclpy.ok():
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
