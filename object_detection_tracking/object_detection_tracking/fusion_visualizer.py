"""RViz helper for LiDAR-camera fusion (no GUI of its own).

Publishes a MarkerArray on /fusion_viz/markers containing:
  * camera_fov   - the camera's horizontal field of view (grey wedge, camera frame)
  * detections   - one coloured bearing wedge + label per YOLO detection, so you
                   can see which LiDAR points the fuser is sampling
  * footprints   - every polygon from scan_detection_fusion's /object_footprints
                   (RViz's Polygon display only shows the last one received)

Bearing math matches scan_detection_fusion's fuser_node: x forward, y left,
angle = atan2(cx_img - u, fx).
"""

import colorsys
import math
import zlib

import rclpy
from rclpy.node import Node
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PolygonStamped
from sensor_msgs.msg import CameraInfo
from vision_msgs.msg import Detection2DArray
from visualization_msgs.msg import Marker, MarkerArray


def label_color(label: str):
    """Stable, distinct colour per class label."""
    hue = (zlib.crc32(label.encode()) % 360) / 360.0
    return colorsys.hsv_to_rgb(hue, 0.9, 1.0)


class FusionVisualizer(Node):
    def __init__(self):
        super().__init__('fusion_visualizer')
        self.declare_parameter('camera_frame', 'camera_link')
        self.declare_parameter('ray_length', 3.0)
        self.declare_parameter('hfov_deg', 62.2)      # used until CameraInfo arrives
        self.declare_parameter('image_width', 320)
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('footprints_topic', '/object_footprints')
        self.declare_parameter('markers_topic', '/fusion_viz/markers')

        self.camera_frame = self.get_parameter('camera_frame').value
        self.ray_length = float(self.get_parameter('ray_length').value)
        self.img_w = int(self.get_parameter('image_width').value)
        hfov = math.radians(float(self.get_parameter('hfov_deg').value))
        self.fx = (self.img_w / 2.0) / math.tan(hfov / 2.0)

        self.pub = self.create_publisher(
            MarkerArray, self.get_parameter('markers_topic').value, 10)
        self.create_subscription(
            Detection2DArray, self.get_parameter('detections_topic').value,
            self.on_detections, 10)
        self.create_subscription(
            CameraInfo, self.get_parameter('camera_info_topic').value, self.on_info, 10)
        self.create_subscription(
            PolygonStamped, self.get_parameter('footprints_topic').value,
            self.on_footprint, 50)

        # Footprints arrive one message per object, all sharing the stamp of one
        # fuser publish cycle -> group by stamp and redraw when a new cycle starts.
        self._fp_stamp = None
        self._fp_polys = []
        self._n_fp_markers = 0
        self._n_det_markers = 0

        self.create_timer(1.0, self.publish_fov)

    # ── camera geometry ─────────────────────────────────────────────────────
    def on_info(self, msg: CameraInfo):
        if msg.k[0] > 0 and msg.width > 0:
            self.fx, self.img_w = float(msg.k[0]), int(msg.width)

    def pixel_to_angle(self, u: float) -> float:
        return math.atan2(self.img_w / 2.0 - u, self.fx)

    def ray_point(self, angle: float, length: float) -> Point:
        return Point(x=length * math.cos(angle), y=length * math.sin(angle), z=0.0)

    def base_marker(self, ns, mid, mtype, frame, stamp, lifetime=0.0):
        m = Marker()
        m.header.frame_id = frame
        m.header.stamp = stamp
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.w = 1.0
        m.frame_locked = True
        m.lifetime = Duration(sec=int(lifetime), nanosec=int((lifetime % 1) * 1e9))
        return m

    # ── static camera FOV wedge ─────────────────────────────────────────────
    def publish_fov(self):
        left = self.pixel_to_angle(0.0)
        right = self.pixel_to_angle(float(self.img_w))
        m = self.base_marker('camera_fov', 0, Marker.LINE_STRIP, self.camera_frame,
                             self.get_clock().now().to_msg())
        m.scale.x = 0.01
        m.color.r = m.color.g = m.color.b = 0.7
        m.color.a = 0.6
        steps = 20
        m.points = [Point()] + [
            self.ray_point(left + (right - left) * i / steps, self.ray_length)
            for i in range(steps + 1)] + [Point()]
        self.pub.publish(MarkerArray(markers=[m]))

    # ── per-detection bearing wedges ────────────────────────────────────────
    def on_detections(self, msg: Detection2DArray):
        stamp = self.get_clock().now().to_msg()
        markers = []
        n = 0
        for det in msg.detections:
            if not det.results:
                continue
            best = max(det.results, key=lambda r: r.hypothesis.score)
            label = best.hypothesis.class_id
            r, g, b = label_color(label)
            u, w = det.bbox.center.position.x, det.bbox.size_x
            a_c = self.pixel_to_angle(u)
            a_l = self.pixel_to_angle(u - w / 2.0)
            a_r = self.pixel_to_angle(u + w / 2.0)

            wedge = self.base_marker('detections', n, Marker.TRIANGLE_LIST,
                                     self.camera_frame, stamp, lifetime=0.6)
            wedge.scale.x = wedge.scale.y = wedge.scale.z = 1.0
            wedge.color.r, wedge.color.g, wedge.color.b, wedge.color.a = r, g, b, 0.25
            wedge.points = [Point(), self.ray_point(a_l, self.ray_length),
                            self.ray_point(a_r, self.ray_length)]
            markers.append(wedge)

            ray = self.base_marker('detections', n + 1, Marker.LINE_LIST,
                                   self.camera_frame, stamp, lifetime=0.6)
            ray.scale.x = 0.015
            ray.color.r, ray.color.g, ray.color.b, ray.color.a = r, g, b, 1.0
            ray.points = [Point(), self.ray_point(a_c, self.ray_length)]
            markers.append(ray)

            txt = self.base_marker('detections', n + 2, Marker.TEXT_VIEW_FACING,
                                   self.camera_frame, stamp, lifetime=0.6)
            p = self.ray_point(a_c, min(1.0, self.ray_length))
            txt.pose.position.x, txt.pose.position.y, txt.pose.position.z = p.x, p.y, 0.15
            txt.scale.z = 0.1
            txt.color.r, txt.color.g, txt.color.b, txt.color.a = r, g, b, 1.0
            txt.text = f'{label} {best.hypothesis.score:.2f}'
            markers.append(txt)
            n += 3

        # remove wedges from the previous frame that no longer exist
        for i in range(n, self._n_det_markers):
            d = Marker()
            d.ns, d.id, d.action = 'detections', i, Marker.DELETE
            markers.append(d)
        self._n_det_markers = n
        if markers:
            self.pub.publish(MarkerArray(markers=markers))

    # ── footprint polygons ──────────────────────────────────────────────────
    def on_footprint(self, msg: PolygonStamped):
        stamp = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if stamp != self._fp_stamp:
            self._fp_stamp = stamp
            self._fp_polys = []
        self._fp_polys.append(msg)

        markers = []
        for i, poly in enumerate(self._fp_polys):
            m = self.base_marker('footprints', i, Marker.LINE_STRIP,
                                 poly.header.frame_id, poly.header.stamp, lifetime=2.0)
            m.frame_locked = False
            m.scale.x = 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.55, 0.0, 1.0
            pts = [Point(x=p.x, y=p.y, z=0.02) for p in poly.polygon.points]
            m.points = pts + pts[:1]
            markers.append(m)
        for i in range(len(self._fp_polys), self._n_fp_markers):
            d = Marker()
            d.ns, d.id, d.action = 'footprints', i, Marker.DELETE
            markers.append(d)
        self._n_fp_markers = len(self._fp_polys)
        self.pub.publish(MarkerArray(markers=markers))


def main():
    rclpy.init()
    node = FusionVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
