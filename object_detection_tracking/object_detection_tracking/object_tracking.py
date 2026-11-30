import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from vision_msgs.msg import Detection2DArray


class ObjectTracker(Node):
    """Terminal-only monitor (no GUI).

    Logs raw camera detections from /detections and, when
    scan_detection_fusion's fuser_node is running, the range-resolved
    objects it publishes on /detected_objects (JSON).
    """

    def __init__(self):
        super().__init__('object_tracker')
        self.declare_parameter('detections_topic', '/detections')
        self.declare_parameter('fused_topic', '/detected_objects')

        self.create_subscription(
            Detection2DArray, self.get_parameter('detections_topic').value,
            self.detections_callback, 10)
        self.create_subscription(
            String, self.get_parameter('fused_topic').value, self.fused_callback, 10)

    def detections_callback(self, msg: Detection2DArray):
        items = []
        for det in msg.detections:
            if not det.results:
                continue
            best = max(det.results, key=lambda r: r.hypothesis.score)
            items.append(
                f'{best.hypothesis.class_id} ({best.hypothesis.score:.2f}) '
                f'@ px=({det.bbox.center.position.x:.0f},{det.bbox.center.position.y:.0f})')
        if items:
            self.get_logger().info(f"Tracking: {', '.join(items)}")

    def fused_callback(self, msg: String):
        try:
            data = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().info(f'Fused: {msg.data}')
            return
        objects = data.get('objects', [])
        if not objects:
            return
        parts = [
            f"{o.get('friendly_label', o.get('label', '?'))} "
            f"{o.get('distance', float('nan')):.2f}m "
            f"map=({o.get('map_x', float('nan')):.2f},{o.get('map_y', float('nan')):.2f})"
            for o in objects
        ]
        self.get_logger().info(f"Fused [{data.get('pose_source', '?')}]: {'; '.join(parts)}")


def main():
    rclpy.init()
    node = ObjectTracker()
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
