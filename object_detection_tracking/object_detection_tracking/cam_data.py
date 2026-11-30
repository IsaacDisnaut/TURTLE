import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from cv_bridge import CvBridge
import cv2


class CameraPublisher(Node):
    """Publish camera frames plus a matching CameraInfo.

    CameraInfo lets scan_detection_fusion convert detection pixels to bearings
    with the real image width/focal length instead of its 640 px fallback.
    No GUI is used, so this node always runs headless.
    """

    def __init__(self):
        super().__init__('camera_publisher')

        self.declare_parameter('device', 0)
        self.declare_parameter('width', 320)
        self.declare_parameter('height', 240)
        self.declare_parameter('fps', 30.0)
        self.declare_parameter('frame_id', 'camera_link')
        # Horizontal field of view used to synthesise intrinsics when the
        # camera is not calibrated (Raspberry Pi Cam v2 ~62.2, typical USB ~60).
        self.declare_parameter('hfov_deg', 62.2)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')

        device = self.get_parameter('device').value
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        fps = float(self.get_parameter('fps').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        hfov_deg = float(self.get_parameter('hfov_deg').value)
        image_topic = str(self.get_parameter('image_topic').value)
        info_topic = str(self.get_parameter('camera_info_topic').value)

        self.publisher_ = self.create_publisher(Image, image_topic, 10)
        self.info_pub = self.create_publisher(CameraInfo, info_topic, 10)
        self.camera_info = self._make_camera_info(hfov_deg)

        # opencv video capture
        self.cap = cv2.VideoCapture(device)
        if not self.cap.isOpened():
            self.get_logger().error('Error: Failed to open camera.')
            return

        # lower resolution = less to capture, convert and send per frame
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.get_logger().info(
            f'Camera resolution: '
            f'{int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))}x'
            f'{int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))} '
            f'(published as {self.width}x{self.height}, hfov={hfov_deg}°, '
            f'frame_id={self.frame_id})')

        self.bridge = CvBridge()
        self.timer = self.create_timer(1.0 / fps, self.timer_callback)

    def _make_camera_info(self, hfov_deg: float) -> CameraInfo:
        """Pinhole intrinsics derived from the horizontal FOV (no distortion)."""
        fx = (self.width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
        cx, cy = self.width / 2.0, self.height / 2.0
        info = CameraInfo()
        info.header.frame_id = self.frame_id
        info.width = self.width
        info.height = self.height
        info.distortion_model = 'plumb_bob'
        info.d = [0.0] * 5
        info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def timer_callback(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('Failed to grab frame', throttle_duration_sec=5.0)
            return

        # resize in case the camera ignored the requested resolution
        if frame.shape[1] != self.width or frame.shape[0] != self.height:
            frame = cv2.resize(frame, (self.width, self.height))

        stamp = self.get_clock().now().to_msg()

        # convert opencv image to ROS2 Image msg
        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        self.publisher_.publish(msg)

        self.camera_info.header.stamp = stamp
        self.info_pub.publish(self.camera_info)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = CameraPublisher()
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
