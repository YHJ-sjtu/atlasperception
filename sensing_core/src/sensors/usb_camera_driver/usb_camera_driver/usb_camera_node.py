import time
from typing import Union

import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image, CompressedImage
from std_msgs.msg import Bool


class USBCameraNode(Node):
    def __init__(self):
        super().__init__('usb_camera_node')
        self.declare_parameter('device', '/dev/my_camera')  # index or path
        self.declare_parameter('frame_rate', 10.0)
        self.declare_parameter('width', 640)
        self.declare_parameter('height', 360)
        self.declare_parameter('frame_id', 'usb_camera')
        self.declare_parameter('pixel_format', 'MJPG')  # MJPG/YUYV/NV12
        self.declare_parameter('topic_image', 'usb_camera/image')
        self.declare_parameter('topic_alive', 'usb_camera/alive')
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')
        self.declare_parameter('heartbeat_timeout', 2.0)
        self.declare_parameter('heartbeat_period', 0.5)

        self.device: Union[int, str] = self._parse_device(self.get_parameter('device').value)
        self.frame_rate = float(self.get_parameter('frame_rate').value)
        self.width = int(self.get_parameter('width').value)
        self.height = int(self.get_parameter('height').value)
        self.frame_id = self.get_parameter('frame_id').value
        self.pixel_format = str(self.get_parameter('pixel_format').value).upper()
        self.topic_image = self.get_parameter('topic_image').value
        self.topic_alive = self.get_parameter('topic_alive').value
        self.publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.compressed_suffix = str(self.get_parameter('compressed_suffix').value).strip('/')
        self.heartbeat_timeout = float(self.get_parameter('heartbeat_timeout').value)
        self.bridge = CvBridge()

        self.pub_image = self.create_publisher(Image, self.topic_image, qos_profile_sensor_data)
        self.pub_alive = self.create_publisher(Bool, self.topic_alive, qos_profile_sensor_data)
        self.pub_image_compressed = None
        if self.publish_compressed:
            self.pub_image_compressed = self.create_publisher(
                CompressedImage,
                f"{self.topic_image.rstrip('/')}/{self.compressed_suffix}",
                qos_profile_sensor_data
            )

        period = 1.0 / max(0.1, self.frame_rate)
        self.timer = self.create_timer(period, self.capture_once)
        hb_period = float(self.get_parameter('heartbeat_period').value)
        self.hb_timer = self.create_timer(hb_period, self._heartbeat)

        self.cap = None
        self.last_frame_time = self.get_clock().now()
        self._alive_state = False
        self._last_warn_time = 0.0

        self._open_camera()
        self.get_logger().info(f'USB camera node started on device {self.device} at {self.frame_rate} FPS')

    @staticmethod
    def _parse_device(val: str) -> Union[int, str]:
        try:
            # allow numeric strings to become int index
            return int(val)
        except ValueError:
            return val

    def _open_camera(self):
        if self.cap:
            self.cap.release()
        self.cap = cv2.VideoCapture(self.device)
        if self.width > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
        if self.height > 0:
            self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
        if self.frame_rate > 0:
            self.cap.set(cv2.CAP_PROP_FPS, self.frame_rate)

        # Try to set pixel format via FOURCC when possible
        fourcc_map = {
            'MJPG': 'MJPG',
            'YUYV': 'YUYV',
            'NV12': 'NV12',
        }
        if self.pixel_format in fourcc_map:
            fourcc = cv2.VideoWriter_fourcc(*fourcc_map[self.pixel_format])
            self.cap.set(cv2.CAP_PROP_FOURCC, fourcc)
        else:
            self.get_logger().warn(f'Unknown pixel_format {self.pixel_format}, using camera default')

        if not self.cap.isOpened():
            self.get_logger().error(f'Failed to open camera {self.device}')
        else:
            self.get_logger().info(f'Camera {self.device} opened, resolution {self.width}x{self.height}')

    def capture_once(self):
        if self.cap is None or not self.cap.isOpened():
            self._open_camera()
            if self.cap is None or not self.cap.isOpened():
                self._set_alive(False)
                return
        ok, frame = self.cap.read()
        if not ok or frame is None:
            now = time.time()
            if now - self._last_warn_time > 5:
                self.get_logger().warning('Failed to read frame from camera')
                self._last_warn_time = now
            self._set_alive(False)
            return

        stamp = self.get_clock().now().to_msg()
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = self.frame_id
        self.pub_image.publish(img_msg)

        if self.publish_compressed and self.pub_image_compressed:
            comp = self._encode_compressed(frame, stamp)
            if comp is not None:
                self.pub_image_compressed.publish(comp)

        self.last_frame_time = self.get_clock().now()
        self._set_alive(True)

    def _set_alive(self, state: bool):
        if state != self._alive_state:
            self._alive_state = state
            self.pub_alive.publish(Bool(data=state))
        elif state:
            # periodically reaffirm alive with frames
            self.pub_alive.publish(Bool(data=True))

    def _heartbeat(self):
        now = self.get_clock().now()
        elapsed = (now - self.last_frame_time).nanoseconds / 1e9
        if elapsed > self.heartbeat_timeout:
            self._set_alive(False)

    @staticmethod
    def _encode_compressed(img, stamp) -> Optional[CompressedImage]:
        ok, encoded = cv2.imencode('.jpg', img)
        if not ok:
            return None
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()
        return msg

    def destroy_node(self):
        if self.cap:
            self.cap.release()
        return super().destroy_node()


def main():
    rclpy.init()
    node = USBCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
