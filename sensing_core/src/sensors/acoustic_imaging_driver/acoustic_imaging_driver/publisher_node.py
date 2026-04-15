import os
import re
import threading
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import requests
from requests.auth import HTTPDigestAuth
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from std_msgs.msg import Float32MultiArray, Bool
from sensor_msgs.msg import Image, CompressedImage
from sensing_data_manager.data_manager import DataManager


class AcousticImagingNode(Node):
    def __init__(self):
        super().__init__('acoustic_imaging_node')
        self.declare_parameter('dev_ip', '192.168.1.64')
        self.declare_parameter('username', 'admin')
        self.declare_parameter('password', 'Ship121!')
        self.declare_parameter('topic', 'acoustic_imaging')
        self.declare_parameter('topic_image', 'acoustic_imaging/image')
        self.declare_parameter('topic_intensity', 'acoustic_imaging/intensity')
        self.declare_parameter('topic_stats', 'acoustic_imaging/stats')
        self.declare_parameter('topic_alive', 'acoustic_imaging/alive')
        self.declare_parameter('publish_compressed', True)
        self.declare_parameter('compressed_suffix', 'compressed')
        self.declare_parameter('heartbeat_period', 1.0)
        self.declare_parameter('heartbeat_timeout', 5.0)
        self.declare_parameter('save_raw_images', False)
        self.declare_parameter('save_dir', '')
        self.declare_parameter('data_root', '~/.ros/sensing_data/acoustic_imaging')
        self.declare_parameter('session_prefix', 'acoustic')

        dev_ip = self.get_parameter('dev_ip').get_parameter_value().string_value
        username = self.get_parameter('username').get_parameter_value().string_value
        password = self.get_parameter('password').get_parameter_value().string_value
        self.save_raw = self.get_parameter('save_raw_images').get_parameter_value().bool_value
        root = self.get_parameter('data_root').get_parameter_value().string_value
        sess_prefix = self.get_parameter('session_prefix').get_parameter_value().string_value
        self.data_mgr = DataManager(Path(root), name='acoustic_imaging', session_prefix=sess_prefix)
        configured_dir = self.get_parameter('save_dir').get_parameter_value().string_value
        self.save_dir = configured_dir if configured_dir else str(self.data_mgr.child('raw'))
        if self.save_raw:
            os.makedirs(self.save_dir, exist_ok=True)

        self.alert_url = f"http://{dev_ip}/ISAPI/Event/notification/alertStream"
        self.auth = HTTPDigestAuth(username, password)
        # Publish native ROS messages instead of custom sensing_msgs
        self.topic_image = self.get_parameter('topic_image').value
        self.pub_image = self.create_publisher(Image, self.topic_image, qos_profile_sensor_data)
        self.pub_intensity = self.create_publisher(
            Float32MultiArray, self.get_parameter('topic_intensity').value, qos_profile_sensor_data
        )
        self.pub_stats = self.create_publisher(
            Float32MultiArray, self.get_parameter('topic_stats').value, qos_profile_sensor_data
        )
        self.pub_alive = self.create_publisher(
            Bool, self.get_parameter('topic_alive').value, qos_profile_sensor_data
        )
        self.publish_compressed = bool(self.get_parameter('publish_compressed').value)
        self.compressed_suffix = str(self.get_parameter('compressed_suffix').value).strip('/')
        self.pub_image_compressed = None
        if self.publish_compressed:
            self.pub_image_compressed = self.create_publisher(
                CompressedImage,
                f"{self.topic_image.rstrip('/')}/{self.compressed_suffix}",
                qos_profile_sensor_data
            )
        self.bridge = CvBridge()
        self._last_msg_time = self.get_clock().now()
        self._alive_state = False
        hb_period = float(self.get_parameter('heartbeat_period').value)
        self._timeout = float(self.get_parameter('heartbeat_timeout').value)
        self._hb_timer = self.create_timer(hb_period, self._heartbeat)

        self._thread = threading.Thread(target=self._listen_stream, daemon=True)
        self._thread.start()
        self.get_logger().info(f"Acoustic imaging listener started: {self.alert_url}")

    @staticmethod
    def _extract_heatmap(xml_text: str) -> Optional[np.ndarray]:
        rows = re.findall(r'<row index="\d+">([^<]+)</row>', xml_text)
        if not rows:
            return None
        matrix = []
        for r_text in rows:
            try:
                vals = [int(float(v)) for v in r_text.split(',') if v.strip()]
                if len(vals) == 40:
                    matrix.append(vals)
            except Exception:
                continue
        if len(matrix) == 32:
            return np.array(matrix, dtype=np.uint8)
        return None

    def _publish(self, img_bgr: np.ndarray, heatmap: Optional[np.ndarray]):
        stamp = self.get_clock().now().to_msg()

        img_msg: Image = self.bridge.cv2_to_imgmsg(img_bgr, encoding='bgr8')
        img_msg.header.stamp = stamp
        img_msg.header.frame_id = 'acoustic_camera'
        self.pub_image.publish(img_msg)
        if self.publish_compressed and self.pub_image_compressed:
            comp = self._encode_compressed(img_bgr, stamp)
            if comp is not None:
                self.pub_image_compressed.publish(comp)

        max_db = min_db = max_freq = 0.0
        if heatmap is not None:
            resized = cv2.resize(heatmap, (img_bgr.shape[1], img_bgr.shape[0]), interpolation=cv2.INTER_LINEAR)
            intensity = Float32MultiArray()
            intensity.data = resized.astype(np.float32).flatten().tolist()
            self.pub_intensity.publish(intensity)
            max_db = float(resized.max())
            min_db = float(resized.min())
            stats = Float32MultiArray()
            stats.data = [max_db, min_db, max_freq]
            self.pub_stats.publish(stats)

        self.pub_alive.publish(Bool(data=True))
        self._last_msg_time = self.get_clock().now()

        self.data_mgr.log_event('publish', {
            'max_db': max_db,
            'min_db': min_db,
            'max_freq': max_freq,
            'saved_raw': self.save_raw,
        })
        self.get_logger().debug('Published acoustic imaging frame')

    def _listen_stream(self):
        boundary = b'--boundary'
        buffer = b''
        current_heatmap = None
        try:
            with requests.get(self.alert_url, auth=self.auth, stream=True, timeout=60) as r:
                if r.status_code != 200:
                    self.get_logger().error(f'Failed to connect, status code {r.status_code}')
                    return
                for chunk in r.iter_content(chunk_size=8192):
                    if not rclpy.ok():
                        break
                    if not chunk:
                        continue
                    buffer += chunk
                    while boundary in buffer:
                        parts = buffer.split(boundary, 1)
                        item = parts[0]
                        buffer = parts[1]
                        if not item.strip():
                            continue
                        if b'Content-Type: application/xml' in item:
                            xml_text = item.decode('utf-8', errors='ignore')
                            new_heatmap = self._extract_heatmap(xml_text)
                            if new_heatmap is not None:
                                current_heatmap = new_heatmap
                        elif b'Content-Type: image/jpeg' in item:
                            header_end = item.find(b'\r\n\r\n')
                            if header_end != -1:
                                img_data = item[header_end + 4:].strip()
                                nparr = np.frombuffer(img_data, np.uint8)
                                img_orig = cv2.imdecode(nparr, cv2.IMREAD_COLOR)
                                if img_orig is None:
                                    continue
                                if self.save_raw:
                                    ts = time.strftime('%Y%m%d_%H%M%S')
                                    out_path = os.path.join(self.save_dir, f'acoustic_{ts}.jpg')
                                    cv2.imwrite(out_path, img_orig)
                                    self.data_mgr.log_event('save_raw', {'path': out_path})
                                self._publish(img_orig, current_heatmap)
                                current_heatmap = None
        except Exception as exc:
            self.get_logger().error(f'Exception while listening to stream: {exc}')

    def _heartbeat(self):
        now = self.get_clock().now()
        elapsed = (now - self._last_msg_time).nanoseconds / 1e9
        alive = elapsed <= self._timeout
        if alive != self._alive_state:
            self._alive_state = alive
            self.pub_alive.publish(Bool(data=alive))

    @staticmethod
    def _encode_compressed(img: np.ndarray, stamp) -> Optional[CompressedImage]:
        ok, encoded = cv2.imencode('.jpg', img)
        if not ok:
            return None
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.format = 'jpeg'
        msg.data = encoded.tobytes()
        return msg


def main():
    rclpy.init()
    node = AcousticImagingNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
