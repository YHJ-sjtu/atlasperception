import glob
import os
import subprocess
import time
from pathlib import Path
from typing import Optional

import cv2
import numpy as np
import pandas as pd
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from std_msgs.msg import Float32MultiArray, Bool, MultiArrayDimension
from sensor_msgs.msg import Image
from sensing_data_manager.data_manager import DataManager


class NIRCameraNode(Node):
    def __init__(self):
        super().__init__('nir_camera_node')
        pkg_dir = Path(__file__).resolve().parent.parent
        default_binary = str(pkg_dir / 'main')
        self.declare_parameter('binary_path', default_binary)
        self.declare_parameter('capture_interval', 10.0)
        self.declare_parameter('frame_id', 'nir_camera')
        self.declare_parameter('topic_visible', 'thermal_camera/visible_image')
        self.declare_parameter('topic_thermal', 'thermal_camera/thermal_image')
        self.declare_parameter('topic_raw', 'thermal_camera/raw')
        self.declare_parameter('topic_alive', 'thermal_camera/alive')
        self.declare_parameter('heartbeat_period', 1.0)
        self.declare_parameter('heartbeat_timeout', 10.0)
        self.declare_parameter('save_outputs', False)
        self.declare_parameter('data_root', str(Path.home() / '.ros' / 'sensing_data/nir_camera'))
        self.declare_parameter('session_prefix', 'nir')

        self.binary_path = self.get_parameter('binary_path').get_parameter_value().string_value
        self.interval = self.get_parameter('capture_interval').value
        self.frame_id = self.get_parameter('frame_id').value
        self.save_outputs = bool(self.get_parameter('save_outputs').value)
        data_root = Path(self.get_parameter('data_root').value)
        session_prefix = self.get_parameter('session_prefix').value
        self.data_mgr = DataManager(data_root, name='nir_camera', session_prefix=session_prefix)

        self.bridge = CvBridge()
        self.pub_visible = self.create_publisher(Image, self.get_parameter('topic_visible').value, 10)
        self.pub_thermal = self.create_publisher(Image, self.get_parameter('topic_thermal').value, 10)
        self.pub_raw = self.create_publisher(Float32MultiArray, self.get_parameter('topic_raw').value, 10)
        self.pub_alive = self.create_publisher(Bool, self.get_parameter('topic_alive').value, 10)
        self.timer = self.create_timer(self.interval, self.capture_and_publish)
        self.get_logger().info(f'NIR/thermal capture node started using binary {self.binary_path}')

        self._last_msg_time = self.get_clock().now()
        self._alive_state = False
        hb_period = float(self.get_parameter('heartbeat_period').value)
        self._timeout = float(self.get_parameter('heartbeat_timeout').value)
        self._hb_timer = self.create_timer(hb_period, self._heartbeat)

    def _run_binary(self) -> bool:
        try:
            subprocess.run(
                [self.binary_path],
                check=True,
                cwd=str(Path(self.binary_path).parent),
                env=self.data_mgr.env_with_output(),
            )
            return True
        except Exception as exc:
            self.get_logger().error(f'Failed to run capture binary: {exc}')
            return False

    def _load_image(self, path: Path) -> Optional[np.ndarray]:
        img = cv2.imread(str(path))
        if img is None:
            self.get_logger().error(f'Failed to load image {path}')
        return img

    def _load_thermal_raw(self, path: Path) -> Optional[np.ndarray]:
        try:
            data = pd.read_csv(path, header=None).values.astype(np.float32)
            return data
        except Exception as exc:
            self.get_logger().error(f'Failed to load thermal raw data {path}: {exc}')
            return None

    def capture_and_publish(self):
        start = time.time()
        if not os.path.exists(self.binary_path):
            self.get_logger().error(f'Capture binary not found: {self.binary_path}')
            return
        if not self._run_binary():
            return

        base_dir = self.data_mgr.session_dir
        if self.save_outputs:
            vis_file = self.data_mgr.latest('CH1_Visible_*.jpg')
            ir_file = self.data_mgr.latest('CH2_Thermal_*.jpg')
            raw_csv = self.data_mgr.latest('Thermometry_ParsedResult_*.csv')
        else:
            vis_file = None
            ir_file = None
            raw_csv = None

        if vis_file is None or ir_file is None:
            self.get_logger().warning('No captured images found after running binary')
            return

        vis_img = self._load_image(vis_file) if vis_file else None
        ir_img = self._load_image(ir_file) if ir_file else None
        raw_data = self._load_thermal_raw(raw_csv) if raw_csv else None
        if vis_img is None or ir_img is None:
            return

        stamp = self.get_clock().now().to_msg()

        vis_msg = self.bridge.cv2_to_imgmsg(vis_img, encoding='bgr8')
        vis_msg.header.stamp = stamp
        vis_msg.header.frame_id = self.frame_id
        self.pub_visible.publish(vis_msg)

        ir_msg = self.bridge.cv2_to_imgmsg(ir_img, encoding='bgr8')
        ir_msg.header.stamp = stamp
        ir_msg.header.frame_id = self.frame_id
        self.pub_thermal.publish(ir_msg)

        if raw_data is not None:
            raw_msg = Float32MultiArray()
            raw_msg.data = raw_data.astype(np.float32).flatten().tolist()
            h, w = raw_data.shape
            raw_msg.layout.dim = [
                MultiArrayDimension(label='height', size=h, stride=h * w),
                MultiArrayDimension(label='width', size=w, stride=w),
            ]
            self.pub_raw.publish(raw_msg)

        self.pub_alive.publish(Bool(data=True))
        self._last_msg_time = self.get_clock().now()
        if self.save_outputs:
            self.data_mgr.log_event('publish_frame', {
                'visible': str(vis_file) if vis_file else None,
                'thermal': str(ir_file) if ir_file else None,
                'thermal_raw': str(raw_csv) if raw_csv else None,
            })
        duration = time.time() - start
        self.get_logger().info(f'Published thermal/visible frame in {duration:.2f}s')

    def _heartbeat(self):
        now = self.get_clock().now()
        elapsed = (now - self._last_msg_time).nanoseconds / 1e9
        alive = elapsed <= self._timeout
        if alive != self._alive_state:
            self._alive_state = alive
            self.pub_alive.publish(Bool(data=alive))


def main():
    rclpy.init()
    node = NIRCameraNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
